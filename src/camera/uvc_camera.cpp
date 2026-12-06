#include "uvc_camera.hpp"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <limits>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "embedded_imu.hpp"

namespace pure_uav {
namespace {

constexpr int kPollTimeoutMs = 200;
constexpr int kMaxPollTimeouts = 10;
constexpr uint32_t kBufferCount = 4;

bool fail(std::string* error, const std::string& message) {
    if (error != nullptr) {
        *error = message;
    }
    return false;
}

bool systemFail(std::string* error, const std::string& operation) {
    const int saved_errno = errno;
    return fail(error, operation + ": " + std::strerror(saved_errno));
}

int ioctlRetry(int fd, unsigned long request, void* argument) {
    int result = 0;
    do {
        result = ::ioctl(fd, request, argument);
    } while (result != 0 && errno == EINTR);
    return result;
}

int64_t monotonicNowNs() noexcept {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

int64_t bufferTimestampUs(const v4l2_buffer& buffer) noexcept {
    if (buffer.timestamp.tv_sec < 0 || buffer.timestamp.tv_usec < 0) {
        return 0;
    }
    return static_cast<int64_t>(buffer.timestamp.tv_sec) * 1000000LL + static_cast<int64_t>(buffer.timestamp.tv_usec);
}

cv::Rect selectedRect(const UvcCamera::Config& cfg) {
    if (cfg.view == UvcView::left || cfg.view == UvcView::stereo) {
        return cfg.left_rect;
    }
    if (cfg.view == UvcView::right) {
        return cfg.right_rect;
    }
    return {0, 0, cfg.width, cfg.height};
}

bool validRect(const cv::Rect& rect, int width, int height) {
    return rect.x >= 0 && rect.y >= 0 && rect.width > 0 && rect.height > 0 && rect.x <= width - rect.width && rect.y <= height - rect.height;
}

bool setControlChecked(int fd, uint32_t id, int value, const char* name, std::string* error) {
    v4l2_control control{};
    control.id = id;
    control.value = value;
    if (ioctlRetry(fd, VIDIOC_S_CTRL, &control) != 0) {
        return systemFail(error, std::string("V4L2 set ") + name);
    }
    control.value = 0;
    if (ioctlRetry(fd, VIDIOC_G_CTRL, &control) != 0) {
        return systemFail(error, std::string("V4L2 read ") + name);
    }
    if (control.value != value) {
        return fail(error, std::string("V4L2 control ") + name + " requested " + std::to_string(value) + ", actual " + std::to_string(control.value));
    }
    return true;
}

bool applyControls(int fd, const UvcCamera::Config& cfg, std::string* error) {
    if (cfg.auto_exposure.has_value() && !setControlChecked(fd, V4L2_CID_EXPOSURE_AUTO, cfg.auto_exposure.value() ? V4L2_EXPOSURE_APERTURE_PRIORITY : V4L2_EXPOSURE_MANUAL, "auto_exposure", error)) {
        return false;
    }
    if (cfg.exposure.has_value() && !cfg.auto_exposure.has_value() && !setControlChecked(fd, V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL, "auto_exposure", error)) {
        return false;
    }
    if (cfg.exposure.has_value() && !setControlChecked(fd, V4L2_CID_EXPOSURE_ABSOLUTE, cfg.exposure.value(), "exposure", error)) {
        return false;
    }
    if (cfg.auto_white_balance.has_value() && !setControlChecked(fd, V4L2_CID_AUTO_WHITE_BALANCE, cfg.auto_white_balance.value() ? 1 : 0, "auto_white_balance", error)) {
        return false;
    }
    if (cfg.white_balance.has_value() && !cfg.auto_white_balance.has_value() && !setControlChecked(fd, V4L2_CID_AUTO_WHITE_BALANCE, 0, "auto_white_balance", error)) {
        return false;
    }
    if (cfg.white_balance.has_value() && !setControlChecked(fd, V4L2_CID_WHITE_BALANCE_TEMPERATURE, cfg.white_balance.value(), "white_balance", error)) {
        return false;
    }

    struct ControlSetting {
        std::optional<int> value;
        uint32_t id;
        const char* name;
    };
    const ControlSetting settings[] = {
        {cfg.gain, V4L2_CID_GAIN, "gain"},
        {cfg.brightness, V4L2_CID_BRIGHTNESS, "brightness"},
        {cfg.contrast, V4L2_CID_CONTRAST, "contrast"},
        {cfg.sharpness, V4L2_CID_SHARPNESS, "sharpness"},
        {cfg.backlight_compensation, V4L2_CID_BACKLIGHT_COMPENSATION, "backlight_compensation"},
        {cfg.power_line_frequency, V4L2_CID_POWER_LINE_FREQUENCY, "power_line_frequency"},
    };
    for (const auto& setting : settings) {
        if (setting.value.has_value() && !setControlChecked(fd, setting.id, setting.value.value(), setting.name, error)) {
            return false;
        }
    }
    return true;
}

}  // namespace

bool parseUvcView(const std::string& text, UvcView* out) noexcept {
    if (out == nullptr) {
        return false;
    }
    if (text == "left") {
        *out = UvcView::left;
        return true;
    }
    if (text == "right") {
        *out = UvcView::right;
        return true;
    }
    if (text == "stitched") {
        *out = UvcView::stitched;
        return true;
    }
    if (text == "stereo") {
        *out = UvcView::stereo;
        return true;
    }
    return false;
}

const char* uvcViewName(UvcView view) noexcept {
    switch (view) {
        case UvcView::left:
            return "left";
        case UvcView::right:
            return "right";
        case UvcView::stitched:
            return "stitched";
        case UvcView::stereo:
            return "stereo";
    }
    return "unknown";
}

bool parseUvcPixelFormat(const std::string& text, ColorEncoding* out) noexcept {
    if (out == nullptr) {
        return false;
    }
    if (text == "mjpg" || text == "MJPG" || text == "jpeg" || text == "JPEG") {
        *out = ColorEncoding::jpeg;
        return true;
    }
    if (text == "yuyv" || text == "YUYV") {
        *out = ColorEncoding::yuyv;
        return true;
    }
    return false;
}

int UvcCamera::Config::outputWidth() const noexcept {
    const int scale = (decode_scale == 2) ? 2 : 1;
    return selectedRect(*this).width / scale;
}

int UvcCamera::Config::outputHeight() const noexcept {
    const int scale = (decode_scale == 2) ? 2 : 1;
    return selectedRect(*this).height / scale;
}

bool UvcCamera::validateConfig(const Config& cfg, std::string* error) {
    if (cfg.device.empty()) {
        return fail(error, "UVC device path is empty");
    }
    if (cfg.width < 1 || cfg.width > 4096 || cfg.height < 1 || cfg.height > 2160 || cfg.fps < 1 || cfg.fps > 120) {
        return fail(error, "UVC source resolution/fps out of range");
    }
    if (cfg.pixel_format != ColorEncoding::jpeg && cfg.pixel_format != ColorEncoding::yuyv) {
        return fail(error, "UVC pixel format must be MJPG or YUYV");
    }
    if (cfg.warmup_frames < 0 || cfg.warmup_frames > 120) {
        return fail(error, "UVC warmup_frames must be 0..120");
    }
    if (cfg.color_hz < 0 || cfg.color_hz > 60) {
        return fail(error, "UVC color_hz must be 0..60");
    }
    if (cfg.decode_scale != 1 && cfg.decode_scale != 2) {
        return fail(error, "UVC decode_scale must be 1 or 2");
    }
    const cv::Rect output = selectedRect(cfg);
    if (!validRect(output, cfg.width, cfg.height)) {
        return fail(error, "UVC selected view rectangle is outside the source frame");
    }
    if (cfg.view == UvcView::stereo && !validRect(cfg.right_rect, cfg.width, cfg.height)) {
        return fail(error, "UVC stereo right rectangle is outside the source frame");
    }
    if (cfg.decode_scale == 2) {
        if (cfg.width % 2 != 0 || cfg.height % 2 != 0 || output.x % 2 != 0 || output.y % 2 != 0 || output.width % 2 != 0 || output.height % 2 != 0 ||
            (cfg.view == UvcView::stereo && (cfg.right_rect.x % 2 != 0 || cfg.right_rect.y % 2 != 0 || cfg.right_rect.width % 2 != 0 || cfg.right_rect.height % 2 != 0))) {
            return fail(error, "UVC decode_scale=2 requires even source and crop coordinates");
        }
    }
    if (cfg.embedded_imu && (cfg.strip_width < 160 || cfg.strip_width % 8 != 0 || cfg.strip_width > cfg.width)) {
        return fail(error, "UVC embedded_imu strip_width must be a multiple of 8 and >= 160");
    }
    if (error != nullptr) {
        error->clear();
    }
    return true;
}

bool UvcCamera::convertFrame(const Config& cfg, const cv::Mat& source, uint64_t seq, int64_t host_ns, int64_t device_us, CameraFrames& out, std::string* error,
                             bool want_color) {
    out = {};
    if (!validateConfig(cfg, error)) {
        return false;
    }
    if (seq == 0 || host_ns <= 0) {
        return fail(error, "UVC frame sequence/host timestamp is invalid");
    }

    try {
        // VIO 只需要灰度：直接按灰度解码；需要彩色时只解一次 BGR 再转灰度，绝不做两次 JPEG 软解。
        // decode_scale=2 时使用 libjpeg-turbo 1/2 IDCT 直接出半分辨率，软解耗时约降 2/3。
        const int scale = cfg.decode_scale;
        const int expected_w = cfg.width / scale;
        const int expected_h = cfg.height / scale;
        const auto scaleRect = [scale](const cv::Rect& r) {
            return cv::Rect(r.x / scale, r.y / scale, r.width / scale, r.height / scale);
        };
        cv::Mat gray_full;
        cv::Mat decoded;  // 只有 want_color（或 stitched+MJPG 直传）时才使用
        if (cfg.pixel_format == ColorEncoding::jpeg) {
            if (source.type() != CV_8UC1 || source.rows != 1 || source.cols < 1 || !source.isContinuous()) {
                return fail(error, "UVC MJPG source must be a continuous CV_8UC1 byte row");
            }
            if (want_color && cfg.view != UvcView::stitched) {
                const int flag = (scale == 2) ? cv::IMREAD_REDUCED_COLOR_2 : cv::IMREAD_COLOR;
                decoded = cv::imdecode(source, flag);
                if (!decoded.empty()) {
                    cv::cvtColor(decoded, gray_full, cv::COLOR_BGR2GRAY);
                }
            } else {
                const int flag = (scale == 2) ? cv::IMREAD_REDUCED_GRAYSCALE_2 : cv::IMREAD_GRAYSCALE;
                gray_full = cv::imdecode(source, flag);
            }
        } else {
            if (source.type() != CV_8UC2 || source.cols != cfg.width || source.rows != cfg.height || source.step < static_cast<size_t>(cfg.width) * 2U) {
                return fail(error, "UVC YUYV source dimensions/type/stride are invalid");
            }
            cv::cvtColor(source, gray_full, cv::COLOR_YUV2GRAY_YUYV);
            if (want_color) {
                cv::cvtColor(source, decoded, cv::COLOR_YUV2BGR_YUYV);
            }
            if (scale == 2) {
                cv::resize(gray_full, gray_full, cv::Size(expected_w, expected_h), 0.0, 0.0, cv::INTER_AREA);
                if (!decoded.empty()) {
                    cv::resize(decoded, decoded, cv::Size(expected_w, expected_h), 0.0, 0.0, cv::INTER_AREA);
                }
            }
        }
        if (gray_full.type() != CV_8UC1 || gray_full.cols != expected_w || gray_full.rows != expected_h) {
            return fail(error, "UVC decoded gray frame does not match the requested source mode");
        }
        if (!decoded.empty() && (decoded.type() != CV_8UC3 || decoded.cols != expected_w || decoded.rows != expected_h)) {
            return fail(error, "UVC decoded BGR frame does not match the requested source mode");
        }

        CameraFrames converted;
        if (cfg.view == UvcView::stereo) {
            const cv::Rect left_r = scaleRect(cfg.left_rect);
            const cv::Rect right_r = scaleRect(cfg.right_rect);
            converted.gray = gray_full(left_r).clone();
            converted.gray_right = gray_full(right_r).clone();
            if (want_color) {
                converted.color_encoded = decoded(left_r).clone();
                converted.encoding = ColorEncoding::bgr;
            }
        } else if (cfg.view == UvcView::stitched) {
            converted.gray = gray_full.clone();
            if (cfg.pixel_format == ColorEncoding::jpeg) {
                // 原始 MJPG 直接透传，零解码成本。
                converted.color_encoded = source;
                converted.encoding = ColorEncoding::jpeg;
            } else if (want_color) {
                converted.color_encoded = decoded.clone();
                converted.encoding = ColorEncoding::bgr;
            }
        } else {
            const cv::Rect rect = scaleRect(selectedRect(cfg));
            converted.gray = gray_full(rect).clone();
            if (want_color) {
                converted.color_encoded = decoded(rect).clone();
                converted.encoding = ColorEncoding::bgr;
            }
        }
        if (cfg.embedded_imu) {
            EmbeddedImuFrame strip;
            std::string strip_error;
            if (decodeEmbeddedImuStrip(gray_full, cfg.strip_width / scale, strip, &strip_error)) {
                converted.imu = std::move(strip.samples);
                const uint32_t exposure_us = strip.t_eoe_us - strip.t_soe_us;
                // 这里保留 32 位原始值，采集线程按同一回绕规则展开为 64 位。
                converted.exposure_mid_us = static_cast<int64_t>(strip.t_soe_us) + static_cast<int64_t>(exposure_us / 2U);
            }
            // 条码解不出时只丢 IMU，不阻塞出图；采集线程统计失败次数。
        }
        converted.width = converted.gray.cols;
        converted.height = converted.gray.rows;
        converted.seq = seq;
        converted.host_ns = host_ns;
        converted.device_us = device_us;
        converted.sys_us = 0;
        converted.depth_device_us = 0;
        converted.has_depth = false;
        out = std::move(converted);
    } catch (const cv::Exception& e) {
        return fail(error, std::string("UVC frame conversion failed: ") + e.what());
    }
    if (error != nullptr) {
        error->clear();
    }
    return true;
}

struct UvcCamera::Impl {
    struct Buffer {
        void* data = nullptr;
        size_t length = 0;
    };

    Config config;
    FramesCallback callback;
    int fd = -1;
    size_t bytes_per_line = 0;
    std::vector<Buffer> buffers;
    bool streaming = false;
    std::thread worker;
    std::atomic<bool> running{false};
    std::atomic<bool> stop_requested{false};

    void closeDevice() noexcept {
        if (fd >= 0 && streaming) {
            const v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            if (ioctlRetry(fd, VIDIOC_STREAMOFF, const_cast<v4l2_buf_type*>(&type)) != 0) {
                std::fprintf(stderr, "[uvc_camera] STREAMOFF failed: %s\n", std::strerror(errno));
            }
        }
        streaming = false;
        for (auto& buffer : buffers) {
            if (buffer.data != nullptr && buffer.data != MAP_FAILED) {
                ::munmap(buffer.data, buffer.length);
            }
        }
        buffers.clear();
        if (fd >= 0) {
            ::close(fd);
            fd = -1;
        }
    }

    bool queueBuffer(uint32_t index, std::string* error) {
        v4l2_buffer buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = index;
        if (ioctlRetry(fd, VIDIOC_QBUF, &buffer) != 0) {
            return systemFail(error, "V4L2 QBUF");
        }
        return true;
    }

    bool openDevice(std::string* error) {
        fd = ::open(config.device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) {
            return systemFail(error, "open " + config.device);
        }

        v4l2_capability capability{};
        if (ioctlRetry(fd, VIDIOC_QUERYCAP, &capability) != 0) {
            return systemFail(error, "V4L2 QUERYCAP");
        }
        const uint32_t capabilities = (capability.capabilities & V4L2_CAP_DEVICE_CAPS) != 0U ? capability.device_caps : capability.capabilities;
        if ((capabilities & V4L2_CAP_VIDEO_CAPTURE) == 0U || (capabilities & V4L2_CAP_STREAMING) == 0U) {
            return fail(error, config.device + " is not a single-planar V4L2 capture/streaming node");
        }

        v4l2_format format{};
        format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        format.fmt.pix.width = static_cast<uint32_t>(config.width);
        format.fmt.pix.height = static_cast<uint32_t>(config.height);
        format.fmt.pix.pixelformat = config.pixel_format == ColorEncoding::jpeg ? V4L2_PIX_FMT_MJPEG : V4L2_PIX_FMT_YUYV;
        format.fmt.pix.field = V4L2_FIELD_NONE;
        if (ioctlRetry(fd, VIDIOC_S_FMT, &format) != 0) {
            return systemFail(error, "V4L2 S_FMT");
        }
        const uint32_t expected_format = config.pixel_format == ColorEncoding::jpeg ? V4L2_PIX_FMT_MJPEG : V4L2_PIX_FMT_YUYV;
        if (format.fmt.pix.width != static_cast<uint32_t>(config.width) || format.fmt.pix.height != static_cast<uint32_t>(config.height) || format.fmt.pix.pixelformat != expected_format) {
            return fail(error, "V4L2 silently selected a different resolution or pixel format");
        }
        bytes_per_line = format.fmt.pix.bytesperline;

        v4l2_streamparm parameters{};
        parameters.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parameters.parm.capture.timeperframe.numerator = 1;
        parameters.parm.capture.timeperframe.denominator = static_cast<uint32_t>(config.fps);
        if (ioctlRetry(fd, VIDIOC_S_PARM, &parameters) != 0) {
            return systemFail(error, "V4L2 S_PARM");
        }
        const auto interval = parameters.parm.capture.timeperframe;
        if (interval.numerator == 0U || static_cast<uint64_t>(interval.numerator) * static_cast<uint32_t>(config.fps) != interval.denominator) {
            return fail(error, "V4L2 silently selected a different frame interval");
        }
        if (!applyControls(fd, config, error)) {
            return false;
        }

        v4l2_requestbuffers request{};
        request.count = kBufferCount;
        request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        request.memory = V4L2_MEMORY_MMAP;
        if (ioctlRetry(fd, VIDIOC_REQBUFS, &request) != 0) {
            return systemFail(error, "V4L2 REQBUFS");
        }
        if (request.count < 2U) {
            return fail(error, "V4L2 returned fewer than two MMAP buffers");
        }
        buffers.resize(request.count);
        for (uint32_t index = 0; index < request.count; ++index) {
            v4l2_buffer buffer{};
            buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buffer.memory = V4L2_MEMORY_MMAP;
            buffer.index = index;
            if (ioctlRetry(fd, VIDIOC_QUERYBUF, &buffer) != 0) {
                return systemFail(error, "V4L2 QUERYBUF");
            }
            void* data = ::mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, static_cast<off_t>(buffer.m.offset));
            if (data == MAP_FAILED) {
                return systemFail(error, "V4L2 mmap");
            }
            buffers[index] = Buffer{data, buffer.length};
            if (!queueBuffer(index, error)) {
                return false;
            }
        }

        const v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ioctlRetry(fd, VIDIOC_STREAMON, const_cast<v4l2_buf_type*>(&type)) != 0) {
            return systemFail(error, "V4L2 STREAMON");
        }
        streaming = true;
        if (error != nullptr) {
            error->clear();
        }
        return true;
    }

    void captureLoop() noexcept {
        uint64_t next_seq = 1;
        int warmup_remaining = config.warmup_frames;
        int timeout_count = 0;
        // 彩色解码节流：VIO 每帧都要灰度，彩色只在需要的那一帧解 BGR。
        const int64_t color_period_ns = config.color_hz > 0 ? 1000000000LL / config.color_hz : 0;
        int64_t last_color_ns = 0;
        // 内嵌 IMU 的 32 位微秒时钟回绕展开（约 71.6 min 一圈）与跨帧去重。
        uint64_t imu_wrap = 0;
        int64_t imu_last_us = -1;
        uint64_t imu_missing_frames = 0;
        while (!stop_requested.load(std::memory_order_acquire)) {
            pollfd descriptor{};
            descriptor.fd = fd;
            descriptor.events = POLLIN;
            const int poll_result = ::poll(&descriptor, 1, kPollTimeoutMs);
            if (poll_result < 0) {
                if (errno == EINTR) {
                    continue;
                }
                std::fprintf(stderr, "[uvc_camera] poll failed: %s\n", std::strerror(errno));
                break;
            }
            if (poll_result == 0) {
                ++timeout_count;
                if (timeout_count >= kMaxPollTimeouts) {
                    std::fprintf(stderr, "[uvc_camera] no frame received for 2 seconds\n");
                    break;
                }
                continue;
            }
            timeout_count = 0;
            if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                std::fprintf(stderr, "[uvc_camera] device reported poll error/hangup\n");
                break;
            }

            v4l2_buffer buffer{};
            buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buffer.memory = V4L2_MEMORY_MMAP;
            if (ioctlRetry(fd, VIDIOC_DQBUF, &buffer) != 0) {
                if (errno == EAGAIN) {
                    continue;
                }
                std::fprintf(stderr, "[uvc_camera] DQBUF failed: %s\n", std::strerror(errno));
                break;
            }
            const int64_t host_ns = monotonicNowNs();
            if (buffer.index >= buffers.size()) {
                std::fprintf(stderr, "[uvc_camera] invalid dequeued buffer index\n");
                break;
            }

            bool frame_ok = true;
            try {
                if ((buffer.flags & V4L2_BUF_FLAG_ERROR) != 0U || buffer.bytesused == 0U || buffer.bytesused > buffers[buffer.index].length) {
                    throw std::runtime_error("V4L2 returned an empty or damaged frame");
                }
                cv::Mat source;
                if (config.pixel_format == ColorEncoding::jpeg) {
                    if (buffer.bytesused > static_cast<uint32_t>(std::numeric_limits<int>::max())) {
                        throw std::runtime_error("MJPG frame is too large for OpenCV");
                    }
                    source = cv::Mat(1, static_cast<int>(buffer.bytesused), CV_8UC1, buffers[buffer.index].data);
                } else {
                    const size_t packed_stride = static_cast<size_t>(config.width) * 2U;
                    const size_t stride = bytes_per_line >= packed_stride ? bytes_per_line : packed_stride;
                    const size_t required = stride * static_cast<size_t>(config.height - 1) + packed_stride;
                    if (buffer.bytesused < required) {
                        throw std::runtime_error("YUYV frame is shorter than its active rows");
                    }
                    source = cv::Mat(config.height, config.width, CV_8UC2, buffers[buffer.index].data, stride);
                }

                if (warmup_remaining > 0) {
                    --warmup_remaining;
                } else {
                    const bool want_color = color_period_ns > 0 && (last_color_ns == 0 || host_ns - last_color_ns >= color_period_ns);
                    if (want_color) {
                        last_color_ns = host_ns;
                    }
                    CameraFrames frames;
                    std::string conversion_error;
                    if (!convertFrame(config, source, next_seq, host_ns, bufferTimestampUs(buffer), frames, &conversion_error, want_color)) {
                        throw std::runtime_error(conversion_error);
                    }
                    if (config.embedded_imu) {
                        if (frames.imu.empty()) {
                            ++imu_missing_frames;
                            if (imu_missing_frames % 100U == 1U) {
                                std::fprintf(stderr, "[uvc_camera] 内嵌 IMU 条码解码失败（累计 %llu 帧）\n", static_cast<unsigned long long>(imu_missing_frames));
                            }
                        } else {
                            std::vector<CameraImuSample> filtered;
                            filtered.reserve(frames.imu.size());
                            for (CameraImuSample sample : frames.imu) {
                                uint64_t timestamp = imu_wrap + static_cast<uint32_t>(sample.device_us);
                                if (imu_last_us >= 0 && static_cast<int64_t>(timestamp) + (1LL << 31) < imu_last_us) {
                                    imu_wrap += 1ULL << 32;
                                    timestamp += 1ULL << 32;
                                }
                                if (imu_last_us >= 0 && static_cast<int64_t>(timestamp) <= imu_last_us) {
                                    continue;  // 相邻帧重叠的那一个采样点
                                }
                                imu_last_us = static_cast<int64_t>(timestamp);
                                sample.device_us = imu_last_us;
                                filtered.push_back(sample);
                            }
                            frames.imu = std::move(filtered);
                            if (frames.exposure_mid_us > 0 && imu_last_us >= 0) {
                                int64_t mid = (frames.exposure_mid_us & 0xFFFFFFFFLL) + ((imu_last_us >> 32) << 32);
                                while (mid < imu_last_us - (1LL << 31)) {
                                    mid += 1LL << 32;
                                }
                                while (mid > imu_last_us + (1LL << 31)) {
                                    mid -= 1LL << 32;
                                }
                                frames.exposure_mid_us = mid;
                            }
                        }
                    }
                    callback(frames);
                    ++next_seq;
                }
            } catch (const std::exception& e) {
                std::fprintf(stderr, "[uvc_camera] frame failed: %s\n", e.what());
                frame_ok = false;
            }

            std::string queue_error;
            if (!queueBuffer(buffer.index, &queue_error)) {
                std::fprintf(stderr, "[uvc_camera] %s\n", queue_error.c_str());
                frame_ok = false;
            }
            if (!frame_ok) {
                break;
            }
        }
        running.store(false, std::memory_order_release);
    }
};

UvcCamera::UvcCamera() : impl_(std::make_unique<Impl>()) {
}

UvcCamera::~UvcCamera() {
    stop();
}

bool UvcCamera::startWithFrames(const Config& cfg, FramesCallback callback, std::string* error) {
    stop();
    if (!callback) {
        return fail(error, "UVC frame callback is empty");
    }
    if (!validateConfig(cfg, error)) {
        return false;
    }
    impl_->config = cfg;
    impl_->callback = std::move(callback);
    if (!impl_->openDevice(error)) {
        impl_->closeDevice();
        return false;
    }

    impl_->stop_requested.store(false, std::memory_order_release);
    impl_->running.store(true, std::memory_order_release);
    try {
        impl_->worker = std::thread([impl = impl_.get()] { impl->captureLoop(); });
    } catch (const std::exception& e) {
        impl_->running.store(false, std::memory_order_release);
        impl_->closeDevice();
        return fail(error, std::string("UVC capture thread creation failed: ") + e.what());
    }
    if (error != nullptr) {
        error->clear();
    }
    return true;
}

void UvcCamera::stop() noexcept {
    impl_->stop_requested.store(true, std::memory_order_release);
    if (impl_->worker.joinable()) {
        impl_->worker.join();
    }
    impl_->running.store(false, std::memory_order_release);
    impl_->closeDevice();
    impl_->callback = {};
}

bool UvcCamera::running() const noexcept {
    return impl_->running.load(std::memory_order_acquire);
}

}  // namespace pure_uav
