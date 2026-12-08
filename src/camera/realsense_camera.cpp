#include "realsense_camera.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

#if defined(PURE_UAV_HAVE_REALSENSE) && PURE_UAV_HAVE_REALSENSE
#include <librealsense2/rs.hpp>
#endif

namespace pure_uav {
namespace {

std::string toLowerAscii(std::string text) {
    for (char& ch : text) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return text;
}

int64_t steadyNowNs() noexcept {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

bool setError(std::string* error, const std::string& message) {
    if (error != nullptr) {
        *error = message;
    }
    return false;
}

bool isFiniteVec3(float x, float y, float z) noexcept {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

#if defined(PURE_UAV_HAVE_REALSENSE) && PURE_UAV_HAVE_REALSENSE

const char* timestampDomainName(rs2_timestamp_domain domain) noexcept {
    switch (domain) {
        case RS2_TIMESTAMP_DOMAIN_HARDWARE_CLOCK:
            return "hardware_clock";
        case RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME:
            return "system_time";
        case RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME:
            return "global_time";
        default:
            return "unknown";
    }
}

int64_t frameTimestampUs(const rs2::frame& frame) noexcept {
    const double ms = frame.get_timestamp();
    if (!std::isfinite(ms) || ms <= 0.0) {
        return 0;
    }
    const double us = ms * 1000.0;
    if (us >= static_cast<double>(std::numeric_limits<int64_t>::max() / 1000)) {
        return 0;
    }
    return static_cast<int64_t>(std::llround(us));
}

std::string describeVideoProfiles(const rs2::sensor& sensor, rs2_stream stream, int stream_index, rs2_format format) {
    std::ostringstream os;
    bool first = true;
    for (const auto& p : sensor.get_stream_profiles()) {
        if (p.stream_type() != stream || p.format() != format) {
            continue;
        }
        if (stream_index >= 0 && p.stream_index() != stream_index) {
            continue;
        }
        const auto vp = p.as<rs2::video_stream_profile>();
        if (!vp) {
            continue;
        }
        if (!first) {
            os << ", ";
        }
        first = false;
        os << vp.width() << "x" << vp.height() << "@" << vp.fps();
    }
    return first ? "(none)" : os.str();
}

rs2::video_stream_profile findVideoProfile(const rs2::sensor& sensor, rs2_stream stream, int stream_index, int width, int height, rs2_format format, int fps, bool allow_min_ge_fps) {
    rs2::video_stream_profile best_ge;
    int best_ge_fps = std::numeric_limits<int>::max();
    rs2::video_stream_profile best_any;
    int best_any_fps = -1;

    for (const auto& p : sensor.get_stream_profiles()) {
        if (p.stream_type() != stream || p.format() != format) {
            continue;
        }
        if (stream_index >= 0 && p.stream_index() != stream_index) {
            continue;
        }
        const auto vp = p.as<rs2::video_stream_profile>();
        if (!vp || vp.width() != width || vp.height() != height) {
            continue;
        }
        if (vp.fps() == fps) {
            return vp;
        }
        if (allow_min_ge_fps) {
            if (vp.fps() >= fps && vp.fps() < best_ge_fps) {
                best_ge_fps = vp.fps();
                best_ge = vp;
            }
            if (vp.fps() > best_any_fps) {
                best_any_fps = vp.fps();
                best_any = vp;
            }
        }
    }
    if (allow_min_ge_fps) {
        if (best_ge) {
            return best_ge;
        }
        if (best_any) {
            return best_any;
        }
    }
    return {};
}

rs2::stream_profile findMotionProfile(const rs2::sensor& sensor, rs2_stream stream, int requested_fps) {
    rs2::stream_profile best_ge;
    int best_ge_fps = std::numeric_limits<int>::max();
    rs2::stream_profile best_any;
    int best_any_fps = -1;

    for (const auto& p : sensor.get_stream_profiles()) {
        if (p.stream_type() != stream || p.format() != RS2_FORMAT_MOTION_XYZ32F) {
            continue;
        }
        if (p.fps() == requested_fps) {
            return p;
        }
        if (p.fps() >= requested_fps && p.fps() < best_ge_fps) {
            best_ge_fps = p.fps();
            best_ge = p;
        }
        if (p.fps() > best_any_fps) {
            best_any_fps = p.fps();
            best_any = p;
        }
    }
    return best_ge ? best_ge : best_any;
}

void trySetOption(rs2::sensor& sensor, rs2_option option, float value, const char* label) {
    if (!sensor.supports(option)) {
        return;
    }
    try {
        const auto range = sensor.get_option_range(option);
        const float clamped = std::clamp(value, range.min, range.max);
        sensor.set_option(option, clamped);
        if (std::abs(clamped - value) > 1e-3F) {
            std::fprintf(stderr, "[RealSense] 选项 %s 请求 %.2f 超出范围 [%.2f, %.2f]，已夹紧为 %.2f\n", label, static_cast<double>(value), static_cast<double>(range.min), static_cast<double>(range.max), static_cast<double>(clamped));
        }
    } catch (const rs2::error& e) {
        std::fprintf(stderr, "[RealSense] 设置选项 %s=%.2f 失败（忽略）: %s\n", label, static_cast<double>(value), e.what());
    }
}

RangeCameraModel toRangeCameraModel(const rs2_intrinsics& k) {
    RangeCameraModel m;
    m.width = k.width;
    m.height = k.height;
    m.fx = k.fx;
    m.fy = k.fy;
    m.cx = k.ppx;
    m.cy = k.ppy;
    for (int i = 0; i < 5; ++i) {
        m.distortion[static_cast<size_t>(i)] = k.coeffs[i];
    }
    return m;
}

#endif  // PURE_UAV_HAVE_REALSENSE

}  // namespace

bool parseRealSenseOutput(const std::string& text, RealSenseOutput* out) noexcept {
    if (out == nullptr) {
        return false;
    }
    const std::string lower = toLowerAscii(text);
    if (lower == "ir_stereo" || lower == "stereo") {
        *out = RealSenseOutput::ir_stereo;
        return true;
    }
    if (lower == "ir_left" || lower == "left" || lower == "ir") {
        *out = RealSenseOutput::ir_left;
        return true;
    }
    if (lower == "color" || lower == "rgb") {
        *out = RealSenseOutput::color;
        return true;
    }
    return false;
}

const char* realSenseOutputName(RealSenseOutput output) noexcept {
    switch (output) {
        case RealSenseOutput::ir_stereo:
            return "ir_stereo";
        case RealSenseOutput::ir_left:
            return "ir_left";
        case RealSenseOutput::color:
            return "color";
    }
    return "unknown";
}

RealSenseImuSynchronizer::RealSenseImuSynchronizer(int64_t max_accel_gap_us) noexcept : max_accel_gap_us_(max_accel_gap_us > 0 ? max_accel_gap_us : kDefaultMaxAccelGapUs) {
}

void RealSenseImuSynchronizer::reset() noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    accel_.clear();
    gyro_.clear();
    ready_.clear();
    last_accel_us_ = 0;
    last_gyro_us_ = 0;
    last_ready_us_ = 0;
    dropped_ = 0;
}

void RealSenseImuSynchronizer::pushAccel(int64_t ts_us, float ax, float ay, float az) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (ts_us <= 0 || !isFiniteVec3(ax, ay, az) || ts_us <= last_accel_us_) {
        ++dropped_;
        return;
    }
    last_accel_us_ = ts_us;
    accel_.push_back(MotionSample{ts_us, ax, ay, az});
    while (accel_.size() > kMaxRawQueue) {
        accel_.pop_front();
        ++dropped_;
    }
    trySyncLocked();
}

void RealSenseImuSynchronizer::pushGyro(int64_t ts_us, float gx, float gy, float gz) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (ts_us <= 0 || !isFiniteVec3(gx, gy, gz) || ts_us <= last_gyro_us_) {
        ++dropped_;
        return;
    }
    last_gyro_us_ = ts_us;
    gyro_.push_back(MotionSample{ts_us, gx, gy, gz});
    while (gyro_.size() > kMaxRawQueue) {
        gyro_.pop_front();
        ++dropped_;
    }
    trySyncLocked();
}

void RealSenseImuSynchronizer::trySyncLocked() {
    while (!gyro_.empty() && accel_.size() >= 2U) {
        const MotionSample g = gyro_.front();
        if (g.ts_us < accel_.front().ts_us) {
            gyro_.pop_front();
            ++dropped_;
            continue;
        }
        while (accel_.size() >= 2U && accel_[1].ts_us < g.ts_us) {
            accel_.pop_front();
        }
        if (accel_.size() < 2U || g.ts_us > accel_[1].ts_us) {
            break;
        }
        const MotionSample& a0 = accel_[0];
        const MotionSample& a1 = accel_[1];
        const int64_t dt = a1.ts_us - a0.ts_us;
        if (dt <= 0 || dt > max_accel_gap_us_) {
            gyro_.pop_front();
            ++dropped_;
            continue;
        }
        const double alpha = static_cast<double>(g.ts_us - a0.ts_us) / static_cast<double>(dt);
        if (g.ts_us > last_ready_us_) {
            CameraImuSample sample;
            sample.device_us = g.ts_us;
            sample.ax = static_cast<float>(static_cast<double>(a0.x) + alpha * (static_cast<double>(a1.x) - static_cast<double>(a0.x)));
            sample.ay = static_cast<float>(static_cast<double>(a0.y) + alpha * (static_cast<double>(a1.y) - static_cast<double>(a0.y)));
            sample.az = static_cast<float>(static_cast<double>(a0.z) + alpha * (static_cast<double>(a1.z) - static_cast<double>(a0.z)));
            sample.gx = g.x;
            sample.gy = g.y;
            sample.gz = g.z;
            ready_.push_back(sample);
            last_ready_us_ = g.ts_us;
            while (ready_.size() > kMaxReadyQueue) {
                ready_.pop_front();
                ++dropped_;
            }
        }
        gyro_.pop_front();
    }
}

void RealSenseImuSynchronizer::drain(std::vector<CameraImuSample>& out, size_t max_samples) {
    out.clear();
    std::lock_guard<std::mutex> lock(mutex_);
    if (ready_.empty() || max_samples == 0U) {
        return;
    }
    if (ready_.size() > max_samples) {
        const size_t excess = ready_.size() - max_samples;
        for (size_t i = 0; i < excess; ++i) {
            ready_.pop_front();
        }
        dropped_ += excess;
    }
    out.reserve(ready_.size());
    for (const auto& s : ready_) {
        out.push_back(s);
    }
    ready_.clear();
}

uint64_t RealSenseImuSynchronizer::dropped() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
}

int RealSenseCamera::Config::effectiveDepthWidth() const noexcept {
    return depth_width > 0 ? depth_width : width;
}

int RealSenseCamera::Config::effectiveDepthHeight() const noexcept {
    return depth_height > 0 ? depth_height : height;
}

int RealSenseCamera::Config::effectiveDepthFps() const noexcept {
    return depth_fps > 0 ? depth_fps : fps;
}

int RealSenseCamera::Config::effectiveColorWidth() const noexcept {
    return color_width > 0 ? color_width : width;
}

int RealSenseCamera::Config::effectiveColorHeight() const noexcept {
    return color_height > 0 ? color_height : height;
}

bool RealSenseCamera::Config::colorEnabled() const noexcept {
    return output == RealSenseOutput::color || color_hz > 0;
}

bool RealSenseCamera::Config::stereoEnabled() const noexcept {
    return output == RealSenseOutput::ir_stereo;
}

bool RealSenseCamera::compiledWithSdk() noexcept {
#if defined(PURE_UAV_HAVE_REALSENSE) && PURE_UAV_HAVE_REALSENSE
    return true;
#else
    return false;
#endif
}

void RealSenseCamera::columnMajorToRowMajor(const float col_major[9], double row_major[9]) noexcept {
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            row_major[r * 3 + c] = static_cast<double>(col_major[c * 3 + r]);
        }
    }
}

void RealSenseCamera::invertExtrinsicsToColorToDepth(const double R_d2c_row[9], const double t_d2c_m[3], double R_c2d_row[9], double t_c2d_mm[3]) noexcept {
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            R_c2d_row[r * 3 + c] = R_d2c_row[c * 3 + r];
        }
    }
    for (int r = 0; r < 3; ++r) {
        const double t_m = -((R_c2d_row[r * 3 + 0] * t_d2c_m[0]) + (R_c2d_row[r * 3 + 1] * t_d2c_m[1]) + (R_c2d_row[r * 3 + 2] * t_d2c_m[2]));
        t_c2d_mm[r] = t_m * 1000.0;
    }
}

bool RealSenseCamera::validateConfig(const Config& cfg, std::string* error) {
    if (cfg.width < 320 || cfg.width > 1920 || cfg.height < 240 || cfg.height > 1080 || cfg.fps < 1 || cfg.fps > 120) {
        return setError(error, "RealSense resolution/fps out of range");
    }
    if (cfg.color_hz < 0 || cfg.color_hz > 60) {
        return setError(error, "RealSense color_hz must be in [0, 60]");
    }
    if (cfg.warmup_frames < 0 || cfg.warmup_frames > 120) {
        return setError(error, "RealSense warmup_frames must be in [0, 120]");
    }
    if (cfg.colorEnabled()) {
        const int cw = cfg.effectiveColorWidth();
        const int ch = cfg.effectiveColorHeight();
        if (cw != cfg.width || ch != cfg.height) {
            return setError(error, "RealSense color_width/color_height must match main width/height for shared-memory protocol");
        }
        if (cfg.color_fps < 0 || cfg.color_fps > 120) {
            return setError(error, "RealSense color_fps out of range");
        }
    }
    if (cfg.use_depth) {
        const int dw = cfg.effectiveDepthWidth();
        const int dh = cfg.effectiveDepthHeight();
        const int dfps = cfg.effectiveDepthFps();
        if (dw < 256 || dw > 1280 || dh < 144 || dh > 720 || dfps < 1 || dfps > 120) {
            return setError(error, "RealSense depth resolution/fps out of range");
        }
    }
    if (cfg.enable_imu) {
        if (cfg.gyro_fps < 50 || cfg.gyro_fps > 1000 || cfg.accel_fps < 50 || cfg.accel_fps > 1000) {
            return setError(error, "RealSense gyro_fps/accel_fps must be in [50, 1000]");
        }
    }
    if (cfg.exposure && (*cfg.exposure < 1 || *cfg.exposure > 200000)) {
        return setError(error, "RealSense exposure (us) must be in [1, 200000]");
    }
    if (cfg.gain && (*cfg.gain < 0 || *cfg.gain > 1024)) {
        return setError(error, "RealSense gain must be in [0, 1024]");
    }
    if (cfg.auto_exposure_limit_us && (*cfg.auto_exposure_limit_us < 1 || *cfg.auto_exposure_limit_us > 200000)) {
        return setError(error, "RealSense auto_exposure_limit_us must be in [1, 200000]");
    }
    if (cfg.auto_gain_limit && (*cfg.auto_gain_limit < 16 || *cfg.auto_gain_limit > 248)) {
        return setError(error, "RealSense auto_gain_limit must be in [16, 248]");
    }
    if (cfg.laser_power && (!std::isfinite(*cfg.laser_power) || *cfg.laser_power < 0.0F || *cfg.laser_power > 360.0F)) {
        return setError(error, "RealSense laser_power must be in [0, 360]");
    }
    if (error != nullptr) {
        error->clear();
    }
    return true;
}

struct RealSenseCamera::Impl {
    Config cfg;
    FramesCallback callback;
    std::atomic<bool> stop_requested{false};
    std::atomic<bool> running{false};
    std::thread worker;

    RealSenseImuSynchronizer imu_sync;

    mutable std::mutex color_mutex;
    cv::Mat latest_color_bgr;
    int64_t latest_color_host_ns = 0;
    uint64_t latest_color_seq = 0;

    mutable std::mutex info_mutex;
    DepthInfo depth_info;
    DepthRangeCalibration range_calibration;
    bool range_extrinsics_valid = false;
    std::string device_summary;

#if defined(PURE_UAV_HAVE_REALSENSE) && PURE_UAV_HAVE_REALSENSE
    rs2::context ctx;
    rs2::device device;
    rs2::sensor stereo_sensor;
    rs2::sensor color_sensor;
    rs2::sensor motion_sensor;
    bool stereo_started = false;
    bool color_started = false;
    bool motion_started = false;
    bool stereo_opened = false;
    bool color_opened = false;
    bool motion_opened = false;
    bool stereo_global_time = false;
    bool motion_global_time = false;
    double depth_scale_mm = 1.0;
    std::unique_ptr<rs2::syncer> syncer;

    void stopSensors() noexcept {
        const auto safeStop = [](rs2::sensor& s, bool& started, bool& opened) {
            if (started) {
                try {
                    s.stop();
                } catch (...) {
                }
                started = false;
            }
            if (opened) {
                try {
                    s.close();
                } catch (...) {
                }
                opened = false;
            }
        };
        safeStop(motion_sensor, motion_started, motion_opened);
        safeStop(color_sensor, color_started, color_opened);
        safeStop(stereo_sensor, stereo_started, stereo_opened);
        syncer.reset();
        motion_sensor = rs2::sensor();
        color_sensor = rs2::sensor();
        stereo_sensor = rs2::sensor();
        device = rs2::device();
    }

    void captureLoop() {
        uint64_t seq = 0;
        int warmup_left = cfg.warmup_frames;
        uint64_t last_color_seq = 0;
        bool logged_domain = false;
        std::vector<CameraImuSample> imu_batch;

        while (!stop_requested.load(std::memory_order_acquire)) {
            rs2::frameset fs;
            try {
                if (!syncer || !syncer->try_wait_for_frames(&fs, 100)) {
                    continue;
                }
            } catch (const rs2::error& e) {
                if (!stop_requested.load(std::memory_order_acquire)) {
                    std::fprintf(stderr, "[RealSense] 采集帧异常，退出采集线程: %s\n", e.what());
                }
                break;
            } catch (const std::exception& e) {
                if (!stop_requested.load(std::memory_order_acquire)) {
                    std::fprintf(stderr, "[RealSense] 采集异常，退出采集线程: %s\n", e.what());
                }
                break;
            }

            const int64_t host_ns = steadyNowNs();
            CameraFrames out;
            out.width = cfg.width;
            out.height = cfg.height;
            out.host_ns = host_ns;

            rs2::video_frame primary_frame = rs2::frame();
            if (cfg.output == RealSenseOutput::color) {
                auto color = fs.get_color_frame();
                if (!color) {
                    continue;
                }
                primary_frame = color;
                const cv::Mat bgr_view(color.get_height(), color.get_width(), CV_8UC3, const_cast<void*>(color.get_data()), static_cast<size_t>(color.get_stride_in_bytes()));
                out.color_encoded = bgr_view.isContinuous() ? bgr_view : bgr_view.clone();
                out.encoding = ColorEncoding::bgr;
                cv::cvtColor(bgr_view, out.gray, cv::COLOR_BGR2GRAY);
            } else {
                auto ir1 = fs.get_infrared_frame(1);
                if (!ir1) {
                    continue;
                }
                primary_frame = ir1;
                const cv::Mat left_view(ir1.get_height(), ir1.get_width(), CV_8UC1, const_cast<void*>(ir1.get_data()), static_cast<size_t>(ir1.get_stride_in_bytes()));
                out.gray = left_view.isContinuous() ? left_view : left_view.clone();

                if (cfg.output == RealSenseOutput::ir_stereo) {
                    auto ir2 = fs.get_infrared_frame(2);
                    if (!ir2) {
                        continue;
                    }
                    const cv::Mat right_view(ir2.get_height(), ir2.get_width(), CV_8UC1, const_cast<void*>(ir2.get_data()), static_cast<size_t>(ir2.get_stride_in_bytes()));
                    out.gray_right = right_view.isContinuous() ? right_view : right_view.clone();
                }

                // 异步 RGB 传感器只在有新彩色帧时附加浅拷贝（无额外 memcpy），限频交由 FramePublisher 统一控制。
                if (cfg.color_hz > 0) {
                    cv::Mat bgr;
                    int64_t color_ns = 0;
                    uint64_t color_seq = 0;
                    {
                        std::lock_guard<std::mutex> lock(color_mutex);
                        if (latest_color_seq != last_color_seq) {
                            bgr = latest_color_bgr;
                            color_ns = latest_color_host_ns;
                            color_seq = latest_color_seq;
                        }
                    }
                    if (!bgr.empty() && color_ns > 0 && host_ns - color_ns < 500000000LL) {
                        out.color_encoded = bgr;
                        out.encoding = ColorEncoding::bgr;
                        last_color_seq = color_seq;
                    }
                }
            }

            const auto domain = primary_frame.get_frame_timestamp_domain();
            if (cfg.global_time_enabled && stereo_global_time && domain != RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME) {
                // 等待 librealsense2 全局时钟回归收敛，避免首帧 hardware_clock 与后续 global_time 跳变混入 VIO。
                continue;
            }
            const int64_t ts_us = frameTimestampUs(primary_frame);
            if (!logged_domain) {
                logged_domain = true;
                long long actual_exp_us = -1;
                if (primary_frame.supports_frame_metadata(RS2_FRAME_METADATA_ACTUAL_EXPOSURE)) {
                    actual_exp_us = static_cast<long long>(primary_frame.get_frame_metadata(RS2_FRAME_METADATA_ACTUAL_EXPOSURE));
                }
                std::fprintf(stderr, "[RealSense] 视频时基域=%s 首帧时间戳=%lld us 实际曝光=%lld us\n", timestampDomainName(domain), static_cast<long long>(ts_us), actual_exp_us);
            }
            out.device_us = ts_us;
            out.exposure_mid_us = ts_us;
            if (domain == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME || domain == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME) {
                out.sys_us = ts_us;
            }

            if (cfg.use_depth) {
                auto depth = fs.get_depth_frame();
                if (depth) {
                    const cv::Mat raw_depth(depth.get_height(), depth.get_width(), CV_16UC1, const_cast<void*>(depth.get_data()), static_cast<size_t>(depth.get_stride_in_bytes()));
                    out.depth_mm = depthMillimeters(raw_depth, depth_scale_mm);
                    if (!out.depth_mm.empty()) {
                        out.has_depth = true;
                        out.depth_device_us = frameTimestampUs(depth);
                    }
                }
            }

            if (cfg.enable_imu) {
                imu_sync.drain(imu_batch, camera::kMaxImuSamplesPerFrame);
                out.imu = std::move(imu_batch);
            }

            if (warmup_left > 0) {
                --warmup_left;
                continue;
            }

            out.seq = ++seq;
            if (callback) {
                callback(out);
            }
        }
        running.store(false, std::memory_order_release);
    }
#endif  // PURE_UAV_HAVE_REALSENSE
};

RealSenseCamera::RealSenseCamera() : impl_(std::make_unique<Impl>()) {
}

RealSenseCamera::~RealSenseCamera() {
    stop();
}

bool RealSenseCamera::startWithFrames(const Config& cfg, FramesCallback callback, std::string* error) {
    if (running()) {
        return true;
    }
    if (!validateConfig(cfg, error)) {
        return false;
    }
    if (!callback) {
        return setError(error, "RealSense frames callback must not be empty");
    }

#if !(defined(PURE_UAV_HAVE_REALSENSE) && PURE_UAV_HAVE_REALSENSE)
    return setError(error, "librealsense2 support was not compiled in; install ros-humble-librealsense2 or librealsense2-dev and rebuild");
#else
    stop();
    impl_->cfg = cfg;
    impl_->callback = std::move(callback);
    impl_->stop_requested.store(false, std::memory_order_release);
    impl_->imu_sync.reset();
    {
        std::lock_guard<std::mutex> lock(impl_->color_mutex);
        impl_->latest_color_bgr.release();
        impl_->latest_color_host_ns = 0;
        impl_->latest_color_seq = 0;
    }
    {
        std::lock_guard<std::mutex> lock(impl_->info_mutex);
        impl_->depth_info = {};
        impl_->range_calibration = {};
        impl_->range_extrinsics_valid = false;
        impl_->device_summary.clear();
    }

    const auto fail = [&](const std::string& message) {
        impl_->stopSensors();
        return setError(error, message);
    };

    try {
        auto devices = impl_->ctx.query_devices();
        if (devices.size() == 0U) {
            return fail("未检测到 Intel RealSense 设备（请检查 USB 连接与 udev 权限）");
        }
        rs2::device selected;
        for (auto&& dev : devices) {
            const std::string serial = dev.supports(RS2_CAMERA_INFO_SERIAL_NUMBER) ? dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER) : "";
            if (cfg.serial_number.empty() || serial == cfg.serial_number) {
                selected = dev;
                break;
            }
        }
        if (!selected) {
            return fail("未找到指定序列号的 Intel RealSense 设备: " + cfg.serial_number);
        }
        impl_->device = selected;

        const std::string name = selected.supports(RS2_CAMERA_INFO_NAME) ? selected.get_info(RS2_CAMERA_INFO_NAME) : "RealSense";
        const std::string serial = selected.supports(RS2_CAMERA_INFO_SERIAL_NUMBER) ? selected.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER) : "unknown";
        const std::string fw = selected.supports(RS2_CAMERA_INFO_FIRMWARE_VERSION) ? selected.get_info(RS2_CAMERA_INFO_FIRMWARE_VERSION) : "unknown";
        const std::string usb = selected.supports(RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR) ? selected.get_info(RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR) : "unknown";
        {
            std::lock_guard<std::mutex> lock(impl_->info_mutex);
            impl_->device_summary = name + " sn=" + serial + " fw=" + fw + " usb=" + usb;
        }
        std::fprintf(stderr, "[RealSense] 已发现设备: %s (SN=%s, FW=%s, USB=%s)\n", name.c_str(), serial.c_str(), fw.c_str(), usb.c_str());

        rs2::sensor depth_sensor;
        rs2::sensor color_sensor;
        rs2::sensor motion_sensor;
        for (auto&& sensor : selected.query_sensors()) {
            if (!depth_sensor && sensor.is<rs2::depth_sensor>()) {
                depth_sensor = sensor;
            } else if (!color_sensor && sensor.is<rs2::color_sensor>()) {
                color_sensor = sensor;
            } else if (!motion_sensor && sensor.is<rs2::motion_sensor>()) {
                motion_sensor = sensor;
            }
        }

        const bool need_stereo = cfg.output != RealSenseOutput::color || cfg.use_depth;
        const bool need_color = cfg.colorEnabled();
        const bool need_imu = cfg.enable_imu;

        if (need_stereo && !depth_sensor) {
            return fail("设备缺少 Stereo/Depth 传感器");
        }
        if (need_color && !color_sensor) {
            return fail("设备缺少 RGB 彩色传感器");
        }
        if (need_imu && !motion_sensor) {
            return fail("设备缺少 Motion(IMU) 传感器（请确认设备为 D435i/D455 等带 IMU 型号，或在配置中设 enable_imu: false）");
        }

        std::vector<rs2::stream_profile> stereo_profiles;
        rs2::video_stream_profile ir1_profile;
        rs2::video_stream_profile ir2_profile;
        rs2::video_stream_profile depth_profile;
        if (need_stereo) {
            if (cfg.output == RealSenseOutput::ir_stereo || cfg.output == RealSenseOutput::ir_left) {
                ir1_profile = findVideoProfile(depth_sensor, RS2_STREAM_INFRARED, 1, cfg.width, cfg.height, RS2_FORMAT_Y8, cfg.fps, false);
                if (!ir1_profile) {
                    return fail("不支持请求的 Infrared 1 配置 " + std::to_string(cfg.width) + "x" + std::to_string(cfg.height) + "@" + std::to_string(cfg.fps) + " (USB=" + usb + "); 可用档位: " + describeVideoProfiles(depth_sensor, RS2_STREAM_INFRARED, 1, RS2_FORMAT_Y8));
                }
                stereo_profiles.push_back(ir1_profile);
            }
            if (cfg.output == RealSenseOutput::ir_stereo) {
                ir2_profile = findVideoProfile(depth_sensor, RS2_STREAM_INFRARED, 2, cfg.width, cfg.height, RS2_FORMAT_Y8, cfg.fps, false);
                if (!ir2_profile) {
                    return fail("不支持请求的 Infrared 2 配置 " + std::to_string(cfg.width) + "x" + std::to_string(cfg.height) + "@" + std::to_string(cfg.fps) + " (USB=" + usb + "); 可用档位: " + describeVideoProfiles(depth_sensor, RS2_STREAM_INFRARED, 2, RS2_FORMAT_Y8));
                }
                stereo_profiles.push_back(ir2_profile);
            }
            if (cfg.use_depth) {
                const int dw = cfg.effectiveDepthWidth();
                const int dh = cfg.effectiveDepthHeight();
                const int dfps = cfg.effectiveDepthFps();
                depth_profile = findVideoProfile(depth_sensor, RS2_STREAM_DEPTH, -1, dw, dh, RS2_FORMAT_Z16, dfps, false);
                if (!depth_profile) {
                    return fail("不支持请求的 Depth 配置 " + std::to_string(dw) + "x" + std::to_string(dh) + "@" + std::to_string(dfps) + " (USB=" + usb + "); 可用档位: " + describeVideoProfiles(depth_sensor, RS2_STREAM_DEPTH, -1, RS2_FORMAT_Z16));
                }
                stereo_profiles.push_back(depth_profile);
                impl_->depth_scale_mm = static_cast<double>(depth_sensor.as<rs2::depth_sensor>().get_depth_scale()) * 1000.0;
            }
        }

        rs2::video_stream_profile color_profile;
        if (need_color) {
            const int cw = cfg.effectiveColorWidth();
            const int ch = cfg.effectiveColorHeight();
            const bool auto_fps = cfg.output != RealSenseOutput::color && cfg.color_fps == 0;
            const int target_color_fps = cfg.color_fps > 0 ? cfg.color_fps : (auto_fps ? std::max(1, cfg.color_hz) : cfg.fps);
            color_profile = findVideoProfile(color_sensor, RS2_STREAM_COLOR, -1, cw, ch, RS2_FORMAT_BGR8, target_color_fps, auto_fps);
            if (!color_profile) {
                return fail("不支持请求的 Color 配置 " + std::to_string(cw) + "x" + std::to_string(ch) + "@" + std::to_string(target_color_fps) + " (USB=" + usb + "); 可用档位: " + describeVideoProfiles(color_sensor, RS2_STREAM_COLOR, -1, RS2_FORMAT_BGR8));
            }
        }

        std::vector<rs2::stream_profile> motion_profiles;
        if (need_imu) {
            auto gyro_profile = findMotionProfile(motion_sensor, RS2_STREAM_GYRO, cfg.gyro_fps);
            auto accel_profile = findMotionProfile(motion_sensor, RS2_STREAM_ACCEL, cfg.accel_fps);
            if (!gyro_profile || !accel_profile) {
                return fail("找不到 RealSense Motion(Gyro/Accel) 流配置");
            }
            motion_profiles.push_back(gyro_profile);
            motion_profiles.push_back(accel_profile);
            std::fprintf(stderr, "[RealSense] IMU 配置: Gyro=%d Hz Accel=%d Hz\n", gyro_profile.fps(), accel_profile.fps());
        }

        // 配置传感器选项（需在 open/start 前或后按传感器要求写入；D400 均支持在 open 前配置）。
        impl_->stereo_global_time = false;
        impl_->motion_global_time = false;
        if (need_stereo) {
            impl_->stereo_global_time = cfg.global_time_enabled && depth_sensor.supports(RS2_OPTION_GLOBAL_TIME_ENABLED);
            trySetOption(depth_sensor, RS2_OPTION_GLOBAL_TIME_ENABLED, cfg.global_time_enabled ? 1.0F : 0.0F, "stereo.global_time");
            trySetOption(depth_sensor, RS2_OPTION_EMITTER_ENABLED, cfg.emitter_enabled ? 1.0F : 0.0F, "stereo.emitter_enabled");
            if (cfg.laser_power) {
                trySetOption(depth_sensor, RS2_OPTION_LASER_POWER, *cfg.laser_power, "stereo.laser_power");
            }
            if (cfg.auto_exposure) {
                trySetOption(depth_sensor, RS2_OPTION_ENABLE_AUTO_EXPOSURE, *cfg.auto_exposure ? 1.0F : 0.0F, "stereo.auto_exposure");
                if (!*cfg.auto_exposure) {
                    if (cfg.exposure) {
                        trySetOption(depth_sensor, RS2_OPTION_EXPOSURE, static_cast<float>(*cfg.exposure), "stereo.exposure");
                    }
                    if (cfg.gain) {
                        trySetOption(depth_sensor, RS2_OPTION_GAIN, static_cast<float>(*cfg.gain), "stereo.gain");
                    }
                }
            }
            if (!cfg.auto_exposure || *cfg.auto_exposure) {
                if (cfg.auto_exposure_limit_us) {
                    trySetOption(depth_sensor, RS2_OPTION_AUTO_EXPOSURE_LIMIT_TOGGLE, 1.0F, "stereo.auto_exposure_limit_toggle");
                    trySetOption(depth_sensor, RS2_OPTION_AUTO_EXPOSURE_LIMIT, static_cast<float>(*cfg.auto_exposure_limit_us), "stereo.auto_exposure_limit");
                    std::fprintf(stderr, "[RealSense] 自动曝光上限已设为 %d us\n", *cfg.auto_exposure_limit_us);
                }
                if (cfg.auto_gain_limit) {
                    trySetOption(depth_sensor, RS2_OPTION_AUTO_GAIN_LIMIT_TOGGLE, 1.0F, "stereo.auto_gain_limit_toggle");
                    trySetOption(depth_sensor, RS2_OPTION_AUTO_GAIN_LIMIT, static_cast<float>(*cfg.auto_gain_limit), "stereo.auto_gain_limit");
                    std::fprintf(stderr, "[RealSense] 自动增益上限已设为 %d\n", *cfg.auto_gain_limit);
                }
            }
        }
        if (need_color) {
            if (cfg.output == RealSenseOutput::color) {
                impl_->stereo_global_time = cfg.global_time_enabled && color_sensor.supports(RS2_OPTION_GLOBAL_TIME_ENABLED);
            }
            trySetOption(color_sensor, RS2_OPTION_GLOBAL_TIME_ENABLED, cfg.global_time_enabled ? 1.0F : 0.0F, "color.global_time");
            if (cfg.color_auto_exposure) {
                trySetOption(color_sensor, RS2_OPTION_ENABLE_AUTO_EXPOSURE, *cfg.color_auto_exposure ? 1.0F : 0.0F, "color.auto_exposure");
                if (!*cfg.color_auto_exposure) {
                    if (cfg.color_exposure) {
                        trySetOption(color_sensor, RS2_OPTION_EXPOSURE, static_cast<float>(*cfg.color_exposure), "color.exposure");
                    }
                    if (cfg.color_gain) {
                        trySetOption(color_sensor, RS2_OPTION_GAIN, static_cast<float>(*cfg.color_gain), "color.gain");
                    }
                }
            }
            if (cfg.color_auto_white_balance) {
                trySetOption(color_sensor, RS2_OPTION_ENABLE_AUTO_WHITE_BALANCE, *cfg.color_auto_white_balance ? 1.0F : 0.0F, "color.auto_white_balance");
                if (!*cfg.color_auto_white_balance && cfg.color_white_balance) {
                    trySetOption(color_sensor, RS2_OPTION_WHITE_BALANCE, static_cast<float>(*cfg.color_white_balance), "color.white_balance");
                }
            }
        }
        if (need_imu) {
            impl_->motion_global_time = cfg.global_time_enabled && motion_sensor.supports(RS2_OPTION_GLOBAL_TIME_ENABLED);
            trySetOption(motion_sensor, RS2_OPTION_GLOBAL_TIME_ENABLED, cfg.global_time_enabled ? 1.0F : 0.0F, "motion.global_time");
        }

        // 读取内参和外参，构建 DepthInfo 与 DepthRangeCalibration。
        DepthInfo dinfo;
        DepthRangeCalibration range_cal;
        bool range_ext_valid = false;
        if (color_profile) {
            range_cal.color = toRangeCameraModel(color_profile.get_intrinsics());
        } else if (ir1_profile) {
            range_cal.color = toRangeCameraModel(ir1_profile.get_intrinsics());
        }
        if (!cfg.range_color_calibration_path.empty()) {
            RangeCameraModel override_color;
            std::string why;
            if (!loadRangeColorCalibration(cfg.range_color_calibration_path, cfg.width, cfg.height, override_color, &why)) {
                return fail(why);
            }
            range_cal.color = override_color;
        }
        if (depth_profile) {
            const rs2_intrinsics dk = depth_profile.get_intrinsics();
            dinfo.fx = dk.fx;
            dinfo.fy = dk.fy;
            dinfo.cx = dk.ppx;
            dinfo.cy = dk.ppy;
            dinfo.width = dk.width;
            dinfo.height = dk.height;
            range_cal.depth = toRangeCameraModel(dk);

            const rs2::video_stream_profile ref_profile = color_profile ? color_profile : ir1_profile;
            if (ref_profile) {
                const rs2_extrinsics ext_d2c = depth_profile.get_extrinsics_to(ref_profile);
                double R_d2c_row[9] = {};
                columnMajorToRowMajor(ext_d2c.rotation, R_d2c_row);
                const double t_d2c_m[3] = {ext_d2c.translation[0], ext_d2c.translation[1], ext_d2c.translation[2]};
                for (int i = 0; i < 9; ++i) {
                    range_cal.R_depth_to_color.val[i] = R_d2c_row[i];
                }
                for (int i = 0; i < 3; ++i) {
                    range_cal.t_depth_to_color_m[i] = t_d2c_m[i];
                }
                invertExtrinsicsToColorToDepth(R_d2c_row, t_d2c_m, dinfo.R_c2d, dinfo.t_mm);
                range_ext_valid = static_cast<bool>(color_profile) && range_cal.valid();
            }
        }
        {
            std::lock_guard<std::mutex> lock(impl_->info_mutex);
            impl_->depth_info = dinfo;
            impl_->range_calibration = range_cal;
            impl_->range_extrinsics_valid = range_ext_valid;
        }

        // 启动各传感器。
        impl_->syncer = std::make_unique<rs2::syncer>(2);

        if (need_stereo) {
            impl_->stereo_sensor = depth_sensor;
            impl_->stereo_sensor.open(stereo_profiles);
            impl_->stereo_opened = true;
            impl_->stereo_sensor.start(*impl_->syncer);
            impl_->stereo_started = true;
            std::fprintf(stderr, "[RealSense] Stereo 模块已启动: output=%s %dx%d@%d depth=%d emitter=%d\n", realSenseOutputName(cfg.output), cfg.width, cfg.height, cfg.fps, cfg.use_depth ? 1 : 0, cfg.emitter_enabled ? 1 : 0);
        }

        if (need_color) {
            impl_->color_sensor = color_sensor;
            impl_->color_sensor.open(color_profile);
            impl_->color_opened = true;
            if (cfg.output == RealSenseOutput::color) {
                impl_->color_sensor.start(*impl_->syncer);
            } else {
                impl_->color_sensor.start([this](const rs2::frame& f) {
                    const auto vf = f.as<rs2::video_frame>();
                    if (!vf) {
                        return;
                    }
                    const cv::Mat view(vf.get_height(), vf.get_width(), CV_8UC3, const_cast<void*>(vf.get_data()), static_cast<size_t>(vf.get_stride_in_bytes()));
                    cv::Mat copy = view.clone();
                    const int64_t now = steadyNowNs();
                    std::lock_guard<std::mutex> lock(impl_->color_mutex);
                    impl_->latest_color_bgr = std::move(copy);
                    impl_->latest_color_host_ns = now;
                    ++impl_->latest_color_seq;
                });
            }
            impl_->color_started = true;
            std::fprintf(stderr, "[RealSense] RGB 传感器已启动: %dx%d@%d BGR8\n", color_profile.width(), color_profile.height(), color_profile.fps());
        }

        if (need_imu) {
            impl_->motion_sensor = motion_sensor;
            try {
                impl_->motion_sensor.open(motion_profiles);
                impl_->motion_opened = true;
                auto imu_logged = std::make_shared<std::atomic<bool>>(false);
                impl_->motion_sensor.start([this, imu_logged](const rs2::frame& f) {
                    const auto mf = f.as<rs2::motion_frame>();
                    if (!mf) {
                        return;
                    }
                    const auto domain = mf.get_frame_timestamp_domain();
                    if (impl_->cfg.global_time_enabled && impl_->motion_global_time && domain != RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME) {
                        return;
                    }
                    const int64_t ts_us = frameTimestampUs(mf);
                    if (!imu_logged->exchange(true, std::memory_order_relaxed)) {
                        std::fprintf(stderr, "[RealSense] IMU 时基域=%s 首样本时间戳=%lld us\n", timestampDomainName(domain), static_cast<long long>(ts_us));
                    }
                    const rs2_vector data = mf.get_motion_data();
                    if (mf.get_profile().stream_type() == RS2_STREAM_ACCEL) {
                        impl_->imu_sync.pushAccel(ts_us, data.x, data.y, data.z);
                    } else if (mf.get_profile().stream_type() == RS2_STREAM_GYRO) {
                        impl_->imu_sync.pushGyro(ts_us, data.x, data.y, data.z);
                    }
                });
                impl_->motion_started = true;
            } catch (const rs2::error& e) {
                return fail(std::string("启动 RealSense 内置 IMU 失败（通常是缺少 udev 规则导致 /dev/iio:device* 无权限；请运行 sudo ./scripts/install_realsense_udev.sh 后重新插拔相机）: ") + e.what());
            }
        }

        impl_->running.store(true, std::memory_order_release);
        impl_->worker = std::thread([this] { impl_->captureLoop(); });
        if (error != nullptr) {
            error->clear();
        }
        return true;
    } catch (const rs2::error& e) {
        return fail(std::string("RealSense SDK 错误: ") + e.what());
    } catch (const std::exception& e) {
        return fail(std::string("RealSense 启动失败: ") + e.what());
    }
#endif
}

void RealSenseCamera::stop() noexcept {
    if (!impl_) {
        return;
    }
    impl_->stop_requested.store(true, std::memory_order_release);
    if (impl_->worker.joinable()) {
        impl_->worker.join();
    }
    impl_->running.store(false, std::memory_order_release);
#if defined(PURE_UAV_HAVE_REALSENSE) && PURE_UAV_HAVE_REALSENSE
    impl_->stopSensors();
#endif
}

bool RealSenseCamera::running() const noexcept {
    return impl_ && impl_->running.load(std::memory_order_acquire);
}

RealSenseCamera::DepthInfo RealSenseCamera::depthInfo() const {
    if (!impl_) {
        return {};
    }
    std::lock_guard<std::mutex> lock(impl_->info_mutex);
    return impl_->depth_info;
}

DepthRangeCalibration RealSenseCamera::rangeCalibration() const {
    if (!impl_) {
        return {};
    }
    std::lock_guard<std::mutex> lock(impl_->info_mutex);
    if (!impl_->range_extrinsics_valid || !impl_->range_calibration.valid()) {
        return {};
    }
    return impl_->range_calibration;
}

std::string RealSenseCamera::deviceSummary() const {
    if (!impl_) {
        return {};
    }
    std::lock_guard<std::mutex> lock(impl_->info_mutex);
    return impl_->device_summary;
}

}  // namespace pure_uav
