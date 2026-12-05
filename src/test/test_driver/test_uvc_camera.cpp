#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "camera_shm.hpp"
#include "uvc_camera.hpp"

namespace {

using namespace pure_uav;
using namespace pure_uav::camera;

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

UvcCamera::Config testConfig() {
    UvcCamera::Config cfg;
    cfg.device = "/dev/video-test";
    cfg.width = 10;
    cfg.height = 4;
    cfg.fps = 60;
    cfg.left_rect = cv::Rect(2, 0, 4, 4);
    cfg.right_rect = cv::Rect(6, 0, 4, 4);
    return cfg;
}

cv::Mat syntheticSource() {
    cv::Mat source(4, 10, CV_8UC3);
    source.setTo(cv::Scalar(0, 0, 0));
    source(cv::Rect(2, 0, 4, 4)).setTo(cv::Scalar(30, 30, 220));
    source(cv::Rect(6, 0, 4, 4)).setTo(cv::Scalar(30, 200, 30));
    return source;
}

void checkCommonFrame(const UvcCamera::Config& cfg, const CameraFrames& frames) {
    check(frames.gray.type() == CV_8UC1 && frames.gray.cols == cfg.outputWidth() && frames.gray.rows == cfg.outputHeight(), "gray output dimensions/type changed");
    check(frames.width == cfg.outputWidth() && frames.height == cfg.outputHeight(), "frame metadata dimensions changed");
    check(frames.seq == 7 && frames.host_ns == 123456 && frames.device_us == 789, "frame identity/timestamps changed");
    check(frames.sys_us == 0 && frames.depth_device_us == 0 && !frames.has_depth && frames.depth_mm.empty(), "UVC fabricated depth/system timestamps");
}

void testMjpgViews() {
    const cv::Mat source = syntheticSource();
    std::vector<uint8_t> jpeg;
    check(cv::imencode(".jpg", source, jpeg), "synthetic JPEG encoding failed");
    const cv::Mat packet(1, static_cast<int>(jpeg.size()), CV_8UC1, const_cast<uint8_t*>(jpeg.data()));
    for (const UvcView view : {UvcView::left, UvcView::right, UvcView::stitched}) {
        UvcCamera::Config cfg = testConfig();
        cfg.view = view;
        CameraFrames frames;
        std::string error;
        check(UvcCamera::convertFrame(cfg, packet, 7, 123456, 789, frames, &error), error.c_str());
        checkCommonFrame(cfg, frames);
        if (view == UvcView::stitched) {
            check(frames.encoding == ColorEncoding::jpeg && frames.color_encoded.data == packet.data, "stitched MJPG was not preserved zero-copy");
            const cv::Mat decoded = cv::imdecode(frames.color_encoded, cv::IMREAD_COLOR);
            check(decoded.cols == 10 && decoded.rows == 4, "stitched JPEG dimensions changed");
            continue;
        }
        check(frames.encoding == ColorEncoding::bgr && frames.color_encoded.type() == CV_8UC3 && frames.color_encoded.isContinuous(), "cropped output is not compact BGR");
        const cv::Vec3b center = frames.color_encoded.at<cv::Vec3b>(2, 2);
        if (view == UvcView::left) {
            check(center[2] > 150 && center[2] > center[1] + 50, "left view selected the wrong pixels");
        } else {
            check(center[1] > 120 && center[1] > center[2] + 50, "right view selected the wrong pixels");
        }
    }
}

// OpenCV 4.5 没有 BGR→YUYV 的转换码，这里手工打包（测试只用平坦色块，2x1 平均足够）。
cv::Mat toYuyv(const cv::Mat& bgr) {
    cv::Mat yuv444;
    cv::cvtColor(bgr, yuv444, cv::COLOR_BGR2YUV);
    cv::Mat packed(bgr.rows, bgr.cols, CV_8UC2);
    for (int row = 0; row < bgr.rows; ++row) {
        const auto* src = yuv444.ptr<cv::Vec3b>(row);
        auto* dst = packed.ptr<uint8_t>(row);
        for (int col = 0; col + 1 < bgr.cols; col += 2) {
            dst[2 * col + 0] = src[col][0];
            dst[2 * col + 1] = static_cast<uint8_t>((src[col][1] + src[col + 1][1]) / 2);
            dst[2 * col + 2] = src[col + 1][0];
            dst[2 * col + 3] = static_cast<uint8_t>((src[col][2] + src[col + 1][2]) / 2);
        }
    }
    return packed;
}

void testYuyvPadding() {
    const cv::Mat packed = toYuyv(syntheticSource());
    const size_t stride = static_cast<size_t>(packed.cols) * 2U + 8U;
    std::vector<uint8_t> padded(stride * static_cast<size_t>(packed.rows), 0xCDU);
    for (int row = 0; row < packed.rows; ++row) {
        std::memcpy(padded.data() + stride * static_cast<size_t>(row), packed.ptr(row), static_cast<size_t>(packed.cols) * 2U);
    }
    const cv::Mat source(packed.rows, packed.cols, CV_8UC2, padded.data(), stride);
    UvcCamera::Config cfg = testConfig();
    cfg.pixel_format = ColorEncoding::yuyv;
    cfg.view = UvcView::right;
    CameraFrames frames;
    std::string error;
    check(UvcCamera::convertFrame(cfg, source, 7, 123456, 789, frames, &error), error.c_str());
    checkCommonFrame(cfg, frames);
    check(frames.encoding == ColorEncoding::bgr && frames.color_encoded.total() * frames.color_encoded.elemSize() == static_cast<size_t>(cfg.outputWidth()) * cfg.outputHeight() * 3U, "YUYV row padding leaked into output");
    const cv::Vec3b center = frames.color_encoded.at<cv::Vec3b>(2, 2);
    check(center[1] > center[2] + 30, "padded YUYV selected the wrong pixels");
}

void testValidation() {
    UvcView view = UvcView::left;
    ColorEncoding format = ColorEncoding::jpeg;
    check(parseUvcView("right", &view) && view == UvcView::right, "right view parsing failed");
    check(parseUvcView("stitched", &view) && view == UvcView::stitched, "stitched view parsing failed");
    check(!parseUvcView("unknown", &view), "unknown view accepted");
    check(parseUvcPixelFormat("YUYV", &format) && format == ColorEncoding::yuyv, "YUYV parsing failed");
    check(parseUvcPixelFormat("MJPG", &format) && format == ColorEncoding::jpeg, "MJPG parsing failed");
    check(!parseUvcPixelFormat("RGB", &format), "unsupported format accepted");

    UvcCamera::Config cfg = testConfig();
    cfg.left_rect.x = -1;
    std::string error;
    check(!UvcCamera::validateConfig(cfg, &error), "out-of-bounds crop accepted");
    cfg = testConfig();
    const cv::Mat invalid;
    CameraFrames frames;
    check(!UvcCamera::convertFrame(cfg, invalid, 7, 123456, 789, frames, &error) && frames.gray.empty(), "empty source frame accepted");
}

bool readAvailable(ShmChannelReader& reader, FrameMeta& meta, std::vector<uint8_t>& payload) {
    uint64_t session = 0;
    uint64_t generation = 0;
    for (int attempt = 0; attempt < 100; ++attempt) {
        if (reader.readLatest(meta, payload, session, generation)) {
            return true;
        }
        ::usleep(20000);
    }
    return false;
}

cv::Mat decodeServerColor(const FrameMeta& meta, const std::vector<uint8_t>& payload) {
    check(meta.depth_bytes == 0 && meta.gray_bytes == 0 && payload.size() == meta.color_bytes, "server color payload/depth layout is invalid");
    const cv::Mat bytes(1, static_cast<int>(meta.color_bytes), CV_8UC1, const_cast<uint8_t*>(payload.data()));
    const auto encoding = static_cast<ColorEncoding>(meta.color_encoding);
    if (encoding == ColorEncoding::jpeg) {
        return cv::imdecode(bytes, cv::IMREAD_COLOR);
    }
    const int channels = encoding == ColorEncoding::yuyv ? 2 : 3;
    check(static_cast<size_t>(meta.width) * meta.height * channels == payload.size(), "server raw color byte count is invalid");
    const cv::Mat pixels(static_cast<int>(meta.height), static_cast<int>(meta.width), CV_MAKETYPE(CV_8U, channels), bytes.data);
    cv::Mat bgr;
    if (encoding == ColorEncoding::yuyv) {
        cv::cvtColor(pixels, bgr, cv::COLOR_YUV2BGR_YUYV);
    } else if (encoding == ColorEncoding::rgb) {
        cv::cvtColor(pixels, bgr, cv::COLOR_RGB2BGR);
    } else {
        check(encoding == ColorEncoding::bgr, "server returned an unknown color encoding");
        bgr = pixels.clone();
    }
    return bgr;
}

void checkServer(const std::string& output_prefix) {
    ShmChannelReader vio;
    ShmChannelReader color;
    std::string error;
    check(vio.open(kVioChannel, ChannelType::vio, 3000, &error), error.c_str());
    check(color.open(kColorChannel, ChannelType::color, 3000, &error), error.c_str());
    const StreamMeta stream = vio.streamMeta();
    check(stream.width > 0 && stream.height > 0 && stream.fps > 0 && stream.has_depth == 0 && stream.range_calibration_valid == 0, "server UVC stream metadata is invalid");
    check(color.streamMeta().width == stream.width && color.streamMeta().height == stream.height && color.streamMeta().fps == stream.fps, "server channels disagree on stream mode");

    FrameMeta vio_meta;
    FrameMeta color_meta;
    std::vector<uint8_t> vio_payload;
    std::vector<uint8_t> color_payload;
    check(readAvailable(vio, vio_meta, vio_payload), "no VIO frame arrived from camera_server");
    check(readAvailable(color, color_meta, color_payload), "no color frame arrived from camera_server");
    check(vio_meta.width == stream.width && vio_meta.height == stream.height && vio_meta.gray_bytes == stream.width * stream.height && vio_meta.depth_bytes == 0 && (vio_meta.flags & kFrameHasDepth) == 0U, "server VIO frame dimensions/depth are invalid");
    check(vio_meta.seq > 0 && color_meta.seq > 0 && vio_meta.host_ns > 0 && color_meta.host_ns > 0, "server frame identity/timestamps are invalid");
    const cv::Mat gray(static_cast<int>(stream.height), static_cast<int>(stream.width), CV_8UC1, vio_payload.data());
    const cv::Mat bgr = decodeServerColor(color_meta, color_payload);
    check(!bgr.empty() && bgr.type() == CV_8UC3 && bgr.cols == static_cast<int>(stream.width) && bgr.rows == static_cast<int>(stream.height), "server color decode/dimensions are invalid");

    std::printf("PASS: camera_server %ux%u@%u view encoding=%u vio_seq=%llu color_seq=%llu\n", stream.width, stream.height, stream.fps, color_meta.color_encoding, static_cast<unsigned long long>(vio_meta.seq), static_cast<unsigned long long>(color_meta.seq));
    if (!output_prefix.empty()) {
        check(cv::imwrite(output_prefix + "_gray.png", gray), "failed to save server gray frame");
        check(cv::imwrite(output_prefix + "_color.jpg", bgr), "failed to save server color frame");
        std::printf("Saved %s_gray.png and %s_color.jpg\n", output_prefix.c_str(), output_prefix.c_str());
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 1) {
            testMjpgViews();
            testYuyvPadding();
            testValidation();
            std::puts("PASS: UVC MJPG/YUYV conversion, left/right/stitched views, padding and validation");
            return 0;
        }
        if (std::string(argv[1]) == "--server" && argc <= 3) {
            checkServer(argc == 3 ? argv[2] : "");
            return 0;
        }
        std::fprintf(stderr, "Usage: %s [--server [OUTPUT_PREFIX]]\n", argv[0]);
        return 2;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
