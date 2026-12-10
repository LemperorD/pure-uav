// Gazebo 相机 -> pure-uav V2 共享内存桥。
//
// 订阅 Gazebo 的 /camera (RGB_INT8) 与 /depth_camera (R_FLOAT32)，
// 按 camera_frame.hpp 的协议写两条通道：
//   vio   : gray8 + depth16(mm)
//   color : depth16(mm) + rgb24（ColorEncoding::rgb）
// 不依赖 OpenCV / Orbbec SDK，只链接 gz-transport + pure_camera_ipc。

#include <gz/msgs/image.pb.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <gz/transport/Node.hh>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "camera_frame.hpp"
#include "camera_shm.hpp"

namespace {

std::atomic<bool> interrupted{false};
void onSignal(int) {
    interrupted.store(true, std::memory_order_relaxed);
}

struct Options {
    std::string color_topic = "/camera";
    std::string depth_topic = "/depth_camera";
    std::string left_topic = "/camera_left";
    std::string right_topic = "/camera_right";
    std::string vio_channel = "/pure_uav_camera_vio";
    std::string vio_right_channel = "/pure_uav_camera_vio_right";
    std::string color_channel = "/pure_uav_camera_color";
    int width = 640;
    int height = 360;
    int fps = 30;
    int slots = 3;
    std::string dump_dir;
    int dump_frames = 0;
};

// OakD-Lite SDF: color HFOV 1.204, depth HFOV 1.274, 640x360.
constexpr double kColorFx = 465.74115647465027;
constexpr double kDepthFx = 432.496042035043;

struct LatestDepth {
    std::mutex mutex;
    std::vector<uint16_t> mm;
    int64_t host_ns = 0;
    bool valid = false;
};

class Bridge {
  public:
    Bridge(const Options& options, pure_uav::camera::ShmChannelWriter& vio, pure_uav::camera::ShmChannelWriter& vio_right, pure_uav::camera::ShmChannelWriter& color)
        : options_(options), vio_(vio), vio_right_(vio_right), color_(color) {
        depth_.mm.resize(static_cast<size_t>(options.width) * options.height);
    }

    void onDepth(const gz::msgs::Image& message) {
        if (message.width() != static_cast<uint32_t>(options_.width) || message.height() != static_cast<uint32_t>(options_.height)) {
            return;
        }
        const auto& data = message.data();
        const size_t pixels = static_cast<size_t>(options_.width) * options_.height;
        if (data.size() < pixels * sizeof(float)) {
            return;
        }
        const float* source = reinterpret_cast<const float*>(data.data());
        std::lock_guard<std::mutex> lock(depth_.mutex);
        for (size_t i = 0; i < pixels; ++i) {
            const float meters = source[i];
            if (!std::isfinite(meters) || meters <= 0.0F) {
                depth_.mm[i] = 0;
            } else {
                const unsigned mm = static_cast<unsigned>(meters * 1000.0F + 0.5F);
                depth_.mm[i] = static_cast<uint16_t>(mm > 65535U ? 65535U : mm);
            }
        }
        depth_.host_ns = pure_uav::camera::monotonicNs();
        depth_.valid = true;
        ++depth_msgs_;
    }

    // gz 图像 -> RGB888，兼容 RGB/RGBA/BGR 三种像素格式。
    static bool toRgb(const gz::msgs::Image& message, size_t pixels, std::vector<uint8_t>& rgb) {
        const auto format = message.pixel_format_type();
        const auto& data = message.data();
        if (format == gz::msgs::PixelFormatType::RGB_INT8 && data.size() >= pixels * 3) {
            std::memcpy(rgb.data(), data.data(), pixels * 3);
            return true;
        }
        if (format == gz::msgs::PixelFormatType::RGBA_INT8 && data.size() >= pixels * 4) {
            for (size_t i = 0; i < pixels; ++i) {
                rgb[i * 3 + 0] = static_cast<uint8_t>(data[i * 4 + 0]);
                rgb[i * 3 + 1] = static_cast<uint8_t>(data[i * 4 + 1]);
                rgb[i * 3 + 2] = static_cast<uint8_t>(data[i * 4 + 2]);
            }
            return true;
        }
        if (format == gz::msgs::PixelFormatType::BGR_INT8 && data.size() >= pixels * 3) {
            for (size_t i = 0; i < pixels; ++i) {
                rgb[i * 3 + 0] = static_cast<uint8_t>(data[i * 3 + 2]);
                rgb[i * 3 + 1] = static_cast<uint8_t>(data[i * 3 + 1]);
                rgb[i * 3 + 2] = static_cast<uint8_t>(data[i * 3 + 0]);
            }
            return true;
        }
        return false;
    }

    static void toGray(const std::vector<uint8_t>& rgb, size_t pixels, std::vector<uint8_t>& gray) {
        for (size_t i = 0; i < pixels; ++i) {
            gray[i] = static_cast<uint8_t>((rgb[i * 3 + 0] * 77U + rgb[i * 3 + 1] * 150U + rgb[i * 3 + 2] * 29U) >> 8);
        }
    }

    // 左目只缓存，不单独发布：必须和右目成对出现，两路 seq 才能一致。
    void onLeft(const gz::msgs::Image& message) {
        const int width = static_cast<int>(message.width());
        const int height = static_cast<int>(message.height());
        if (width != options_.width || height != options_.height || message.data().empty()) {
            return;
        }
        const size_t pixels = static_cast<size_t>(width) * height;
        std::vector<uint8_t> rgb(pixels * 3);
        if (!toRgb(message, pixels, rgb)) {
            ++unsupported_;
            return;
        }
        std::vector<uint8_t> gray(pixels);
        toGray(rgb, pixels, gray);
        std::lock_guard<std::mutex> lock(left_.mutex);
        left_.gray = std::move(gray);
        left_.host_ns = pure_uav::camera::monotonicNs();
        left_.valid = true;
    }

    void onRight(const gz::msgs::Image& message) {
        const int width = static_cast<int>(message.width());
        const int height = static_cast<int>(message.height());
        if (width != options_.width || height != options_.height || message.data().empty()) {
            return;
        }
        const size_t pixels = static_cast<size_t>(width) * height;
        std::vector<uint8_t> rgb(pixels * 3);
        if (!toRgb(message, pixels, rgb)) {
            ++unsupported_;
            return;
        }
        std::vector<uint8_t> gray(pixels);
        toGray(rgb, pixels, gray);

        std::vector<uint8_t> left_gray;
        int64_t left_ns = 0;
        {
            std::lock_guard<std::mutex> lock(left_.mutex);
            // 同一渲染帧的左右目相差通常 <10 ms；超过 100 ms 说明左目断了，宁可不发也不配错帧。
            if (!left_.valid || pure_uav::camera::monotonicNs() - left_.host_ns > 100000000LL) {
                return;
            }
            left_gray.swap(left_.gray);
            left_ns = left_.host_ns;
            left_.valid = false;
        }

        std::vector<uint16_t> depth_mm;
        {
            std::lock_guard<std::mutex> lock(depth_.mutex);
            if (depth_.valid && pure_uav::camera::monotonicNs() - depth_.host_ns <= 800000000LL) {
                depth_mm = depth_.mm;
            }
        }

        const uint64_t seq = ++seq_;
        const int64_t host_us = left_ns / 1000;

        pure_uav::camera::FrameMeta vio_meta;
        vio_meta.seq = seq;
        vio_meta.host_ns = left_ns;
        vio_meta.device_us = host_us;
        vio_meta.sys_us = host_us;
        vio_meta.depth_device_us = depth_mm.empty() ? 0 : host_us;
        vio_meta.gray_bytes = static_cast<uint32_t>(left_gray.size());
        vio_meta.width = static_cast<uint32_t>(width);
        vio_meta.height = static_cast<uint32_t>(height);
        if (!depth_mm.empty()) {
            vio_meta.depth_bytes = static_cast<uint32_t>(depth_mm.size() * sizeof(uint16_t));
            vio_meta.flags = pure_uav::camera::kFrameHasDepth;
        }
        const bool left_ok = vio_.publish(vio_meta, left_gray.data(), nullptr, nullptr, depth_mm.empty() ? nullptr : reinterpret_cast<const uint8_t*>(depth_mm.data()), nullptr);

        pure_uav::camera::FrameMeta right_meta;
        right_meta.seq = seq;
        right_meta.host_ns = pure_uav::camera::monotonicNs();
        right_meta.device_us = host_us;
        right_meta.sys_us = host_us;
        right_meta.gray_bytes = static_cast<uint32_t>(gray.size());
        right_meta.width = static_cast<uint32_t>(width);
        right_meta.height = static_cast<uint32_t>(height);
        const bool right_ok = vio_right_.publish(right_meta, gray.data(), nullptr, nullptr, nullptr, nullptr);

        if (!left_ok || !right_ok) {
            ++dropped_;
        } else {
            ++published_;
        }
    }

    void onColor(const gz::msgs::Image& message) {
        const int width = static_cast<int>(message.width());
        const int height = static_cast<int>(message.height());
        if (width != options_.width || height != options_.height || message.data().empty()) {
            return;
        }
        const auto format = message.pixel_format_type();
        const size_t pixels = static_cast<size_t>(width) * height;
        std::vector<uint8_t> rgb(pixels * 3);
        const auto& data = message.data();
        if (format == gz::msgs::PixelFormatType::RGB_INT8 && data.size() >= pixels * 3) {
            std::memcpy(rgb.data(), data.data(), pixels * 3);
        } else if (format == gz::msgs::PixelFormatType::RGBA_INT8 && data.size() >= pixels * 4) {
            for (size_t i = 0; i < pixels; ++i) {
                rgb[i * 3 + 0] = static_cast<uint8_t>(data[i * 4 + 0]);
                rgb[i * 3 + 1] = static_cast<uint8_t>(data[i * 4 + 1]);
                rgb[i * 3 + 2] = static_cast<uint8_t>(data[i * 4 + 2]);
            }
        } else if (format == gz::msgs::PixelFormatType::BGR_INT8 && data.size() >= pixels * 3) {
            for (size_t i = 0; i < pixels; ++i) {
                rgb[i * 3 + 0] = static_cast<uint8_t>(data[i * 3 + 2]);
                rgb[i * 3 + 1] = static_cast<uint8_t>(data[i * 3 + 1]);
                rgb[i * 3 + 2] = static_cast<uint8_t>(data[i * 3 + 0]);
            }
        } else {
            ++unsupported_;
            return;
        }

        std::vector<uint16_t> depth_mm;
        int64_t depth_ns = 0;
        {
            std::lock_guard<std::mutex> lock(depth_.mutex);
            if (depth_.valid && pure_uav::camera::monotonicNs() - depth_.host_ns <= 800000000LL) {
                depth_mm = depth_.mm;
                depth_ns = depth_.host_ns;
            }
        }

        const uint64_t seq = ++seq_;
        const int64_t host_ns = pure_uav::camera::monotonicNs();
        const int64_t host_us = host_ns / 1000;

        pure_uav::camera::FrameMeta color_meta;
        color_meta.seq = seq;
        color_meta.host_ns = host_ns;
        color_meta.device_us = host_us;
        color_meta.sys_us = host_us;
        color_meta.depth_device_us = depth_mm.empty() ? 0 : host_us;
        color_meta.width = static_cast<uint32_t>(width);
        color_meta.height = static_cast<uint32_t>(height);
        color_meta.color_bytes = static_cast<uint32_t>(rgb.size());
        color_meta.color_encoding = 1U;  // ColorEncoding::rgb（枚举顺序 jpeg=0, rgb=1, yuyv, bgr）
        if (!depth_mm.empty()) {
            color_meta.depth_bytes = static_cast<uint32_t>(depth_mm.size() * sizeof(uint16_t));
            color_meta.flags = pure_uav::camera::kFrameHasDepth;
        }
        if (!color_.publish(color_meta, nullptr, nullptr, nullptr, depth_mm.empty() ? nullptr : reinterpret_cast<const uint8_t*>(depth_mm.data()), rgb.data())) {
            ++dropped_;
        } else {
            ++published_;
            if (!depth_mm.empty()) {
                ++with_depth_;
            }
        }
        dump(rgb, depth_mm);
    }

    [[nodiscard]] uint64_t published() const {
        return published_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t dropped() const {
        return dropped_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] uint64_t unsupported() const {
        return unsupported_;
    }
    [[nodiscard]] uint64_t depthMessages() const {
        return depth_msgs_;
    }
    [[nodiscard]] uint64_t withDepth() const {
        return with_depth_;
    }

  private:
    void dump(const std::vector<uint8_t>& rgb, const std::vector<uint16_t>& depth_mm) {
        if (options_.dump_frames <= 0 || dumped_ >= options_.dump_frames) {
            return;
        }
        const std::string stem = options_.dump_dir + "/simcam_" + std::to_string(dumped_);
        std::ofstream ppm(stem + ".ppm", std::ios::binary);
        ppm << "P6\n" << options_.width << " " << options_.height << "\n255\n";
        ppm.write(reinterpret_cast<const char*>(rgb.data()), static_cast<std::streamsize>(rgb.size()));
        if (!depth_mm.empty()) {
            std::ofstream depth(stem + "_depth.bin", std::ios::binary);
            depth.write(reinterpret_cast<const char*>(depth_mm.data()), static_cast<std::streamsize>(depth_mm.size() * sizeof(uint16_t)));
        }
        ++dumped_;
    }

    // 左目缓存：右目到达时与左目成对发布，保证两路 seq 完全一致。
    struct PendingLeft {
        std::mutex mutex;
        std::vector<uint8_t> gray;
        int64_t host_ns = 0;
        bool valid = false;
    };

    Options options_;
    pure_uav::camera::ShmChannelWriter& vio_;
    pure_uav::camera::ShmChannelWriter& vio_right_;
    pure_uav::camera::ShmChannelWriter& color_;
    PendingLeft left_;
    LatestDepth depth_;
    std::atomic<uint64_t> seq_{0};
    std::atomic<uint64_t> published_{0};
    std::atomic<uint64_t> dropped_{0};
    std::atomic<uint64_t> unsupported_{0};
    std::atomic<uint64_t> depth_msgs_{0};
    std::atomic<uint64_t> with_depth_{0};
    int dumped_ = 0;
};

void fillStreamMeta(const Options& options, pure_uav::camera::StreamMeta& meta) {
    meta.width = static_cast<uint32_t>(options.width);
    meta.height = static_cast<uint32_t>(options.height);
    meta.fps = static_cast<uint32_t>(options.fps);
    meta.has_depth = 1;
    meta.color_encoding = 1U;  // ColorEncoding::rgb
    meta.depth_width = static_cast<uint32_t>(options.width);
    meta.depth_height = static_cast<uint32_t>(options.height);
    // 深度内参
    meta.fx = kDepthFx;
    meta.fy = kDepthFx;
    meta.cx = options.width / 2.0;
    meta.cy = options.height / 2.0;
    // 彩色内参（与 camera_sim.yaml / sim_640x360 一致）
    meta.color_fx = kColorFx;
    meta.color_fy = kColorFx;
    meta.color_cx = options.width / 2.0;
    meta.color_cy = options.height / 2.0;
    for (int i = 0; i < 9; ++i) {
        meta.R_c2d[i] = (i % 4 == 0) ? 1.0 : 0.0;
    }
    for (double& value : meta.t_mm) {
        value = 0.0;
    }
    for (double& value : meta.depth_distortion) {
        value = 0.0;
    }
    for (double& value : meta.color_distortion) {
        value = 0.0;
    }
    meta.range_calibration_valid = 1;
}

}  // namespace

int main(int argc, char** argv) {
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            std::printf(
                "用法: %s [--color-topic T] [--depth-topic T] [--left-topic T] [--right-topic T]\n"
                "          [--vio-channel N] [--vio-right-channel N] [--color-channel N]\n"
                "          [--width N] [--height N] [--fps N] [--dump-dir DIR --dump-frames N]\n",
                argv[0]);
            return 0;
        }
        if (i + 1 >= argc) {
            std::fprintf(stderr, "参数缺少值: %s\n", arg.c_str());
            return 2;
        }
        const std::string value = argv[++i];
        if (arg == "--color-topic") {
            options.color_topic = value;
        } else if (arg == "--depth-topic") {
            options.depth_topic = value;
        } else if (arg == "--left-topic") {
            options.left_topic = value;
        } else if (arg == "--right-topic") {
            options.right_topic = value;
        } else if (arg == "--vio-channel") {
            options.vio_channel = value;
        } else if (arg == "--vio-right-channel") {
            options.vio_right_channel = value;
        } else if (arg == "--color-channel") {
            options.color_channel = value;
        } else if (arg == "--width") {
            options.width = std::stoi(value);
        } else if (arg == "--height") {
            options.height = std::stoi(value);
        } else if (arg == "--fps") {
            options.fps = std::stoi(value);
        } else if (arg == "--dump-dir") {
            options.dump_dir = value;
        } else if (arg == "--dump-frames") {
            options.dump_frames = std::stoi(value);
        } else {
            std::fprintf(stderr, "未知参数: %s\n", arg.c_str());
            return 2;
        }
    }
    if (options.width <= 0 || options.height <= 0 || options.fps <= 0) {
        std::fprintf(stderr, "分辨率/fps 无效\n");
        return 2;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    pure_uav::camera::StreamMeta meta;
    fillStreamMeta(options, meta);

    pure_uav::camera::ShmChannelWriter vio;
    pure_uav::camera::ShmChannelWriter vio_right;
    pure_uav::camera::ShmChannelWriter color;
    std::string error;
    const size_t vio_payload = static_cast<size_t>(options.width) * options.height * 3U;
    const size_t color_payload = static_cast<size_t>(options.width) * options.height * 5U;
    if (!vio.create(options.vio_channel, pure_uav::camera::ChannelType::vio, meta, vio_payload, static_cast<size_t>(options.slots), &error)) {
        std::fprintf(stderr, "创建 VIO 通道失败: %s\n", error.c_str());
        return 1;
    }
    if (!vio_right.create(options.vio_right_channel, pure_uav::camera::ChannelType::vio, meta, vio_payload, static_cast<size_t>(options.slots), &error)) {
        std::fprintf(stderr, "创建右目 VIO 通道失败: %s\n", error.c_str());
        vio.close();
        return 1;
    }
    if (!color.create(options.color_channel, pure_uav::camera::ChannelType::color, meta, color_payload, static_cast<size_t>(options.slots), &error)) {
        std::fprintf(stderr, "创建彩色通道失败: %s\n", error.c_str());
        vio.close();
        vio_right.close();
        return 1;
    }
    vio.setSession(1, 0);
    vio_right.setSession(1, 0);
    color.setSession(1, 0);
    vio.markReady();
    vio_right.markReady();
    color.markReady();

    Bridge bridge(options, vio, vio_right, color);
    gz::transport::Node node;
    if (!node.Subscribe<gz::msgs::Image>(options.color_topic, [&bridge](const gz::msgs::Image& message) { bridge.onColor(message); })) {
        std::fprintf(stderr, "订阅彩色话题失败: %s\n", options.color_topic.c_str());
        return 1;
    }
    if (!node.Subscribe<gz::msgs::Image>(options.depth_topic, [&bridge](const gz::msgs::Image& message) { bridge.onDepth(message); })) {
        std::fprintf(stderr, "订阅深度话题失败: %s\n", options.depth_topic.c_str());
        return 1;
    }
    if (!node.Subscribe<gz::msgs::Image>(options.left_topic, [&bridge](const gz::msgs::Image& message) { bridge.onLeft(message); })) {
        std::fprintf(stderr, "订阅左目话题失败: %s\n", options.left_topic.c_str());
        return 1;
    }
    if (!node.Subscribe<gz::msgs::Image>(options.right_topic, [&bridge](const gz::msgs::Image& message) { bridge.onRight(message); })) {
        std::fprintf(stderr, "订阅右目话题失败: %s\n", options.right_topic.c_str());
        return 1;
    }
    std::fprintf(stderr, "[sim_camera] 已就绪: %dx%d@%d, color=%s depth=%s stereo=%s+%s, shm=%s/%s/%s\n", options.width, options.height, options.fps, options.color_topic.c_str(), options.depth_topic.c_str(), options.left_topic.c_str(),
                 options.right_topic.c_str(), options.vio_channel.c_str(), options.vio_right_channel.c_str(), options.color_channel.c_str());

    auto last = std::chrono::steady_clock::now();
    while (!interrupted.load(std::memory_order_relaxed)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const auto now = std::chrono::steady_clock::now();
        if (now - last >= std::chrono::seconds(1)) {
            last = now;
            std::fprintf(stderr, "[sim_camera] published=%llu with_depth=%llu depth_msgs=%llu dropped=%llu unsupported_format=%llu\n", static_cast<unsigned long long>(bridge.published()), static_cast<unsigned long long>(bridge.withDepth()), static_cast<unsigned long long>(bridge.depthMessages()),
                         static_cast<unsigned long long>(bridge.dropped()), static_cast<unsigned long long>(bridge.unsupported()));
        }
    }

    vio.markClosing();
    vio_right.markClosing();
    color.markClosing();
    vio.close();
    vio_right.close();
    color.close();
    std::fprintf(stderr, "[sim_camera] 已停止，共享内存通道已清理\n");
    return 0;
}
