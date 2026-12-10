// Linux UVC/V4L2 相机采集：支持 MJPG/YUYV、可配置裁剪与三种视图输出。
// 帧回调同步执行；回调返回前必须完成所有帧数据复制。
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <opencv2/core.hpp>
#include <optional>
#include <string>

#include "color_frame.hpp"

namespace pure_uav {

enum class UvcView { left, right, stitched, stereo };

/// 解析配置中的 left/right/stitched/stereo 视图名。
bool parseUvcView(const std::string& text, UvcView* out) noexcept;
/// 返回视图对应的配置名。
const char* uvcViewName(UvcView view) noexcept;
/// 解析配置中的 MJPG/JPEG 或 YUYV 像素格式。
bool parseUvcPixelFormat(const std::string& text, ColorEncoding* out) noexcept;

class UvcCamera {
  public:
    struct Config {
        std::string device = "/dev/video0";
        int width = 4000;   // V4L2 原始输出宽度，不是裁剪后的宽度
        int height = 1200;  // V4L2 原始输出高度
        int fps = 60;
        ColorEncoding pixel_format = ColorEncoding::jpeg;
        UvcView view = UvcView::left;
        cv::Rect left_rect{160, 0, 1920, 1200};
        cv::Rect right_rect{2080, 0, 1920, 1200};
        int warmup_frames = 0;

        // 彩色解码频率（Hz）。VIO 只要灰度，灰度解码约为 BGR 的 1/3 成本；
        // 彩色只在检测需要的时刻解码，其余帧 color_encoded 为空。0 = 永不解彩色。
        // 通常与 channels.color_max_hz 对齐，采集服务器会覆盖为同一个值。
        int color_hz = 10;

        // 左侧数据条内嵌 IMU：开启后每帧解出 11 组 IMU 与曝光时间，填入 CameraFrames::imu。
        bool embedded_imu = false;
        int strip_width = 160;  // 数据条宽度，标准 160（20 个 8 px 块）
        // 解码缩放因子：1 = 原分辨率（4000x1200 -> 1920x1200）；2 = MJPG 1/2 IDCT 直接解半分辨率（2000x600 -> 960x600，耗时约降 2/3）。
        int decode_scale = 1;

        // 未配置的控件保持设备当前值；显式配置后必须写回校验成功。
        std::optional<bool> auto_exposure;
        std::optional<int> exposure;  // V4L2 绝对曝光，单位 100 us
        std::optional<int> gain;
        std::optional<bool> auto_white_balance;
        std::optional<int> white_balance;  // K
        std::optional<int> brightness;
        std::optional<int> contrast;
        std::optional<int> sharpness;
        std::optional<int> backlight_compensation;
        std::optional<int> power_line_frequency;

        [[nodiscard]] int outputWidth() const noexcept;
        [[nodiscard]] int outputHeight() const noexcept;
    };

    using FramesCallback = std::function<void(const CameraFrames&)>;

    UvcCamera();
    ~UvcCamera();
    UvcCamera(const UvcCamera&) = delete;
    UvcCamera& operator=(const UvcCamera&) = delete;

    /// 打开设备、校验实际模式并启动采集线程。
    /// @param callback 在采集线程同步调用；帧内 Mat 仅在回调期间有效。
    /// @param[out] error 启动失败原因。
    bool startWithFrames(const Config& cfg, FramesCallback callback, std::string* error);
    /// 停止采集并释放设备；可重复调用。
    void stop() noexcept;
    [[nodiscard]] bool running() const noexcept;

    /// 校验设备模式、视图和裁剪范围，不访问硬件。
    static bool validateConfig(const Config& cfg, std::string* error);
    /// 转换一帧 MJPG/YUYV 数据，供采集线程和离线回归共用。
    /// MJPG 输入为连续 CV_8UC1 字节流；YUYV 输入为带可选行 stride 的 CV_8UC2 图。
    /// want_color=false 时只解灰度（约为 BGR 解码的 1/3 耗时），color_encoded 留空。
    static bool convertFrame(const Config& cfg, const cv::Mat& source, uint64_t seq, int64_t host_ns, int64_t device_us, CameraFrames& out, std::string* error,
                             bool want_color = true);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace pure_uav
