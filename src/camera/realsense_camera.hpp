// Intel RealSense D400 系列（如 D435i）相机采集：
// 支持双目红外（IR1/IR2 全局快门）、RGB 彩色、原生深度（Z16）与内置 IMU（BMI055/BMI085）。
// 帧回调同步执行；回调返回前必须完成所有帧数据复制。
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <vector>

#include "camera_frame.hpp"
#include "color_frame.hpp"
#include "pure_uav/depth_range.hpp"

namespace pure_uav {

enum class RealSenseOutput { ir_stereo, ir_left, color };

/// 解析配置中的 ir_stereo / ir_left / color 输出模式名。
bool parseRealSenseOutput(const std::string& text, RealSenseOutput* out) noexcept;
/// 返回输出模式对应的配置名。
const char* realSenseOutputName(RealSenseOutput output) noexcept;

/// 将 librealsense2 分离到达的 Accel 与 Gyro 流按陀螺时间戳线性插值合成为统一 IMU 样本。
/// 线程安全；独立于 SDK，供采集线程和离线单元测试共用。
class RealSenseImuSynchronizer {
  public:
    static constexpr int64_t kDefaultMaxAccelGapUs = 200000;  // 200 ms

    explicit RealSenseImuSynchronizer(int64_t max_accel_gap_us = kDefaultMaxAccelGapUs) noexcept;

    void reset() noexcept;
    void pushAccel(int64_t ts_us, float ax, float ay, float az);
    void pushGyro(int64_t ts_us, float gx, float gy, float gz);

    /// 取出全部已同步样本（最多保留最新 max_samples 条），按 device_us 严格单调递增。
    void drain(std::vector<CameraImuSample>& out, size_t max_samples = camera::kMaxImuSamplesPerFrame);
    [[nodiscard]] uint64_t dropped() const noexcept;

  private:
    struct MotionSample {
        int64_t ts_us = 0;
        float x = 0.0F;
        float y = 0.0F;
        float z = 0.0F;
    };

    void trySyncLocked();

    static constexpr size_t kMaxRawQueue = 256U;
    static constexpr size_t kMaxReadyQueue = 512U;

    int64_t max_accel_gap_us_ = kDefaultMaxAccelGapUs;
    mutable std::mutex mutex_;
    std::deque<MotionSample> accel_;
    std::deque<MotionSample> gyro_;
    std::deque<CameraImuSample> ready_;
    int64_t last_accel_us_ = 0;
    int64_t last_gyro_us_ = 0;
    int64_t last_ready_us_ = 0;
    uint64_t dropped_ = 0;
};

class RealSenseCamera {
  public:
    struct Config {
        std::string serial_number;  // 为空时打开首个检测到的 RealSense 设备
        int width = 640;            // 主流（VIO 灰度 / 红外双目）宽
        int height = 480;           // 主流高
        int fps = 30;
        RealSenseOutput output = RealSenseOutput::ir_stereo;

        bool use_depth = false;
        int depth_width = 0;  // 0 表示跟随 width/height/fps
        int depth_height = 0;
        int depth_fps = 0;

        // 彩色通道采集控制：color_hz == 0 且 output != color 时不打开 RGB 传感器，省 USB 带宽与 CPU。
        int color_hz = 10;
        int color_width = 0;  // 0 表示跟随 width/height
        int color_height = 0;
        int color_fps = 0;  // 0 表示按 color_hz 自动选择不低于目标帧率的最小档位

        // 内置 IMU（D435i BMI055/BMI085）
        bool enable_imu = true;
        int gyro_fps = 200;
        int accel_fps = 200;

        // 红外散斑投射器：双目红外 VIO 必须关闭，避免散斑干扰特征跟踪。
        bool emitter_enabled = false;
        std::optional<float> laser_power;

        // 红外/深度模块曝光与增益控制（可选，不填则保留固件默认）
        std::optional<bool> auto_exposure;
        std::optional<int> exposure;                // 微秒（RealSense RS2_OPTION_EXPOSURE 单位为 us）
        std::optional<int> gain;
        std::optional<int> auto_exposure_limit_us;  // 开启自动曝光时的曝光上限（us，防运动模糊与曝光中点漂移）
        std::optional<int> auto_gain_limit;         // 开启自动曝光时的增益上限（D435i 范围 16..248）

        // RGB 相机控制（可选）
        std::optional<bool> color_auto_exposure;
        std::optional<int> color_exposure;
        std::optional<int> color_gain;
        std::optional<bool> color_auto_white_balance;
        std::optional<int> color_white_balance;

        // 启用 librealsense2 全局时钟域映射，使 IR/Depth/Color/IMU 共享同一微秒时基。
        bool global_time_enabled = true;
        int warmup_frames = 5;
        std::string range_color_calibration_path;

        [[nodiscard]] int effectiveDepthWidth() const noexcept;
        [[nodiscard]] int effectiveDepthHeight() const noexcept;
        [[nodiscard]] int effectiveDepthFps() const noexcept;
        [[nodiscard]] int effectiveColorWidth() const noexcept;
        [[nodiscard]] int effectiveColorHeight() const noexcept;
        [[nodiscard]] bool colorEnabled() const noexcept;
        [[nodiscard]] bool stereoEnabled() const noexcept;
    };

    struct DepthInfo {
        double fx = 0.0;
        double fy = 0.0;
        double cx = 0.0;
        double cy = 0.0;
        int width = 0;
        int height = 0;
        double t_mm[3] = {0.0, 0.0, 0.0};               // 彩色/参考相机 → 深度 的平移（mm）
        double R_c2d[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // 彩色/参考相机 → 深度 的旋转（行主序）
        [[nodiscard]] bool valid() const noexcept {
            return fx > 0.0 && fy > 0.0 && width > 0 && height > 0;
        }
    };

    using FramesCallback = std::function<void(const CameraFrames&)>;

    RealSenseCamera();
    ~RealSenseCamera();
    RealSenseCamera(const RealSenseCamera&) = delete;
    RealSenseCamera& operator=(const RealSenseCamera&) = delete;

    /// 打开 RealSense 设备、配置选定传感器并启动采集线程。
    bool startWithFrames(const Config& cfg, FramesCallback callback, std::string* error);
    /// 停止采集并释放设备；可重复调用。
    void stop() noexcept;
    [[nodiscard]] bool running() const noexcept;
    [[nodiscard]] DepthInfo depthInfo() const;
    [[nodiscard]] DepthRangeCalibration rangeCalibration() const;
    [[nodiscard]] std::string deviceSummary() const;

    /// 是否编译进了 librealsense2 支持。
    static bool compiledWithSdk() noexcept;
    /// 校验配置合法性，不访问硬件。
    static bool validateConfig(const Config& cfg, std::string* error);
    /// 将 librealsense2 列主序 3x3 旋转矩阵转为行主序。
    static void columnMajorToRowMajor(const float col_major[9], double row_major[9]) noexcept;
    /// 将 Depth -> Target 外参（行主序旋转 + 米平移）求逆为 Target -> Depth（行主序旋转 + 毫米平移）。
    static void invertExtrinsicsToColorToDepth(const double R_d2c_row[9], const double t_d2c_m[3], double R_c2d_row[9], double t_c2d_mm[3]) noexcept;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace pure_uav
