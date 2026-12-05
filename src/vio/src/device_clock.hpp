// 相机设备时钟 ↔ 主机单调时钟 ↔ Unix 微秒的换算。
//
// 用途：AR0234 双目相机把 IMU 采样和曝光起止时间戳放在同一个硬件时钟域里
// （左侧 160px 数据条）。硬件同步下 cam-IMU 之间没有时钟漂移，所以 VIO 不需要
// 再借飞控 IMU 建立时基——只要把设备微秒映射到主机 Unix 微秒即可。
//
// 做法：每收到一帧，记录 (host_ns, exposure_mid_us)，计算
//           offset = host_ns - device_us*1000
//       USB 传输/解码延迟只会让 offset 偏大，所以取最近窗口的 5% 分位数，
//       与 FcuClock 抗串口抖动的思路一致。
//
// 注意：固定延迟（曝光中点 → 帧到达）由标定的 timeshift_cam_imu 吸收，
// 不在这个类里处理。
#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>

namespace pure_uav {

class DeviceClock {
  public:
    DeviceClock() = default;

    // 加入一个样本：host_ns 是帧到达主机的 CLOCK_MONOTONIC，device_us 是相机
    // 硬件时钟（优先用曝光中点）。设备时间回退超过阈值视为相机重启，清空重来。
    void addSample(int64_t host_ns, uint64_t device_us);

    // 样本足够且最近有更新。
    bool valid() const;

    // 设备微秒 → 主机 Unix 微秒。未就绪或越界时返回 false。
    // 首次成功换算时锁定 system_clock 偏移，之后不再逐次取当前时间，避免校时抖动。
    bool deviceToUnixUs(uint64_t device_us, uint64_t& unix_us) const;

    int64_t offsetNs() const;
    size_t sampleCount() const;
    uint64_t lastDeviceUs() const;
    uint64_t timebaseResets() const {
        return timebase_resets_.load();
    }

    // 清空全部样本（启动、时间基重建）。
    void reset();

  private:
    void recomputeLocked() const;
    void clearLocked();

    static constexpr size_t kMaxSamples = 200;
    static constexpr size_t kMinSamples = 10;
    static constexpr int64_t kMaxAgeNs = 2000000000LL;  // 2 s
    static constexpr int64_t kRollbackUs = 200000;      // 设备时间倒退 >200ms 视为换时间基

    mutable std::mutex mtx_;
    std::deque<int64_t> offsets_;  // host_ns - device_us*1000
    int64_t last_host_ns_ = 0;
    uint64_t last_device_us_ = 0;
    mutable int64_t estimate_ns_ = 0;
    mutable bool has_estimate_ = false;
    size_t since_recompute_ = 0;
    mutable std::optional<int64_t> unix_offset_us_;
    std::atomic<uint64_t> timebase_resets_{0};
};

}  // namespace pure_uav
