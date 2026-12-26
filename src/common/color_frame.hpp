#pragma once

#include <cstdint>
#include <opencv2/core.hpp>
#include <vector>

namespace pure_uav {

enum class ColorEncoding { jpeg, rgb, yuyv, bgr };

// 相机内置 IMU 的单条采样（已换算为 SI 单位）。
struct CameraImuSample {
    int64_t device_us = 0;  // 设备硬件微秒时钟；采集层展开为 64 位单调
    float ax = 0.0F;        // m/s^2
    float ay = 0.0F;
    float az = 0.0F;
    float gx = 0.0F;  // rad/s
    float gy = 0.0F;
    float gz = 0.0F;
};

static_assert(sizeof(CameraImuSample) == 32, "CameraImuSample must stay 32 bytes to match the shared-memory ABI");

// 后端无关的完整采集帧；所有 Mat 仅在采集回调期间有效，消费者须同步复制。
struct CameraFrames {
    cv::Mat gray;           // CV_8UC1
    cv::Mat gray_right;     // CV_8UC1，双目右目；非双目后端为空
    cv::Mat depth_mm;       // CV_16UC1，无深度流时为空
    cv::Mat color_encoded;  // MJPG/RGB/YUYV 字节，或连续的 CV_8UC3 BGR 图
    ColorEncoding encoding = ColorEncoding::jpeg;
    int width = 0;
    int height = 0;
    uint64_t seq = 0;  // 从 1 起单调递增，两个共享内存通道共用同一编号
    int64_t host_ns = 0;
    int64_t device_us = 0;
    int64_t sys_us = 0;
    int64_t depth_device_us = 0;
    int64_t exposure_mid_us = 0;      // 曝光中点硬件时间；相机不提供时为 0
    std::vector<CameraImuSample> imu;       // 本帧携带的新 IMU 采样（去重、时间单调）
    bool has_depth = false;
};

struct EncodedColorFrame {
    cv::Mat bytes;
    ColorEncoding encoding = ColorEncoding::jpeg;
    int width = 0;
    int height = 0;
    int64_t host_ns = 0;
    int64_t device_us = 0;
    uint64_t seq = 0;
    // 与彩色属于同一帧集的原生深度，单位毫米；异步消费者须一起复制。
    cv::Mat depth_mm;
    int64_t depth_device_us = 0;
    // 与彩色同 seq 的双目左右灰度（AR0234 等无深度图双目相机用）；无双目时为空。
    cv::Mat stereo_left_gray;
    cv::Mat stereo_right_gray;
};

}  // namespace pure_uav
