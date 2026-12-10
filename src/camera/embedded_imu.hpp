// AR0234 双目相机左侧 160 px 数据条解码：11 组 IMU + 硬件曝光起止时间。
//
// 协议（实机确认，与 calibration_for_vio/stereo_imu/ar0234_strip_decoder.py 一致）：
//   x ∈ [0, 160) 为数据条；96 行 8x8 色块，每行 20 块：
//     col [0,1] 同步头、[2..9] 字节0、[10..17] 字节1、[18,19] 同步尾；比特 LSB-first。
//   192 字节载荷（大端）：uint16 magic(0x101B) + 6B 保留 + uint32 t_soe + uint32 t_eoe，
//   随后 11 组 16 B：uint32 ts_us + int16 ax,ay,az + int16 gx,gy,gz。
// 相邻两帧的 IMU 样本首尾重叠 1 个时间戳，消费方按时间戳去重。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "color_frame.hpp"

namespace pure_uav {

// 单帧条码的原始解码结果；时间戳为设备的 32 位微秒计数，未做回绕展开。
struct EmbeddedImuFrame {
    bool valid = false;
    uint32_t magic = 0;
    uint32_t t_soe_us = 0;  // 曝光起始
    uint32_t t_eoe_us = 0;  // 曝光结束
    std::vector<CameraImuSample> samples;  // 11 组；device_us 存放 32 位原始时间戳
};

/// 从整幅灰度图（含左侧数据条）解码一帧。
/// @param gray_full CV_8UC1 原始灰度帧；数据条位于 x ∈ [0, strip_width)。
/// @param strip_width 数据条宽度，标准为 160。
bool decodeEmbeddedImuStrip(const cv::Mat& gray_full, int strip_width, EmbeddedImuFrame& out, std::string* error = nullptr);

}  // namespace pure_uav
