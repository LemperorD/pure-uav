#pragma once

#include <cstdint>
#include <opencv2/core.hpp>

namespace pure_uav {

enum class ColorEncoding { jpeg, rgb, yuyv, bgr };

// 后端无关的完整采集帧；所有 Mat 仅在采集回调期间有效，消费者须同步复制。
struct CameraFrames {
    cv::Mat gray;           // CV_8UC1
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
};

}  // namespace pure_uav
