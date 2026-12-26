#pragma once

#include <memory>
#include <string>

#include "detection_runtime.hpp"
#include "pure_uav/depth_range.hpp"

namespace pure_uav::detection {

enum class MarkerMode {
    kAprilGrid,  // Kalibr AprilGrid（DICT_APRILTAG_36h11，默认 6x6、tag=8.8cm、spacing=2.64cm、id 0..35）
    kAruco,      // 单个大号 ArUco（DICT_4X4_50，适合 A4 打印 18 cm 远距测试）
};

struct MarkerBackendOptions {
    MarkerMode mode = MarkerMode::kAprilGrid;

    // Kalibr AprilGrid 参数（默认对齐用户 6x6 tag36H11 8.8cm / 2.64cm 铝板）
    int grid_cols = 6;
    int grid_rows = 6;
    double tag_size_m = 0.088;
    double tag_spacing_m = 0.0264;
    int start_id = 0;
    // 四边形候选阶段的降采样倍率（默认 2.0，ARM 上比 1.0 快 3~5 倍且不饿死 camera_server；
    // 亚像素角点与比特解码仍在原分辨率上进行）。
    float aprilgrid_decimate = 2.0F;

    // 单个 ArUco 参数（mode == kAruco）
    int aruco_id = -1;  // -1 = 接受任意 ID（取画面面积最大的一个）
    double aruco_size_m = 0.18;

    // 投射到图像上的虚拟目标框物理边长（m）。
    // 默认 0.135 m 与 config/test_guidance.yaml 的 visual_plate_width_m 对齐，
    // 使得近距不触发 selectPrimary 大框拒收、且方案 B+A 框宽交叉校验零改动直接通过。
    // <= 0 时退回真实板子/码外接框。
    double virtual_box_width_m = 0.135;

    // 可选：左目 cam0 内参/畸变，提供时自动启用 solvePnP 算出精确板心与三维直线距离。
    RangeCameraModel camera;
};

bool markerBackendAvailable() noexcept;

/// 解析 "COLS,ROWS,TAG_M,SPACING_M[,START_ID]" 到 options（自动把 mode 设为 kAprilGrid）。
bool parseAprilGridSpec(const std::string& spec, MarkerBackendOptions& options, std::string& error);

/// 描述标记后端配置，用于启动日志。
std::string describeMarkerBackend(const MarkerBackendOptions& options);

/// 创建标记检测后端（编译环境无 opencv2/aruco.hpp 时返回空指针）。
std::unique_ptr<InferenceBackend> makeMarkerBackend(const MarkerBackendOptions& options);

}  // namespace pure_uav::detection
