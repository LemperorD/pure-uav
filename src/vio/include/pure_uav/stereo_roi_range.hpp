#pragma once

#include <opencv2/core.hpp>
#include <string>

#include "pure_uav/depth_range.hpp"

namespace pure_uav {

struct StereoCalibration {
    RangeCameraModel left;   // cam0（与彩色/检测流同光心）
    RangeCameraModel right;  // cam1
    // T_c1_c0：点从左目 cam0 变换到右目 cam1（与 Kalibr cam1.T_cn_cnm1 一致）。
    cv::Matx33d R_left_to_right = cv::Matx33d::eye();
    cv::Vec3d t_left_to_right_m = {0.0, 0.0, 0.0};

    [[nodiscard]] bool valid() const;
    [[nodiscard]] double baselineMeters() const;
};

struct StereoRangeSample {
    bool has_range = false;
    double range_m = 0.0;        // 从左目 cam0 光心到目标中心的欧氏距离 (m)
    double disparity_px = 0.0;   // 校正图上的水平视差 (px)
    double ncc = 0.0;            // 归一化互相关峰值 [-1, 1]
    double peak_margin = 0.0;    // 主峰与次峰之差（防对称灯条错配）
};

// 从 Kalibr 双目标定文件（如 src/vio/config/ar0234_stereo/kalibr_imucam_chain.yaml）读取左右目内参、畸变和 T_cn_cnm1。
bool loadStereoCalibration(const std::string& path, int width, int height, StereoCalibration& out, std::string* error = nullptr);

// 双目 ROI 极线局部视差测距器：
// 启动时执行一次 stereoRectify 并预计算映射表；运行时只对目标框小 ROI 与右目极线条带做局部 remap +
// TM_CCOEFF_NORMED 模板匹配 + 抛物线亚像素寻峰 + 次峰比校验，10 Hz 下单帧耗时约 1~2 ms。
class StereoRoiRanger {
  public:
    struct Options {
        double min_depth_m = 0.25;
        double max_depth_m = 6.0;
        double min_ncc = 0.55;
        double min_peak_margin = 0.08;
        double min_template_stddev = 6.0;
        double pad_fraction = 0.20;
        int min_pad_px = 6;
        int min_template_px = 20;
        int max_template_px = 180;
        int vertical_tolerance_px = 2;
    };

    StereoRoiRanger();
    explicit StereoRoiRanger(const Options& options);

    bool configure(const StereoCalibration& calibration);
    [[nodiscard]] bool configured() const {
        return configured_;
    }
    [[nodiscard]] double rectifiedFocalPx() const {
        return f_rect_;
    }
    [[nodiscard]] double fxBaseline() const {
        return fx_baseline_;
    }
    [[nodiscard]] StereoRangeSample measure(const cv::Mat& left_gray, const cv::Mat& right_gray, double u_px, double v_px, double w_px, double h_px) const;

  private:
    Options options_{};
    StereoCalibration calibration_{};
    bool configured_ = false;
    cv::Mat K0_, D0_, K1_, D1_;
    cv::Mat R0_, R1_, P0_, P1_, Q_;
    cv::Mat map0_x_, map0_y_;
    cv::Mat map1_x_, map1_y_;
    double f_rect_ = 0.0;
    double cx_rect_ = 0.0;
    double cy_rect_ = 0.0;
    double fx_baseline_ = 0.0;
};

}  // namespace pure_uav
