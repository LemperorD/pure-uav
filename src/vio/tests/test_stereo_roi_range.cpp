#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "pure_uav/stereo_roi_range.hpp"

using namespace pure_uav;

namespace {

int checks = 0;

void check(bool condition, const char* message) {
    ++checks;
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::string findAr0234Calibration() {
    const std::string rel = "src/vio/config/ar0234_stereo/kalibr_imucam_chain.yaml";
    for (auto dir = std::filesystem::current_path(); !dir.empty(); dir = dir.parent_path()) {
        const auto candidate = dir / rel;
        if (std::filesystem::exists(candidate)) {
            return candidate.string();
        }
        if (dir == dir.root_path()) break;
    }
    throw std::runtime_error("cannot locate AR0234 calibration file");
}

cv::Mat kMat(const RangeCameraModel& m) {
    return (cv::Mat_<double>(3, 3) << m.fx, 0.0, m.cx, 0.0, m.fy, m.cy, 0.0, 0.0, 1.0);
}

cv::Mat dMat(const RangeCameraModel& m) {
    cv::Mat d(1, 5, CV_64F);
    for (int i = 0; i < 5; ++i) d.at<double>(0, i) = m.distortion[static_cast<size_t>(i)];
    return d;
}

// 在给定平面深度 Z（cam0 系）渲染一块带非对称数字+双灯条纹理的装甲板，并按真实双目外参投影到左右两目原始图。
void renderSyntheticArmorStereo(const StereoCalibration& calib, double center_x_m, double center_y_m, double depth_z_m,
                                double plate_w_m, double plate_h_m, cv::Mat& left_raw, cv::Mat& right_raw,
                                double& out_u, double& out_v, double& out_w, double& out_h) {
    const int W = calib.left.width;
    const int H = calib.left.height;
    const cv::Mat K0 = kMat(calib.left);
    const cv::Mat D0 = dMat(calib.left);
    const cv::Mat K1 = kMat(calib.right);
    const cv::Mat D1 = dMat(calib.right);

    // 构造一块 128x96 的装甲板纹理（双竖灯条 + 中间非对称数字 "3" + 边框）。
    cv::Mat armor(96, 128, CV_8UC1, cv::Scalar(35));
    cv::rectangle(armor, cv::Rect(0, 0, 128, 96), cv::Scalar(70), 2);
    cv::rectangle(armor, cv::Rect(8, 12, 12, 72), cv::Scalar(245), cv::FILLED);    // 左灯条
    cv::rectangle(armor, cv::Rect(108, 12, 12, 72), cv::Scalar(245), cv::FILLED);  // 右灯条
    cv::putText(armor, "3", cv::Point(40, 76), cv::FONT_HERSHEY_SIMPLEX, 2.3, cv::Scalar(220), 6);
    cv::circle(armor, cv::Point(34, 24), 7, cv::Scalar(180), cv::FILLED);

    // 背景：非重复伪随机低对比纹理，模拟室内墙壁。
    left_raw = cv::Mat(H, W, CV_8UC1, cv::Scalar(90));
    right_raw = cv::Mat(H, W, CV_8UC1, cv::Scalar(90));
    for (int y = 0; y < H; ++y) {
        auto* rl = left_raw.ptr<uint8_t>(y);
        auto* rr = right_raw.ptr<uint8_t>(y);
        for (int x = 0; x < W; ++x) {
            const uint8_t bg = static_cast<uint8_t>(85 + ((x * 7 + y * 13) % 19));
            rl[x] = bg;
            rr[x] = bg;
        }
    }

    // 把装甲板平面（z = depth_z_m）上每个纹理像素采样到 cam0 / cam1。
    auto projectToImage = [&](const cv::Mat& K, const cv::Mat& D, const cv::Mat& rvec, const cv::Mat& tvec, cv::Mat& canvas,
                              double* bb_u, double* bb_v, double* bb_w, double* bb_h) {
        const std::vector<cv::Point3d> corners3d{
            {center_x_m - 0.5 * plate_w_m, center_y_m - 0.5 * plate_h_m, depth_z_m},
            {center_x_m + 0.5 * plate_w_m, center_y_m - 0.5 * plate_h_m, depth_z_m},
            {center_x_m + 0.5 * plate_w_m, center_y_m + 0.5 * plate_h_m, depth_z_m},
            {center_x_m - 0.5 * plate_w_m, center_y_m + 0.5 * plate_h_m, depth_z_m},
        };
        std::vector<cv::Point2d> corners2d;
        cv::projectPoints(corners3d, rvec, tvec, K, D, corners2d);

        std::vector<cv::Point2f> src_pts{{0.f, 0.f}, {static_cast<float>(armor.cols - 1), 0.f},
                                         {static_cast<float>(armor.cols - 1), static_cast<float>(armor.rows - 1)},
                                         {0.f, static_cast<float>(armor.rows - 1)}};
        std::vector<cv::Point2f> dst_pts;
        double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
        for (const auto& pt : corners2d) {
            dst_pts.emplace_back(static_cast<float>(pt.x), static_cast<float>(pt.y));
            min_x = std::min(min_x, pt.x);
            max_x = std::max(max_x, pt.x);
            min_y = std::min(min_y, pt.y);
            max_y = std::max(max_y, pt.y);
        }
        const cv::Mat H_mat = cv::getPerspectiveTransform(src_pts, dst_pts);
        cv::Mat warped, mask;
        cv::warpPerspective(armor, warped, H_mat, cv::Size(W, H), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
        cv::Mat ones(armor.size(), CV_8UC1, cv::Scalar(255));
        cv::warpPerspective(ones, mask, H_mat, cv::Size(W, H), cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));
        warped.copyTo(canvas, mask);
        if (bb_u) *bb_u = 0.5 * (min_x + max_x);
        if (bb_v) *bb_v = 0.5 * (min_y + max_y);
        if (bb_w) *bb_w = max_x - min_x;
        if (bb_h) *bb_h = max_y - min_y;
    };

    const cv::Mat zero_r = cv::Mat::zeros(3, 1, CV_64F);
    const cv::Mat zero_t = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat rvec1;
    cv::Rodrigues(cv::Mat(calib.R_left_to_right), rvec1);
    const cv::Mat tvec1 = (cv::Mat_<double>(3, 1) << calib.t_left_to_right_m[0], calib.t_left_to_right_m[1], calib.t_left_to_right_m[2]);

    projectToImage(K0, D0, zero_r, zero_t, left_raw, &out_u, &out_v, &out_w, &out_h);
    projectToImage(K1, D1, rvec1, tvec1, right_raw, nullptr, nullptr, nullptr, nullptr);
}

}  // namespace

int main() {
    try {
        const std::string calib_path = findAr0234Calibration();
        StereoCalibration calib;
        std::string error;
        check(loadStereoCalibration(calib_path, 960, 600, calib, &error), error.c_str());
        check(calib.valid(), "loaded AR0234 stereo calibration invalid");
        check(std::abs(calib.baselineMeters() - 0.062263) < 0.001, "AR0234 baseline mismatch");

        StereoRoiRanger ranger;
        check(ranger.configure(calib), "StereoRoiRanger::configure failed");
        check(ranger.rectifiedFocalPx() > 200.0 && ranger.fxBaseline() > 10.0, "invalid rectified focal/baseline");

        // 1. 多距离精度验证（含斜视角）：误差应 < 3%（近距 < 2 cm）
        struct Case {
            double x_m;
            double y_m;
            double z_m;
        };
        const std::vector<Case> cases{
            {0.0, 0.0, 0.80},
            {0.0, 0.0, 1.20},
            {0.25, -0.10, 1.80},
            {-0.30, 0.15, 2.50},
            {0.0, 0.0, 3.50},
        };
        for (const auto& c : cases) {
            cv::Mat left, right;
            double u = 0, v = 0, w = 0, h = 0;
            renderSyntheticArmorStereo(calib, c.x_m, c.y_m, c.z_m, 0.135, 0.125, left, right, u, v, w, h);
            const auto t0 = std::chrono::steady_clock::now();
            const StereoRangeSample sample = ranger.measure(left, right, u, v, w, h);
            const double elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            const double truth_r = std::sqrt(c.x_m * c.x_m + c.y_m * c.y_m + c.z_m * c.z_m);
            std::printf("  case (%.2f,%.2f,%.2f) truth=%.3fm meas=%.3fm err=%+.3fm disp=%.2fpx ncc=%.3f margin=%.3f time=%.2fms\n",
                        c.x_m, c.y_m, c.z_m, truth_r, sample.range_m, sample.range_m - truth_r, sample.disparity_px, sample.ncc, sample.peak_margin, elapsed_ms);
            check(sample.has_range, "stereo ROI failed to match valid textured armor");
            check(std::abs(sample.range_m - truth_r) <= std::max(0.04, 0.03 * truth_r), "stereo ROI range error exceeded 3%");
            check(sample.ncc >= 0.60 && sample.peak_margin >= 0.15, "stereo ROI NCC or peak margin unexpectedly low");
        }

        // 2. 纯平无纹理图必须拒绝
        cv::Mat flat(600, 960, CV_8UC1, cv::Scalar(128));
        const auto flat_sample = ranger.measure(flat, flat, 480.0, 300.0, 40.0, 36.0);
        check(!flat_sample.has_range, "flat featureless image must be rejected");

        // 3. 周期性重复条纹必须被次峰比拒绝（防对称灯条错配）
        cv::Mat stripes(600, 960, CV_8UC1, cv::Scalar(40));
        for (int x = 0; x < 960; x += 12) {
            cv::rectangle(stripes, cv::Rect(x, 0, 4, 600), cv::Scalar(230), cv::FILLED);
        }
        const auto stripe_sample = ranger.measure(stripes, stripes, 480.0, 300.0, 36.0, 36.0);
        check(!stripe_sample.has_range, "periodic ambiguous stripes must be rejected by second-peak margin");

        std::printf("PASS: %d stereo ROI epipolar range checks (real AR0234 calibration)\n", checks);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
