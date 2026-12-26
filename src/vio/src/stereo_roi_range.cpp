#include "pure_uav/stereo_roi_range.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

namespace pure_uav {
namespace {

bool parseCameraNode(const cv::FileNode& cam, int width, int height, const char* name, RangeCameraModel& out, std::string* error) {
    auto fail = [&](const std::string& msg) {
        if (error) *error = msg;
        return false;
    };
    if (cam.empty()) return fail(std::string("双目标定缺少 ") + name);
    std::string camera_model, distortion_model;
    cam["camera_model"] >> camera_model;
    cam["distortion_model"] >> distortion_model;
    if (camera_model != "pinhole" || distortion_model != "radtan") {
        return fail(std::string("双目标定 ") + name + " 只支持 pinhole/radtan");
    }
    const auto k = cam["intrinsics"];
    const auto d = cam["distortion_coeffs"];
    const auto size = cam["resolution"];
    if (!k.isSeq() || k.size() != 4 || !d.isSeq() || d.size() != 4 || !size.isSeq() || size.size() != 2) {
        return fail(std::string("双目标定 ") + name + " 内参/畸变/分辨率字段长度错误");
    }
    for (const auto& seq : {k, d, size}) {
        for (const auto& val : seq) {
            if (!val.isInt() && !val.isReal()) {
                return fail(std::string("双目标定 ") + name + " 参数必须为数值");
            }
        }
    }
    if (static_cast<int>(std::lround(static_cast<double>(size[0]))) != width || static_cast<int>(std::lround(static_cast<double>(size[1]))) != height) {
        return fail(std::string("双目标定 ") + name + " 分辨率与当前图像流不一致");
    }
    RangeCameraModel model;
    model.width = width;
    model.height = height;
    model.fx = static_cast<double>(k[0]);
    model.fy = static_cast<double>(k[1]);
    model.cx = static_cast<double>(k[2]);
    model.cy = static_cast<double>(k[3]);
    for (int i = 0; i < 4; ++i) {
        model.distortion[static_cast<size_t>(i)] = static_cast<double>(d[i]);
    }
    if (!model.valid()) {
        return fail(std::string("双目标定 ") + name + " 包含无效内参");
    }
    out = model;
    return true;
}

bool validOptions(const StereoRoiRanger::Options& o) {
    return std::isfinite(o.min_depth_m) && std::isfinite(o.max_depth_m) && o.min_depth_m > 0.05 && o.max_depth_m > o.min_depth_m &&
           std::isfinite(o.min_ncc) && o.min_ncc > 0.0 && o.min_ncc < 1.0 &&
           std::isfinite(o.min_peak_margin) && o.min_peak_margin >= 0.0 && o.min_peak_margin < 1.0 &&
           std::isfinite(o.min_template_stddev) && o.min_template_stddev >= 0.0 &&
           std::isfinite(o.pad_fraction) && o.pad_fraction >= 0.0 && o.pad_fraction <= 1.0 &&
           o.min_pad_px >= 0 && o.min_template_px >= 8 && o.max_template_px >= o.min_template_px &&
           o.vertical_tolerance_px >= 0 && o.vertical_tolerance_px <= 16;
}

cv::Mat intrinsicsMat(const RangeCameraModel& m) {
    return (cv::Mat_<double>(3, 3) << m.fx, 0.0, m.cx, 0.0, m.fy, m.cy, 0.0, 0.0, 1.0);
}

cv::Mat distortionMat(const RangeCameraModel& m) {
    cv::Mat d(1, 5, CV_64F);
    for (int i = 0; i < 5; ++i) {
        d.at<double>(0, i) = m.distortion[static_cast<size_t>(i)];
    }
    return d;
}

}  // namespace

double StereoCalibration::baselineMeters() const {
    return cv::norm(t_left_to_right_m);
}

bool StereoCalibration::valid() const {
    if (!left.valid() || !right.valid() || left.width != right.width || left.height != right.height) {
        return false;
    }
    for (double v : R_left_to_right.val) {
        if (!std::isfinite(v)) return false;
    }
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(t_left_to_right_m[i])) return false;
    }
    const double orth_err = cv::norm(cv::Mat(R_left_to_right.t() * R_left_to_right - cv::Matx33d::eye()));
    const double det = cv::determinant(R_left_to_right);
    const double baseline = baselineMeters();
    return orth_err < 1e-2 && std::abs(det - 1.0) < 1e-2 && baseline > 0.005 && baseline < 2.0;
}

bool loadStereoCalibration(const std::string& path, int width, int height, StereoCalibration& out, std::string* error) {
    out = {};
    if (error) error->clear();
    auto fail = [&](const std::string& msg) {
        if (error) *error = msg;
        return false;
    };
    try {
        cv::FileStorage file(path, cv::FileStorage::READ);
        if (!file.isOpened()) {
            return fail("无法打开双目标定文件: " + path);
        }
        StereoCalibration calib;
        if (!parseCameraNode(file["cam0"], width, height, "cam0", calib.left, error)) {
            return false;
        }
        if (!parseCameraNode(file["cam1"], width, height, "cam1", calib.right, error)) {
            return false;
        }
        const auto t_node = file["cam1"]["T_cn_cnm1"];
        if (t_node.empty() || !t_node.isSeq() || t_node.size() != 4) {
            return fail("双目标定缺少 4x4 的 cam1.T_cn_cnm1");
        }
        double mat[4][4]{};
        for (int r = 0; r < 4; ++r) {
            const auto row = t_node[r];
            if (!row.isSeq() || row.size() != 4) {
                return fail("双目标定 cam1.T_cn_cnm1 行长度不是 4");
            }
            for (int c = 0; c < 4; ++c) {
                if (!row[c].isInt() && !row[c].isReal()) {
                    return fail("双目标定 cam1.T_cn_cnm1 含非数值元素");
                }
                mat[r][c] = static_cast<double>(row[c]);
            }
        }
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                calib.R_left_to_right(r, c) = mat[r][c];
            }
            calib.t_left_to_right_m[r] = mat[r][3];
        }
        if (!calib.valid()) {
            return fail("双目标定外参 T_cn_cnm1 非正交或基线长度非法");
        }
        out = calib;
        return true;
    } catch (const cv::Exception& e) {
        return fail(std::string("双目标定解析异常: ") + e.what());
    }
}

StereoRoiRanger::StereoRoiRanger() = default;
StereoRoiRanger::StereoRoiRanger(const Options& options) : options_(options) {
}

bool StereoRoiRanger::configure(const StereoCalibration& calibration) {
    configured_ = false;
    if (!calibration.valid() || !validOptions(options_)) {
        return false;
    }
    try {
        calibration_ = calibration;
        K0_ = intrinsicsMat(calibration_.left);
        D0_ = distortionMat(calibration_.left);
        K1_ = intrinsicsMat(calibration_.right);
        D1_ = distortionMat(calibration_.right);
        const cv::Mat R(calibration_.R_left_to_right);
        const cv::Mat T = (cv::Mat_<double>(3, 1) << calibration_.t_left_to_right_m[0], calibration_.t_left_to_right_m[1], calibration_.t_left_to_right_m[2]);
        const cv::Size image_size(calibration_.left.width, calibration_.left.height);

        cv::stereoRectify(K0_, D0_, K1_, D1_, image_size, R, T, R0_, R1_, P0_, P1_, Q_, cv::CALIB_ZERO_DISPARITY, 0.0, image_size);

        f_rect_ = P0_.at<double>(0, 0);
        cx_rect_ = P0_.at<double>(0, 2);
        cy_rect_ = P0_.at<double>(1, 2);
        fx_baseline_ = -P1_.at<double>(0, 3);
        if (!std::isfinite(f_rect_) || f_rect_ <= 0.0 || !std::isfinite(fx_baseline_) || fx_baseline_ <= 0.0) {
            return false;
        }

        cv::initUndistortRectifyMap(K0_, D0_, R0_, P0_, image_size, CV_16SC2, map0_x_, map0_y_);
        cv::initUndistortRectifyMap(K1_, D1_, R1_, P1_, image_size, CV_16SC2, map1_x_, map1_y_);
        configured_ = !map0_x_.empty() && !map1_x_.empty();
        return configured_;
    } catch (const cv::Exception&) {
        configured_ = false;
        return false;
    }
}

StereoRangeSample StereoRoiRanger::measure(const cv::Mat& left_gray, const cv::Mat& right_gray, double u_px, double v_px, double w_px, double h_px) const {
    StereoRangeSample out;
    if (!configured_ || left_gray.empty() || right_gray.empty() || left_gray.type() != CV_8UC1 || right_gray.type() != CV_8UC1 ||
        left_gray.cols != calibration_.left.width || left_gray.rows != calibration_.left.height ||
        right_gray.cols != calibration_.right.width || right_gray.rows != calibration_.right.height ||
        !std::isfinite(u_px) || !std::isfinite(v_px) || !std::isfinite(w_px) || !std::isfinite(h_px) ||
        w_px <= 1.0 || h_px <= 1.0) {
        return out;
    }

    const int W = calibration_.left.width;
    const int H = calibration_.left.height;
    const double x1_raw = std::clamp(u_px - 0.5 * w_px, 0.0, static_cast<double>(W - 1));
    const double y1_raw = std::clamp(v_px - 0.5 * h_px, 0.0, static_cast<double>(H - 1));
    const double x2_raw = std::clamp(u_px + 0.5 * w_px, 0.0, static_cast<double>(W - 1));
    const double y2_raw = std::clamp(v_px + 0.5 * h_px, 0.0, static_cast<double>(H - 1));
    const std::vector<cv::Point2d> raw_pts{
        {u_px, v_px},
        {x1_raw, y1_raw},
        {x2_raw, y1_raw},
        {x1_raw, y2_raw},
        {x2_raw, y2_raw},
    };
    std::vector<cv::Point2d> rect_pts;
    try {
        cv::undistortPoints(raw_pts, rect_pts, K0_, D0_, R0_, P0_);
    } catch (const cv::Exception&) {
        return out;
    }
    if (rect_pts.size() != 5) {
        return out;
    }
    for (const auto& pt : rect_pts) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
            return out;
        }
    }

    const double u_r = rect_pts[0].x;
    const double v_r = rect_pts[0].y;
    double rx_min = rect_pts[1].x, rx_max = rect_pts[1].x;
    double ry_min = rect_pts[1].y, ry_max = rect_pts[1].y;
    for (size_t i = 2; i < 5; ++i) {
        rx_min = std::min(rx_min, rect_pts[i].x);
        rx_max = std::max(rx_max, rect_pts[i].x);
        ry_min = std::min(ry_min, rect_pts[i].y);
        ry_max = std::max(ry_max, rect_pts[i].y);
    }
    const double w_r = std::max(1.0, rx_max - rx_min);
    const double h_r = std::max(1.0, ry_max - ry_min);

    // 模板窗口：装甲板框向外微扩一圈纹理边，同时限幅到 [min_template_px, max_template_px]。
    const int pad_x = std::max(options_.min_pad_px, static_cast<int>(std::lround(options_.pad_fraction * w_r)));
    const int pad_y = std::max(options_.min_pad_px, static_cast<int>(std::lround(options_.pad_fraction * h_r)));
    const int tw = std::clamp(static_cast<int>(std::lround(w_r)) + 2 * pad_x, options_.min_template_px, std::min(options_.max_template_px, W - 4));
    const int th = std::clamp(static_cast<int>(std::lround(h_r)) + 2 * pad_y, options_.min_template_px, std::min(options_.max_template_px, H - 4));
    const int tx = std::clamp(static_cast<int>(std::lround(u_r)) - tw / 2, 0, W - tw);
    const int ty = std::clamp(static_cast<int>(std::lround(v_r)) - th / 2, 0, H - th);
    const cv::Rect tpl_rect(tx, ty, tw, th);

    // 只对局部 ROI 做 remap，不重映射整幅 960x600 图像。
    cv::Mat tpl_left;
    cv::remap(left_gray, tpl_left, map0_x_(tpl_rect), map0_y_(tpl_rect), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    cv::Scalar mean, stddev;
    cv::meanStdDev(tpl_left, mean, stddev);
    if (!std::isfinite(stddev[0]) || stddev[0] < options_.min_template_stddev) {
        return out;
    }

    // 有效深度范围对应的视差搜索区间 [d_min, d_max]。
    const int d_min = std::max(1, static_cast<int>(std::floor(fx_baseline_ / options_.max_depth_m)));
    const int d_max = std::max(d_min + 2, static_cast<int>(std::ceil(fx_baseline_ / options_.min_depth_m)));
    const int rx0 = std::max(0, tx - d_max);
    const int rx1 = std::min(W, tx - d_min + tw);
    const int ry0 = std::max(0, ty - options_.vertical_tolerance_px);
    const int ry1 = std::min(H, ty + th + options_.vertical_tolerance_px);
    if (rx1 - rx0 < tw + 2 || ry1 - ry0 < th) {
        return out;
    }
    const cv::Rect strip_rect(rx0, ry0, rx1 - rx0, ry1 - ry0);

    cv::Mat strip_right;
    cv::remap(right_gray, strip_right, map1_x_(strip_rect), map1_y_(strip_rect), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    cv::Mat response;
    cv::matchTemplate(strip_right, tpl_left, response, cv::TM_CCOEFF_NORMED);
    if (response.empty() || response.type() != CV_32FC1) {
        return out;
    }

    double best_val = -1.0;
    cv::Point best_loc(0, 0);
    cv::minMaxLoc(response, nullptr, &best_val, nullptr, &best_loc);
    if (!std::isfinite(best_val) || best_val < options_.min_ncc) {
        return out;
    }

    // 次峰比检查：抑制主峰水平邻域后找次高相关峰，防装甲板对称灯条错配。
    const int suppress_r = std::max(3, std::min(tw / 2, static_cast<int>(std::lround(0.30 * w_r))));
    double second_val = -1.0;
    bool has_second = false;
    for (int y = 0; y < response.rows; ++y) {
        const float* row = response.ptr<float>(y);
        for (int x = 0; x < response.cols; ++x) {
            if (std::abs(x - best_loc.x) <= suppress_r) {
                continue;
            }
            const double v = static_cast<double>(row[x]);
            if (std::isfinite(v) && (!has_second || v > second_val)) {
                second_val = v;
                has_second = true;
            }
        }
    }
    const double peak_margin = has_second ? (best_val - second_val) : best_val;
    if (has_second && peak_margin < options_.min_peak_margin) {
        return out;
    }

    // 沿极线方向抛物线亚像素寻峰。
    double delta_x = 0.0;
    if (best_loc.x > 0 && best_loc.x + 1 < response.cols) {
        const double c_l = static_cast<double>(response.at<float>(best_loc.y, best_loc.x - 1));
        const double c_0 = static_cast<double>(response.at<float>(best_loc.y, best_loc.x));
        const double c_r = static_cast<double>(response.at<float>(best_loc.y, best_loc.x + 1));
        const double denom = 2.0 * (c_l - 2.0 * c_0 + c_r);
        if (std::isfinite(denom) && std::abs(denom) > 1e-9) {
            delta_x = std::clamp((c_l - c_r) / denom, -0.5, 0.5);
        }
    }

    const double right_tx = static_cast<double>(rx0 + best_loc.x) + delta_x;
    const double disparity = static_cast<double>(tx) - right_tx;
    if (!std::isfinite(disparity) || disparity <= 0.5) {
        return out;
    }

    const double z_m = fx_baseline_ / disparity;
    const double xn = (u_r - cx_rect_) / f_rect_;
    const double yn = (v_r - cy_rect_) / f_rect_;
    const double range_m = z_m * std::sqrt(1.0 + xn * xn + yn * yn);
    if (!std::isfinite(range_m) || range_m < options_.min_depth_m || range_m > options_.max_depth_m) {
        return out;
    }

    out.has_range = true;
    out.range_m = range_m;
    out.disparity_px = disparity;
    out.ncc = best_val;
    out.peak_margin = peak_margin;
    return out;
}

}  // namespace pure_uav
