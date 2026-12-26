#include "marker_backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <unordered_map>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#if defined(__has_include)
#if __has_include(<opencv2/aruco.hpp>)
#define PURE_DETECTION_HAS_ARUCO 1
#include <opencv2/aruco.hpp>
#endif
#endif

#ifndef PURE_DETECTION_HAS_ARUCO
#define PURE_DETECTION_HAS_ARUCO 0
#endif

namespace pure_uav::detection {
namespace {

constexpr double kMinRangeM = 0.15;
constexpr double kMaxRangeM = 15.0;
constexpr double kMaxReprojRmsPx = 8.0;

std::vector<std::string> splitComma(const std::string& text) {
    std::vector<std::string> parts;
    std::stringstream ss(text);
    std::string item;
    while (std::getline(ss, item, ',')) {
        parts.push_back(item);
    }
    return parts;
}

bool parsePositiveDouble(const std::string& text, double& out) {
    try {
        size_t pos = 0;
        const double value = std::stod(text, &pos);
        if (pos != text.size() || !std::isfinite(value)) {
            return false;
        }
        out = value;
        return true;
    } catch (...) {
        return false;
    }
}

bool parseInt(const std::string& text, int& out) {
    try {
        size_t pos = 0;
        const int value = std::stoi(text, &pos);
        if (pos != text.size()) {
            return false;
        }
        out = value;
        return true;
    } catch (...) {
        return false;
    }
}

#if PURE_DETECTION_HAS_ARUCO

double quadArea(const std::vector<cv::Point2f>& q) {
    if (q.size() != 4U) {
        return 0.0;
    }
    double sum = 0.0;
    for (size_t i = 0; i < 4U; ++i) {
        const auto& a = q[i];
        const auto& b = q[(i + 1U) % 4U];
        sum += static_cast<double>(a.x) * b.y - static_cast<double>(b.x) * a.y;
    }
    return 0.5 * std::abs(sum);
}

void buildCameraMatrices(const RangeCameraModel& model, cv::Mat& K, cv::Mat& D) {
    K = (cv::Mat_<double>(3, 3) << model.fx, 0.0, model.cx, 0.0, model.fy, model.cy, 0.0, 0.0, 1.0);
    const bool has_extra = (model.distortion[4] != 0.0 || model.distortion[5] != 0.0 || model.distortion[6] != 0.0 || model.distortion[7] != 0.0);
    if (has_extra) {
        D = (cv::Mat_<double>(8, 1) << model.distortion[0], model.distortion[1], model.distortion[2], model.distortion[3], model.distortion[4], model.distortion[5], model.distortion[6], model.distortion[7]);
    } else {
        D = (cv::Mat_<double>(4, 1) << model.distortion[0], model.distortion[1], model.distortion[2], model.distortion[3]);
    }
}

double reprojectionRms(const std::vector<cv::Point3f>& obj_pts, const std::vector<cv::Point2f>& img_pts, const cv::Mat& K, const cv::Mat& D, const cv::Mat& rvec, const cv::Mat& tvec) {
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj_pts, rvec, tvec, K, D, proj);
    if (proj.size() != img_pts.size() || proj.empty()) {
        return 1e9;
    }
    double sq = 0.0;
    for (size_t i = 0; i < img_pts.size(); ++i) {
        const double dx = static_cast<double>(proj[i].x) - img_pts[i].x;
        const double dy = static_cast<double>(proj[i].y) - img_pts[i].y;
        sq += dx * dx + dy * dy;
    }
    return std::sqrt(sq / static_cast<double>(img_pts.size()));
}

struct PoseSolution {
    bool ok = false;
    cv::Mat rvec;
    cv::Mat tvec;
    double rms_px = 1e9;
};

PoseSolution solvePlanarPose(const std::vector<cv::Point3f>& obj_pts, const std::vector<cv::Point2f>& img_pts, const cv::Mat& K, const cv::Mat& D, bool single_square) {
    PoseSolution best;
    if (obj_pts.size() < 4U || obj_pts.size() != img_pts.size()) {
        return best;
    }
    const auto consider = [&](const cv::Mat& rvec, const cv::Mat& tvec) {
        if (rvec.empty() || tvec.empty()) {
            return;
        }
        cv::Mat r64, t64;
        rvec.convertTo(r64, CV_64F);
        tvec.convertTo(t64, CV_64F);
        const double tz = t64.at<double>(2);
        const double dist = cv::norm(t64);
        if (!std::isfinite(tz) || tz <= 0.05 || !std::isfinite(dist) || dist < kMinRangeM || dist > kMaxRangeM) {
            return;
        }
        const double rms = reprojectionRms(obj_pts, img_pts, K, D, r64, t64);
        if (std::isfinite(rms) && rms < best.rms_px) {
            best.ok = true;
            best.rvec = r64;
            best.tvec = t64;
            best.rms_px = rms;
        }
    };

    if (single_square && obj_pts.size() == 4U) {
        std::vector<cv::Mat> rvecs, tvecs;
        try {
            cv::solvePnPGeneric(obj_pts, img_pts, K, D, rvecs, tvecs, false, cv::SOLVEPNP_IPPE_SQUARE);
            for (size_t i = 0; i < rvecs.size() && i < tvecs.size(); ++i) {
                consider(rvecs[i], tvecs[i]);
            }
        } catch (...) {
        }
    } else if (obj_pts.size() == 4U) {
        std::vector<cv::Mat> rvecs, tvecs;
        try {
            cv::solvePnPGeneric(obj_pts, img_pts, K, D, rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
            for (size_t i = 0; i < rvecs.size() && i < tvecs.size(); ++i) {
                consider(rvecs[i], tvecs[i]);
            }
        } catch (...) {
        }
    }

    // 多点（>= 8）或兜底：用迭代 PnP 精修。
    try {
        cv::Mat rvec, tvec;
        const bool use_guess = best.ok;
        if (use_guess) {
            rvec = best.rvec.clone();
            tvec = best.tvec.clone();
        }
        if (cv::solvePnP(obj_pts, img_pts, K, D, rvec, tvec, use_guess, cv::SOLVEPNP_ITERATIVE)) {
            consider(rvec, tvec);
        }
    } catch (...) {
    }
    if (!best.ok || best.rms_px > kMaxReprojRmsPx) {
        best.ok = false;
    }
    return best;
}

bool emitCenteredBox(double u_c, double v_c, double half_u, double half_v, int img_w, int img_h, int class_id, float conf, FrameResult& result) {
    const double max_x = static_cast<double>(img_w) - 1.001;
    const double max_y = static_cast<double>(img_h) - 1.001;
    if (!std::isfinite(u_c) || !std::isfinite(v_c) || u_c < 3.0 || u_c > max_x - 3.0 || v_c < 3.0 || v_c > max_y - 3.0) {
        return false;
    }
    // 对称裁剪半宽高，保证输出框中心严格等于投射板心 (u_c, v_c) 且不越界。
    const double clamped_hu = std::min({half_u, u_c, max_x - u_c});
    const double clamped_hv = std::min({half_v, v_c, max_y - v_c});
    if (clamped_hu < 2.6 || clamped_hv < 2.6) {
        return false;
    }
    const float x1 = std::max(0.0F, static_cast<float>(u_c - clamped_hu));
    const float y1 = std::max(0.0F, static_cast<float>(v_c - clamped_hv));
    const float x2 = std::min(static_cast<float>(max_x), static_cast<float>(u_c + clamped_hu));
    const float y2 = std::min(static_cast<float>(max_y), static_cast<float>(v_c + clamped_hv));
    if (x2 <= x1 + 5.0F || y2 <= y1 + 5.0F) {
        return false;
    }
    result.boxes[0] = DetectionBox{x1, y1, x2, y2, conf, class_id};
    result.count = 1;
    result.present = true;
    result.u_px = 0.5 * (static_cast<double>(x1) + x2);
    result.v_px = 0.5 * (static_cast<double>(y1) + y2);
    result.w_px = static_cast<double>(x2 - x1);
    result.h_px = static_cast<double>(y2 - y1);
    result.conf = conf;
    result.class_id = class_id;
    return true;
}

class MarkerBackend final : public InferenceBackend {
  public:
    explicit MarkerBackend(MarkerBackendOptions options) : options_(std::move(options)) {
    }

    bool load(const RuntimeConfig& config, std::string& error) override {
        if (options_.mode == MarkerMode::kAprilGrid) {
            if (options_.grid_cols < 1 || options_.grid_cols > 20 || options_.grid_rows < 1 || options_.grid_rows > 20 || options_.tag_size_m <= 0.005 || options_.tag_spacing_m < 0.0 || options_.start_id < 0 || options_.start_id + options_.grid_cols * options_.grid_rows > 587) {
                error = "invalid AprilGrid board parameters";
                return false;
            }
            dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
            params_ = cv::aruco::DetectorParameters::create();
            // Kalibr AprilGrid 四角带黑色连接方格且每个 tag36h11 外框是 2 格黑边（10x10 格，非 OpenCV 默认 1 格），
            // 必须同时设 markerBorderBits=2 与 CORNER_REFINE_APRILTAG 才能稳定检出。
            // 降采样倍率（默认 2.0）只作用于粗找四边形阶段，大幅降低 ARM 耗时并避免抢占 camera_server。
            params_->markerBorderBits = 2;
            params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;
            params_->aprilTagQuadDecimate = std::clamp(options_.aprilgrid_decimate, 1.0F, 4.0F);
            params_->aprilTagQuadSigma = 0.0F;
            params_->aprilTagMinClusterPixels = 15;
            params_->aprilTagMinWhiteBlackDiff = 18;
            params_->minMarkerPerimeterRate = 0.03;
            params_->maxMarkerPerimeterRate = 4.0;
            params_->perspectiveRemovePixelPerCell = 8;
            params_->perspectiveRemoveIgnoredMarginPerCell = 0.25;
            params_->maxErroneousBitsInBorderRate = 0.5;
            params_->errorCorrectionRate = 0.8;
        } else {
            if (options_.aruco_size_m <= 0.005 || options_.aruco_size_m > 2.0 || options_.aruco_id < -1 || options_.aruco_id >= 50) {
                error = "invalid ArUco marker parameters";
                return false;
            }
            dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
            params_ = cv::aruco::DetectorParameters::create();
            params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
            params_->cornerRefinementWinSize = 3;
            params_->minMarkerPerimeterRate = 0.01;
            params_->maxMarkerPerimeterRate = 4.0;
            params_->perspectiveRemovePixelPerCell = 8;
            params_->perspectiveRemoveIgnoredMarginPerCell = 0.25;
            params_->maxErroneousBitsInBorderRate = 0.5;
        }

        config_ = config;
        out_class_ = (config_.target_class >= 0 && config_.target_class < config_.num_classes) ? config_.target_class : (config_.num_classes > 1 ? 1 : 0);
        out_conf_ = std::clamp(0.99F, static_cast<float>(config_.conf_thr), 1.0F);
        if (options_.camera.valid()) {
            buildCameraMatrices(options_.camera, K_, D_);
        }
        error.clear();
        return true;
    }

    bool infer(const cv::Mat& bgr, FrameResult& result, std::string& error) override {
        if (bgr.empty()) {
            error = "MarkerBackend: empty input image";
            return false;
        }
        const auto t0 = std::chrono::steady_clock::now();
        result.count = 0;
        result.present = false;
        result.has_range = false;
        result.range_m = 0.0;
        result.width = bgr.cols;
        result.height = bgr.rows;

        cv::Mat gray;
        if (bgr.channels() == 3) {
            cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
        } else if (bgr.channels() == 1) {
            gray = bgr;
        } else {
            error = "MarkerBackend: unsupported image channels";
            return false;
        }

        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners;
        cv::aruco::detectMarkers(gray, dict_, corners, ids, params_);

        const bool use_pnp = options_.camera.valid() && bgr.cols == options_.camera.width && bgr.rows == options_.camera.height;
        if (options_.mode == MarkerMode::kAprilGrid) {
            inferAprilGrid(ids, corners, bgr.cols, bgr.rows, use_pnp, result);
        } else {
            inferAruco(ids, corners, bgr.cols, bgr.rows, use_pnp, result);
        }

        result.infer_ms = static_cast<float>(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        error.clear();
        return true;
    }

    void close() noexcept override {
        dict_.release();
        params_.release();
    }

  private:
    void inferAprilGrid(const std::vector<int>& raw_ids, const std::vector<std::vector<cv::Point2f>>& raw_corners, int img_w, int img_h, bool use_pnp, FrameResult& result) const {
        const int max_id = options_.start_id + options_.grid_cols * options_.grid_rows - 1;
        // 按 ID 去重，同一 ID 只保留面积更大的检测。
        std::unordered_map<int, size_t> unique_idx;
        for (size_t i = 0; i < raw_ids.size(); ++i) {
            const int id = raw_ids[i];
            if (id < options_.start_id || id > max_id || raw_corners[i].size() != 4U) {
                continue;
            }
            auto it = unique_idx.find(id);
            if (it == unique_idx.end() || quadArea(raw_corners[i]) > quadArea(raw_corners[it->second])) {
                unique_idx[id] = i;
            }
        }
        if (unique_idx.empty()) {
            return;
        }

        const double pitch_m = options_.tag_size_m + options_.tag_spacing_m;
        const double board_w_m = options_.grid_cols * options_.tag_size_m + (options_.grid_cols - 1) * options_.tag_spacing_m;
        const double board_h_m = options_.grid_rows * options_.tag_size_m + (options_.grid_rows - 1) * options_.tag_spacing_m;

        if (use_pnp) {
            const auto buildPoints = [&](bool kalibr_rot180, std::vector<cv::Point3f>& obj_pts, std::vector<cv::Point2f>& img_pts) {
                obj_pts.clear();
                img_pts.clear();
                obj_pts.reserve(unique_idx.size() * 4U);
                img_pts.reserve(unique_idx.size() * 4U);
                for (const auto& kv : unique_idx) {
                    const int local_id = kv.first - options_.start_id;
                    const int col = local_id % options_.grid_cols;
                    const int row = local_id / options_.grid_cols;  // Kalibr row=0 在最底行，+y 向上
                    const float x0 = static_cast<float>(-0.5 * board_w_m + col * pitch_m);
                    const float x1 = static_cast<float>(x0 + options_.tag_size_m);
                    const float y0 = static_cast<float>(-0.5 * board_h_m + (options_.grid_rows - 1 - row) * pitch_m);
                    const float y1 = static_cast<float>(y0 + options_.tag_size_m);
                    if (kalibr_rot180) {
                        // Kalibr AprilGrid 每个 Tag 相对 OpenCV DICT_APRILTAG_36h11 旋转 180°：
                        // OpenCV corner 0(TL)→(x1,y1), 1(TR)→(x0,y1), 2(BR)→(x0,y0), 3(BL)→(x1,y0)
                        obj_pts.emplace_back(x1, y1, 0.0F);
                        obj_pts.emplace_back(x0, y1, 0.0F);
                        obj_pts.emplace_back(x0, y0, 0.0F);
                        obj_pts.emplace_back(x1, y0, 0.0F);
                    } else {
                        obj_pts.emplace_back(x0, y0, 0.0F);
                        obj_pts.emplace_back(x1, y0, 0.0F);
                        obj_pts.emplace_back(x1, y1, 0.0F);
                        obj_pts.emplace_back(x0, y1, 0.0F);
                    }
                    const auto& q = raw_corners[kv.second];
                    for (int k = 0; k < 4; ++k) {
                        img_pts.push_back(q[k]);
                    }
                }
            };

            std::vector<cv::Point3f> obj_pts;
            std::vector<cv::Point2f> img_pts;
            buildPoints(true, obj_pts, img_pts);
            PoseSolution sol = solvePlanarPose(obj_pts, img_pts, K_, D_, false);

            // 若多 Tag 时 Kalibr 180° 映射重投影误差偏大，自动尝试正向打印映射兼容自制板。
            if (unique_idx.size() >= 2U && (!sol.ok || sol.rms_px > 5.0)) {
                std::vector<cv::Point3f> up_obj;
                std::vector<cv::Point2f> up_img;
                buildPoints(false, up_obj, up_img);
                PoseSolution up_sol = solvePlanarPose(up_obj, up_img, K_, D_, false);
                if (up_sol.ok && up_sol.rms_px < 3.0 && (!sol.ok || up_sol.rms_px < 0.5 * sol.rms_px)) {
                    sol = std::move(up_sol);
                }
            }

            if (sol.ok) {
                std::vector<cv::Point3f> center3d{{0.0F, 0.0F, 0.0F}};
                std::vector<cv::Point2f> center2d;
                cv::projectPoints(center3d, sol.rvec, sol.tvec, K_, D_, center2d);
                const double range_m = cv::norm(sol.tvec);
                const double box_w_m = options_.virtual_box_width_m > 0.0 ? options_.virtual_box_width_m : board_w_m;
                const double half_u = 0.5 * options_.camera.fx * box_w_m / range_m;
                const double half_v = 0.5 * options_.camera.fy * box_w_m / range_m;
                if (!center2d.empty() && emitCenteredBox(center2d[0].x, center2d[0].y, half_u, half_v, img_w, img_h, out_class_, out_conf_, result)) {
                    result.has_range = true;
                    result.range_m = range_m;
                    return;
                }
            }
            // PnP 未收敛或板心不在画面内：不退回乱跳的局部子框，本帧按无目标处理（1 Hz 诊断日志）。
            const auto now = std::chrono::steady_clock::now();
            if (now - last_diag_log_ >= std::chrono::seconds(1)) {
                last_diag_log_ = now;
                double cu = -1.0, cv_px = -1.0, dist = 0.0;
                if (sol.ok) {
                    std::vector<cv::Point3f> c3{{0.0F, 0.0F, 0.0F}};
                    std::vector<cv::Point2f> c2;
                    cv::projectPoints(c3, sol.rvec, sol.tvec, K_, D_, c2);
                    if (!c2.empty()) {
                        cu = c2[0].x;
                        cv_px = c2[0].y;
                    }
                    dist = cv::norm(sol.tvec);
                }
                std::fprintf(stderr, "[marker] 检到 %zu 个 Tag，但板心/PnP 未通过: pnp_ok=%d rms=%.2fpx r=%.2fm center=(%.0f,%.0f)\n",
                             unique_idx.size(), sol.ok ? 1 : 0, sol.rms_px, dist, cu, cv_px);
            }
            return;
        }

        // 无内参标定（例如离线 --image）：退回所有检出 Tag 的 2D 联合外接框。
        float min_x = static_cast<float>(img_w);
        float min_y = static_cast<float>(img_h);
        float max_x = 0.0F;
        float max_y = 0.0F;
        for (const auto& kv : unique_idx) {
            for (const auto& pt : raw_corners[kv.second]) {
                min_x = std::min(min_x, pt.x);
                min_y = std::min(min_y, pt.y);
                max_x = std::max(max_x, pt.x);
                max_y = std::max(max_y, pt.y);
            }
        }
        const double u_c = 0.5 * (static_cast<double>(min_x) + max_x);
        const double v_c = 0.5 * (static_cast<double>(min_y) + max_y);
        const double half_u = 0.5 * (static_cast<double>(max_x) - min_x);
        const double half_v = 0.5 * (static_cast<double>(max_y) - min_y);
        emitCenteredBox(u_c, v_c, half_u, half_v, img_w, img_h, out_class_, out_conf_, result);
    }

    void inferAruco(const std::vector<int>& raw_ids, const std::vector<std::vector<cv::Point2f>>& raw_corners, int img_w, int img_h, bool use_pnp, FrameResult& result) const {
        int best_idx = -1;
        double best_area = 0.0;
        for (size_t i = 0; i < raw_ids.size(); ++i) {
            if (options_.aruco_id >= 0 && raw_ids[i] != options_.aruco_id) {
                continue;
            }
            const double area = quadArea(raw_corners[i]);
            if (area > best_area) {
                best_area = area;
                best_idx = static_cast<int>(i);
            }
        }
        if (best_idx < 0) {
            return;
        }
        const auto& q = raw_corners[static_cast<size_t>(best_idx)];
        if (use_pnp) {
            const float half = static_cast<float>(0.5 * options_.aruco_size_m);
            const std::vector<cv::Point3f> obj_pts{
                {-half, -half, 0.0F},
                {half, -half, 0.0F},
                {half, half, 0.0F},
                {-half, half, 0.0F},
            };
            const PoseSolution sol = solvePlanarPose(obj_pts, q, K_, D_, true);
            if (sol.ok) {
                std::vector<cv::Point3f> center3d{{0.0F, 0.0F, 0.0F}};
                std::vector<cv::Point2f> center2d;
                cv::projectPoints(center3d, sol.rvec, sol.tvec, K_, D_, center2d);
                const double range_m = cv::norm(sol.tvec);
                const double box_w_m = options_.virtual_box_width_m > 0.0 ? options_.virtual_box_width_m : options_.aruco_size_m;
                const double half_u = 0.5 * options_.camera.fx * box_w_m / range_m;
                const double half_v = 0.5 * options_.camera.fy * box_w_m / range_m;
                if (!center2d.empty() && emitCenteredBox(center2d[0].x, center2d[0].y, half_u, half_v, img_w, img_h, out_class_, out_conf_, result)) {
                    result.has_range = true;
                    result.range_m = range_m;
                    return;
                }
            }
        }
        float min_x = q[0].x, max_x = q[0].x, min_y = q[0].y, max_y = q[0].y;
        for (const auto& pt : q) {
            min_x = std::min(min_x, pt.x);
            max_x = std::max(max_x, pt.x);
            min_y = std::min(min_y, pt.y);
            max_y = std::max(max_y, pt.y);
        }
        emitCenteredBox(0.5 * (min_x + max_x), 0.5 * (min_y + max_y), 0.5 * (max_x - min_x), 0.5 * (max_y - min_y), img_w, img_h, out_class_, out_conf_, result);
    }

    MarkerBackendOptions options_;
    RuntimeConfig config_{};
    int out_class_ = 1;
    float out_conf_ = 0.99F;
    cv::Ptr<cv::aruco::Dictionary> dict_;
    cv::Ptr<cv::aruco::DetectorParameters> params_;
    cv::Mat K_;
    cv::Mat D_;
    mutable std::chrono::steady_clock::time_point last_diag_log_{};
};

#endif  // PURE_DETECTION_HAS_ARUCO

}  // namespace

bool markerBackendAvailable() noexcept {
    return PURE_DETECTION_HAS_ARUCO != 0;
}

bool parseAprilGridSpec(const std::string& spec, MarkerBackendOptions& options, std::string& error) {
    const auto parts = splitComma(spec);
    if (parts.size() != 4U && parts.size() != 5U) {
        error = "invalid --aprilgrid-spec (expected COLS,ROWS,TAG_M,SPACING_M[,START_ID], e.g. 6,6,0.088,0.0264,0)";
        return false;
    }
    int cols = 0, rows = 0, start_id = 0;
    double tag_m = 0.0, spacing_m = 0.0;
    if (!parseInt(parts[0], cols) || !parseInt(parts[1], rows) || !parsePositiveDouble(parts[2], tag_m) || !parsePositiveDouble(parts[3], spacing_m) || (parts.size() == 5U && !parseInt(parts[4], start_id))) {
        error = "invalid numeric value in --aprilgrid-spec: " + spec;
        return false;
    }
    if (cols < 1 || cols > 20 || rows < 1 || rows > 20 || tag_m <= 0.005 || tag_m > 1.0 || spacing_m < 0.0 || spacing_m > 1.0 || start_id < 0 || start_id + cols * rows > 587) {
        error = "--aprilgrid-spec out of valid range: " + spec;
        return false;
    }
    options.mode = MarkerMode::kAprilGrid;
    options.grid_cols = cols;
    options.grid_rows = rows;
    options.tag_size_m = tag_m;
    options.tag_spacing_m = spacing_m;
    options.start_id = start_id;
    error.clear();
    return true;
}

std::string describeMarkerBackend(const MarkerBackendOptions& options) {
    char buf[256];
    if (options.mode == MarkerMode::kAprilGrid) {
        std::snprintf(buf, sizeof(buf), "aprilgrid %dx%d tag=%.4fm spacing=%.4fm ids=%d..%d dec=%.1f box_w=%.3fm pnp=%s",
                      options.grid_cols, options.grid_rows, options.tag_size_m, options.tag_spacing_m,
                      options.start_id, options.start_id + options.grid_cols * options.grid_rows - 1,
                      static_cast<double>(options.aprilgrid_decimate), options.virtual_box_width_m,
                      options.camera.valid() ? "on" : "off");
    } else {
        std::snprintf(buf, sizeof(buf), "aruco DICT_4X4_50 id=%s size=%.3fm box_w=%.3fm pnp=%s",
                      options.aruco_id >= 0 ? std::to_string(options.aruco_id).c_str() : "any",
                      options.aruco_size_m, options.virtual_box_width_m, options.camera.valid() ? "on" : "off");
    }
    return buf;
}

std::unique_ptr<InferenceBackend> makeMarkerBackend(const MarkerBackendOptions& options) {
#if PURE_DETECTION_HAS_ARUCO
    return std::make_unique<MarkerBackend>(options);
#else
    (void)options;
    return {};
#endif
}

}  // namespace pure_uav::detection
