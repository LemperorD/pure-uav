#include <cstdio>
#include <memory>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include <Eigen/Eigen>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "cam/CamRadtan.h"
#include "feat/FeatureDatabase.h"
#include "track/TrackKLT.h"

namespace {

void check(bool condition, const char* why) {
    if (!condition) {
        throw std::runtime_error(why);
    }
}

cv::Mat makeDotGridImage(int width, int height, uint8_t bg_val, int contrast_step) {
    cv::Mat img(height, width, CV_8UC1, cv::Scalar(bg_val));
    const uint8_t peak_val = static_cast<uint8_t>(bg_val + contrast_step);
    const uint8_t mid_val = static_cast<uint8_t>(bg_val + (contrast_step / 2));
    // 每个点用 3x3 单峰（中心 peak，四邻域 mid），保证非极大值抑制后每个点只产生 1 个 FAST 角点且间距 >= 20px >= min_px_dist
    for (int y = 20; y < height - 20; y += 20) {
        for (int x = 20; x < width - 20; x += 20) {
            img.at<uint8_t>(y, x) = peak_val;
            img.at<uint8_t>(y - 1, x) = mid_val;
            img.at<uint8_t>(y + 1, x) = mid_val;
            img.at<uint8_t>(y, x - 1) = mid_val;
            img.at<uint8_t>(y, x + 1) = mid_val;
        }
    }
    return img;
}

ov_core::CameraData makeFrame(double timestamp, const cv::Mat& img) {
    ov_core::CameraData msg;
    msg.timestamp = timestamp;
    msg.sensor_ids.push_back(0);
    msg.images.push_back(img);
    msg.masks.push_back(cv::Mat::zeros(img.rows, img.cols, CV_8UC1));
    return msg;
}

std::unique_ptr<ov_core::TrackKLT> makeTracker() {
    auto cam = std::make_shared<ov_core::CamRadtan>(640, 480);
    Eigen::VectorXd calib(8);
    calib << 455.0, 455.0, 320.0, 240.0, 0.0, 0.0, 0.0, 0.0;
    cam->set_value(calib);
    std::unordered_map<size_t, std::shared_ptr<ov_core::CamBase>> cams;
    cams[0] = cam;
    return std::make_unique<ov_core::TrackKLT>(cams, 200, 0, false, ov_core::TrackBase::HistogramMethod::NONE, 20, 6, 5, 10);
}

void checkLowContrastFallbackExtractsAndTracks() {
    auto tracker = makeTracker();
    // 对比度差值 14 < fast_threshold(20)，但 > fallback_threshold(10)
    const cv::Mat dark_grid = makeDotGridImage(640, 480, 12, 14);
    tracker->feed_new_camera(makeFrame(1.00, dark_grid));
    tracker->feed_new_camera(makeFrame(1.03, dark_grid));

    const auto obs = tracker->get_last_obs();
    check(obs.find(0) != obs.end(), "missing cam0 active observations");
    const size_t n_obs = obs.at(0).size();
    const size_t n_db = tracker->get_feature_database()->features_containing(1.03).size();
    check(n_obs >= 80, "low-contrast fallback extracted fewer than 80 features");
    check(n_db >= 80, "low-contrast fallback tracked fewer than 80 features into database");
}

void checkHighContrastExtractsNormally() {
    auto tracker = makeTracker();
    const cv::Mat bright_grid = makeDotGridImage(640, 480, 40, 80);
    tracker->feed_new_camera(makeFrame(2.00, bright_grid));
    tracker->feed_new_camera(makeFrame(2.03, bright_grid));

    const auto obs = tracker->get_last_obs();
    check(obs.find(0) != obs.end(), "missing cam0 active observations on bright frame");
    const size_t n_db = tracker->get_feature_database()->features_containing(2.03).size();
    check(n_db >= 140, "high-contrast tracking extracted/tracked fewer than 140 features");
}

}  // namespace

int main() {
    try {
        checkLowContrastFallbackExtractsAndTracks();
        checkHighContrastExtractsNormally();
        std::puts("PASS: KLT two-pass FAST fallback rescues low-contrast dark frames without hurting bright frames");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
