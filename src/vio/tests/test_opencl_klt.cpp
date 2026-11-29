#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <opencv2/core/ocl.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "cam/CamRadtan.h"
#include "feat/FeatureDatabase.h"
#include "track/OpenClKlt.h"
#include "track/OpenClKltKernel.h"
#include "track/TrackKLT.h"

namespace {
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
cv::Mat texture() {
    cv::Mat image(479, 641, CV_8UC1);
    cv::RNG rng(713);
    rng.fill(image, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(image, image, cv::Size(5, 5), 1.0);
    return image;
}
void checkPyramidAndGradient(const cv::Mat& image) {
    using Arg = cv::ocl::KernelArg;
    const cv::ocl::ProgramSource program("pure_vio", "sparse_klt", ov_core::opencl_klt_source, "");
    cv::ocl::Kernel down("pyramid_down", program), gradient("scharr", program);
    check(!down.empty() && !gradient.empty(), "GPU kernels did not compile");
    cv::UMat source;
    image.copyTo(source);
    // Exercise offsets and pitches rather than testing only contiguous buffers.
    cv::UMat storage((image.rows + 1) / 2 + 6, (image.cols + 1) / 2 + 8, CV_8UC1);
    cv::UMat output(storage, cv::Rect(3, 2, (image.cols + 1) / 2, (image.rows + 1) / 2));
    down.args(Arg::ReadOnly(source), Arg::WriteOnly(output));
    size_t global[] = {static_cast<size_t>(output.cols), static_cast<size_t>(output.rows)};
    check(down.run(2, global, nullptr, true), "GPU pyramid kernel failed");
    cv::Mat expected, actual;
    cv::pyrDown(image, expected);
    output.copyTo(actual);
    check(cv::norm(expected, actual, cv::NORM_INF) <= 1.0, "GPU pyramid differs from CPU Gaussian pyramid");
    cv::UMat gradient_storage(image.rows + 4, image.cols + 6, CV_32FC2);
    cv::UMat derivatives(gradient_storage, cv::Rect(2, 1, image.cols, image.rows));
    gradient.args(Arg::ReadOnly(source), Arg::WriteOnlyNoSize(derivatives));
    global[0] = image.cols;
    global[1] = image.rows;
    check(gradient.run(2, global, nullptr, true), "GPU gradient kernel failed");
    cv::Mat dx, dy, expected_gradient;
    cv::Scharr(image, dx, CV_32F, 1, 0, 1.0 / 32.0);
    cv::Scharr(image, dy, CV_32F, 0, 1, 1.0 / 32.0);
    cv::merge(std::vector<cv::Mat>{dx, dy}, expected_gradient);
    derivatives.copyTo(actual);
    check(cv::norm(expected_gradient, actual, cv::NORM_INF) < 1e-5, "GPU Scharr differs from CPU derivative");
}
void checkTranslation(const cv::Mat& image, int levels, cv::Point2f displacement, bool exact_seed) {
    ov_core::OpenClKlt tracker;
    cv::Mat shifted;
    cv::Mat transform = (cv::Mat_<double>(2, 3) << 1, 0, displacement.x, 0, 1, displacement.y);
    cv::warpAffine(image, shifted, transform, image.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT_101);
    check(tracker.prepare(0, image, levels, cv::Size(15, 15)), "first GPU frame failed");
    check(tracker.prepare(0, shifted, levels, cv::Size(15, 15)), "second GPU frame failed");
    std::vector<cv::Point2f> points, result;
    for (int y = 64; y < image.rows - 64; y += 32)
        for (int x = 64; x < image.cols - 96; x += 32) points.emplace_back(x, y);
    result = points;
    if (exact_seed)
        for (auto& point : result) point += displacement;
    std::vector<uchar> valid;
    check(tracker.track(0, image, shifted, points, result, valid, cv::Size(15, 15), 1.2, 0.15), "GPU tracking fell back");
    auto cpu_result = points;
    if (exact_seed)
        for (auto& point : cpu_result) point += displacement;
    std::vector<uchar> cpu_valid;
    std::vector<float> errors;
    cv::calcOpticalFlowPyrLK(image, shifted, points, cpu_result, cpu_valid, errors, cv::Size(15, 15), levels, cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 15, 0.01), cv::OPTFLOW_USE_INITIAL_FLOW);
    size_t good = 0;
    double error = 0.0, difference = 0.0;
    for (size_t i = 0; i < points.size(); ++i) {
        if (valid[i] && cpu_valid[i]) {
            ++good;
            error += cv::norm(result[i] - points[i] - displacement);
            difference += cv::norm(result[i] - cpu_result[i]);
        }
    }
    check(good >= points.size() * 0.9, "too many translated features rejected");
    check(error / good < 0.20, "GPU translation endpoint error too large");
    check(difference / good < 0.20, "GPU LK differs excessively from CPU LK");
    // A third frame verifies cache rotation/reuse and nonzero predicted motion.
    cv::Mat third;
    transform.at<double>(0, 2) *= 2;
    transform.at<double>(1, 2) *= 2;
    cv::warpAffine(image, third, transform, image.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT_101);
    check(tracker.prepare(0, third, levels, cv::Size(15, 15)), "third GPU frame failed");
    auto next = result;
    for (auto& point : next) point += displacement;
    check(tracker.track(0, shifted, third, result, next, valid, cv::Size(15, 15), 1.2, 0.15), "GPU cached pyramid reuse failed");
    check(std::count(valid.begin(), valid.end(), uchar(1)) >= static_cast<int>(points.size() * 0.85), "cached tracking rejected too many points");
}
void checkTrackerAndMidrunFallback(const cv::Mat& image) {
    auto camera = std::make_shared<ov_core::CamRadtan>(image.cols, image.rows);
    Eigen::VectorXd calibration(8);
    calibration << 455.0, 455.0, 320.0, 240.0, 0.0, 0.0, 0.0, 0.0;
    camera->set_value(calibration);
    std::unordered_map<size_t, std::shared_ptr<ov_core::CamBase>> cameras{{0, camera}};
    ov_core::TrackKLT tracker(cameras, 200, 0, false, ov_core::TrackBase::HistogramMethod::NONE, 10, 6, 5, 10);
    auto feed = [&](double time) {
        ov_core::CameraData frame;
        frame.timestamp = time;
        frame.sensor_ids = {0};
        frame.images = {image.clone()};
        frame.masks = {cv::Mat::zeros(image.size(), CV_8UC1)};
        tracker.feed_new_camera(frame);
        return tracker.get_feature_database()->features_containing(time).size();
    };
    feed(1.0);
    check(feed(1.03) >= 80, "TrackKLT GPU integration lost static features");
    // The previous frame now has only a host level-zero image. Losing OpenCL
    // must lazily rebuild that CPU pyramid and continue tracking the next frame.
    cv::ocl::setUseOpenCL(false);
    const auto surviving = feed(1.06);
    cv::ocl::setUseOpenCL(true);
    check(surviving >= 80, "mid-run GPU fallback failed to reconstruct the CPU pyramid");
}
void checkRejections() {
    ov_core::OpenClKlt tracker;
    cv::Mat first(120, 160, CV_8UC1, cv::Scalar(0)), second = first.clone();
    check(tracker.prepare(0, first, 2, cv::Size(15, 15)), "flat frame preparation failed");
    check(tracker.prepare(0, second, 2, cv::Size(15, 15)), "flat frame preparation failed");
    std::vector<cv::Point2f> points{{40, 40}, {80, 60}}, result = points;
    std::vector<uchar> valid;
    check(tracker.track(0, first, second, points, result, valid, cv::Size(15, 15), 1.2, 0.15), "flat frame fallback");
    check(std::count(valid.begin(), valid.end(), uchar(1)) == 0, "flat windows must be rejected");

    first = texture();
    second = first.clone();
    second(cv::Rect(150, 100, 300, 250)).setTo(0);
    ov_core::OpenClKlt occluded;
    check(occluded.prepare(0, first, 0, cv::Size(15, 15)), "occlusion preparation failed");
    check(occluded.prepare(0, second, 0, cv::Size(15, 15)), "occlusion preparation failed");
    points = {{220, 180}, {300, 240}, {370, 280}};
    result = points;
    check(occluded.track(0, first, second, points, result, valid, cv::Size(15, 15), 1.2, 0.15), "occlusion tracking failed");
    check(std::count(valid.begin(), valid.end(), uchar(1)) == 0, "reverse LK must reject occluded points");
    result = {{-1000, -1000}, {10000, 10000}, {-1000, 10000}};
    check(occluded.track(0, first, second, points, result, valid, cv::Size(15, 15), 1.2, 0.15), "out-of-bounds tracking failed");
    check(std::count(valid.begin(), valid.end(), uchar(1)) == 0, "out-of-bounds guesses must be rejected");
}
}  // namespace
int main() {
    try {
        if (!cv::ocl::useOpenCL() || !(cv::ocl::Device::getDefault().type() & cv::ocl::Device::TYPE_GPU)) {
            std::puts("SKIP: no OpenCL GPU; run this test on the Orange Pi with its PowerVR runtime");
            return 77;
        }
        setenv("PURE_VIO_OPENCL_KLT", "1", 1);
        const cv::Mat image = texture();
        checkPyramidAndGradient(image);
        checkTranslation(image, 4, cv::Point2f(1.75f, -2.25f), false);
        // At level zero a 42px translation needs the supplied gyro-style seed.
        checkTranslation(image, 0, cv::Point2f(41.75f, 1.25f), true);
        checkRejections();
        checkTrackerAndMidrunFallback(image);
        std::puts("PASS: GPU pyramid, Scharr, bidirectional LK, initial guesses, cache reuse and rejection checks");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "FAIL: %s\n", error.what());
        return 1;
    }
}
