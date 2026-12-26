#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>

#define REQUIRE(cond)                                                                           \
    do {                                                                                        \
        if (!(cond)) {                                                                          \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond);              \
            std::exit(1);                                                                       \
        }                                                                                       \
    } while (0)

#include <opencv2/imgproc.hpp>

#if defined(__has_include)
#if __has_include(<opencv2/aruco.hpp>)
#define TEST_HAS_ARUCO 1
#include <opencv2/aruco.hpp>
#endif
#endif

#ifndef TEST_HAS_ARUCO
#define TEST_HAS_ARUCO 0
#endif

#include "detection_runtime.hpp"
#include "marker_backend.hpp"

namespace {

using namespace pure_uav;
using namespace pure_uav::detection;

RangeCameraModel ar0234Model() {
    RangeCameraModel cam;
    cam.width = 960;
    cam.height = 600;
    cam.fx = 297.6;
    cam.fy = 297.6;
    cam.cx = 475.63;
    cam.cy = 300.0;
    return cam;
}

RuntimeConfig defaultRuntimeConfig() {
    RuntimeConfig cfg;
    cfg.model_path = "unused";
    cfg.imgsz = 640;
    cfg.num_classes = 2;
    cfg.conf_thr = 0.25;
    cfg.iou_thr = 0.45;
    cfg.max_det = 100;
    cfg.target_class = 1;
    cfg.max_hz = 30;
    cfg.max_age_ms = 500;
    return cfg;
}

#if TEST_HAS_ARUCO

cv::Mat renderKalibrAprilGridFrame(double dist_m, int center_u, int center_v, bool occlude_left_half) {
    auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
    const int cols = 6, rows = 6;
    // 2000 px/m => tag=8.8cm -> 176 px (Kalibr tag36h11 是 10x10 格、2 格黑边), gap=2.64cm -> 53 px
    const int tag_px = 180, gap_px = 54, pitch_px = tag_px + gap_px, margin = 120;
    const int bw = cols * tag_px + (cols - 1) * gap_px + 2 * margin;
    cv::Mat hi(bw, bw, CV_8UC1, cv::Scalar(235));
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            cv::Mat m, m180;
            cv::aruco::drawMarker(dict, r * cols + c, tag_px, m, 2);
            cv::rotate(m, m180, cv::ROTATE_180);
            m180.copyTo(hi(cv::Rect(margin + c * pitch_px, margin + (rows - 1 - r) * pitch_px, tag_px, tag_px)));
        }
    }
    for (int r = 0; r <= rows; ++r) {
        for (int c = 0; c <= cols; ++c) {
            cv::rectangle(hi, cv::Rect(margin + c * pitch_px - gap_px, margin + r * pitch_px - gap_px, gap_px, gap_px), cv::Scalar(0), cv::FILLED);
        }
    }

    const RangeCameraModel cam = ar0234Model();
    const double board_render_m = static_cast<double>(bw) * (0.088 / static_cast<double>(tag_px));
    const int proj_w = static_cast<int>(std::round(cam.fx * board_render_m / dist_m));
    cv::Mat gray(cam.height, cam.width, CV_8UC1, cv::Scalar(160));
    cv::Mat scaled;
    cv::resize(hi, scaled, cv::Size(proj_w, proj_w), 0, 0, cv::INTER_AREA);
    scaled.copyTo(gray(cv::Rect(center_u - proj_w / 2, center_v - proj_w / 2, proj_w, proj_w)));

    if (occlude_left_half) {
        cv::rectangle(gray, cv::Rect(0, 0, center_u, cam.height), cv::Scalar(160), cv::FILLED);
    }

    cv::Mat bgr;
    cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
    return bgr;
}

cv::Mat renderArucoFrame(int marker_id, double size_m, double dist_m, int center_u, int center_v) {
    auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    const int marker_px = 360;
    const int margin = 90;
    cv::Mat m;
    cv::aruco::drawMarker(dict, marker_id, marker_px, m, 1);
    cv::Mat hi(marker_px + 2 * margin, marker_px + 2 * margin, CV_8UC1, cv::Scalar(240));
    m.copyTo(hi(cv::Rect(margin, margin, marker_px, marker_px)));

    const RangeCameraModel cam = ar0234Model();
    const double total_m = size_m * static_cast<double>(hi.cols) / static_cast<double>(marker_px);
    const int proj_w = static_cast<int>(std::round(cam.fx * total_m / dist_m));
    cv::Mat gray(cam.height, cam.width, CV_8UC1, cv::Scalar(160));
    cv::Mat scaled;
    cv::resize(hi, scaled, cv::Size(proj_w, proj_w), 0, 0, cv::INTER_AREA);
    scaled.copyTo(gray(cv::Rect(center_u - proj_w / 2, center_v - proj_w / 2, proj_w, proj_w)));

    cv::Mat bgr;
    cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
    return bgr;
}

#endif

void testSpecParser() {
    MarkerBackendOptions opts;
    std::string err;
    REQUIRE(parseAprilGridSpec("6,6,0.088,0.0264,0", opts, err));
    REQUIRE(opts.mode == MarkerMode::kAprilGrid);
    REQUIRE(opts.grid_cols == 6 && opts.grid_rows == 6);
    REQUIRE(std::abs(opts.tag_size_m - 0.088) < 1e-9);
    REQUIRE(std::abs(opts.tag_spacing_m - 0.0264) < 1e-9);
    REQUIRE(opts.start_id == 0);

    REQUIRE(parseAprilGridSpec("4,5,0.05,0.015", opts, err));
    REQUIRE(opts.grid_cols == 4 && opts.grid_rows == 5 && opts.start_id == 0);

    REQUIRE(!parseAprilGridSpec("6,6,0.088", opts, err));
    REQUIRE(!parseAprilGridSpec("0,6,0.088,0.0264", opts, err));
    REQUIRE(!parseAprilGridSpec("6,6,-0.088,0.0264", opts, err));
    std::printf("[PASS] parseAprilGridSpec\n");
}

#if TEST_HAS_ARUCO

void testKalibrAprilGrid() {
    const RangeCameraModel cam = ar0234Model();
    MarkerBackendOptions opts;
    opts.mode = MarkerMode::kAprilGrid;
    opts.camera = cam;
    auto backend = makeMarkerBackend(opts);
    REQUIRE(backend != nullptr);
    std::string err;
    REQUIRE(backend->load(defaultRuntimeConfig(), err));

    // 1.2 m 处偏移中心 (520, 280)，全板可见
    {
        const double z_true = 1.20;
        const int cu = 520, cv_px = 280;
        const double x_true = (cu - cam.cx) * z_true / cam.fx;
        const double y_true = (cv_px - cam.cy) * z_true / cam.fy;
        const double r_true = std::sqrt(x_true * x_true + y_true * y_true + z_true * z_true);

        cv::Mat bgr = renderKalibrAprilGridFrame(z_true, cu, cv_px, false);
        FrameResult r{};
        REQUIRE(backend->infer(bgr, r, err));
        REQUIRE(r.present && r.count == 1 && r.has_range);
        REQUIRE(std::abs(r.u_px - cu) < 2.0);
        REQUIRE(std::abs(r.v_px - cv_px) < 2.0);
        REQUIRE(std::abs(r.range_m - r_true) < 0.03);
        const double r_bbox = cam.fx * 0.135 / r.w_px;
        REQUIRE(std::abs(r_bbox - r.range_m) / r.range_m < 0.05);
        std::printf("[PASS] AprilGrid 1.2m full: uv=(%.1f,%.1f) r_pnp=%.3fm (true=%.3fm) r_bbox=%.3fm infer=%.1fms\n",
                    r.u_px, r.v_px, r.range_m, r_true, r_bbox, r.infer_ms);
    }

    // 1.2 m 处遮挡左半块板子：仍应投射出真实整板中心 (520, 280)，不漂移！
    {
        const double z_true = 1.20;
        const int cu = 520, cv_px = 280;
        const double x_true = (cu - cam.cx) * z_true / cam.fx;
        const double y_true = (cv_px - cam.cy) * z_true / cam.fy;
        const double r_true = std::sqrt(x_true * x_true + y_true * y_true + z_true * z_true);

        cv::Mat bgr = renderKalibrAprilGridFrame(z_true, cu, cv_px, true);
        FrameResult r{};
        REQUIRE(backend->infer(bgr, r, err));
        REQUIRE(r.present && r.count == 1 && r.has_range);
        REQUIRE(std::abs(r.u_px - cu) < 3.0);
        REQUIRE(std::abs(r.v_px - cv_px) < 3.0);
        REQUIRE(std::abs(r.range_m - r_true) < 0.04);
        std::printf("[PASS] AprilGrid 1.2m half-occluded: uv=(%.1f,%.1f) r_pnp=%.3fm (true=%.3fm)\n",
                    r.u_px, r.v_px, r.range_m, r_true);
    }

    // 1.5 m 处居中
    {
        cv::Mat bgr = renderKalibrAprilGridFrame(1.50, 476, 300, false);
        FrameResult r{};
        REQUIRE(backend->infer(bgr, r, err));
        REQUIRE(r.present && r.has_range);
        REQUIRE(std::abs(r.range_m - 1.50) < 0.05);
        std::printf("[PASS] AprilGrid 1.5m: uv=(%.1f,%.1f) r_pnp=%.3fm\n", r.u_px, r.v_px, r.range_m);
    }
}

void testSingleAruco() {
    const RangeCameraModel cam = ar0234Model();
    MarkerBackendOptions opts;
    opts.mode = MarkerMode::kAruco;
    opts.aruco_id = 0;
    opts.aruco_size_m = 0.18;
    opts.camera = cam;
    auto backend = makeMarkerBackend(opts);
    REQUIRE(backend != nullptr);
    std::string err;
    REQUIRE(backend->load(defaultRuntimeConfig(), err));

    for (double dist : {1.2, 2.0, 3.0}) {
        cv::Mat bgr = renderArucoFrame(0, 0.18, dist, 476, 300);
        FrameResult r{};
        REQUIRE(backend->infer(bgr, r, err));
        REQUIRE(r.present && r.count == 1 && r.has_range);
        REQUIRE(std::abs(r.u_px - 476.0) < 3.0);
        REQUIRE(std::abs(r.v_px - 300.0) < 3.0);
        REQUIRE(std::abs(r.range_m - dist) / dist < 0.06);
        std::printf("[PASS] ArUco 4x4 18cm @ %.1fm: uv=(%.1f,%.1f) r_pnp=%.3fm infer=%.1fms\n",
                    dist, r.u_px, r.v_px, r.range_m, r.infer_ms);
    }
}

void testRuntimeIntegration() {
    const RangeCameraModel cam = ar0234Model();
    MarkerBackendOptions opts;
    opts.mode = MarkerMode::kAprilGrid;
    opts.camera = cam;
    auto backend = makeMarkerBackend(opts);
    DetectionRuntime runtime(defaultRuntimeConfig(), std::move(backend));
    std::string err;
    REQUIRE(runtime.start(&err));

    cv::Mat bgr = renderKalibrAprilGridFrame(1.20, 476, 300, false);
    EncodedColorFrame frame;
    frame.seq = 1;
    frame.host_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    frame.width = bgr.cols;
    frame.height = bgr.rows;
    frame.encoding = ColorEncoding::bgr;
    frame.bytes = cv::Mat(1, static_cast<int>(bgr.total() * bgr.elemSize()), CV_8UC1);
    std::memcpy(frame.bytes.data, bgr.data, bgr.total() * bgr.elemSize());
    runtime.submit(frame);

    TargetSnapshot snap;
    bool got = false;
    for (int i = 0; i < 100; ++i) {
        const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (runtime.latest(snap, now_ns) && snap.result.seq == 1) {
            got = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    runtime.stop();
    REQUIRE(got);
    REQUIRE(snap.result.present && snap.result.has_range);
    REQUIRE(std::abs(snap.result.range_m - 1.20) < 0.05);
    REQUIRE(snap.result.class_id == 1);
    std::printf("[PASS] DetectionRuntime + AprilGrid integration: r=%.3fm class=%d\n", snap.result.range_m, snap.result.class_id);
}

#endif

}  // namespace

int main() {
    testSpecParser();
#if TEST_HAS_ARUCO
    REQUIRE(markerBackendAvailable());
    testKalibrAprilGrid();
    testSingleAruco();
    testRuntimeIntegration();
#else
    REQUIRE(!markerBackendAvailable());
    std::printf("[SKIP] opencv2/aruco.hpp not available\n");
#endif
    return 0;
}
