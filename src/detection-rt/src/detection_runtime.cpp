#include "detection_runtime.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <limits>
#include <mutex>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

#include "pure_uav/stereo_roi_range.hpp"
#include "pure_uav/target_depth_range.hpp"

namespace pure_uav::detection {
namespace {
int64_t steadyNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
bool fresh(int64_t stamp, int64_t now, int max_age_ms) {
    return stamp > 0 && now >= stamp && now - stamp <= static_cast<int64_t>(max_age_ms) * 1000000;
}
bool validResult(const FrameResult& result, const RuntimeConfig& config, int width, int height) {
    if (result.count < 0 || result.count > config.max_det || result.present != (result.count > 0)) {
        return false;
    }
    for (int index = 0; index < result.count; ++index) {
        const auto& box = result.boxes[index];
        if (!std::isfinite(box.x1) || !std::isfinite(box.y1) || !std::isfinite(box.x2) || !std::isfinite(box.y2) || !std::isfinite(box.conf) || box.x1 < 0 || box.y1 < 0 || box.x2 >= width || box.y2 >= height || box.x2 <= box.x1 || box.y2 <= box.y1 || box.conf < config.conf_thr || box.conf > 1 ||
            box.class_id < 0 || box.class_id >= config.num_classes || (config.target_class >= 0 && box.class_id != config.target_class)) {
            return false;
        }
    }
    return std::isfinite(result.infer_ms) && result.infer_ms >= 0;
}
struct PrimaryTrack {
    bool valid = false;
    double u = 0.0;
    double v = 0.0;
    double w = 0.0;
    double h = 0.0;
    int64_t last_ns = 0;
};

// 按上一帧目标中心做时序跟踪，避免多个红色框之间按置信度乱跳。
// 置信度只在“没有可延续目标”时使用；跳变过大时允许重置。
void selectPrimary(FrameResult& result, PrimaryTrack& track) {
    result.u_px = result.v_px = result.w_px = result.h_px = result.conf = 0;
    result.class_id = -1;
    if (!result.present) {
        if (track.valid && steadyNs() - track.last_ns > 300000000LL) {
            track.valid = false;
        }
        return;
    }
    const int64_t now_ns = steadyNs();
    const double image_area = static_cast<double>(result.width) * static_cast<double>(result.height);
    auto plausible = [&](const DetectionBox& box) {
        const double w = box.x2 - box.x1;
        const double h = box.y2 - box.y1;
        if (w < 5.0 || h < 5.0 || image_area <= 0.0) {
            return false;
        }
        const double ratio = w / h;
        // 装甲板接近方形；排除横贯画面的灯条/大块红色误检。
        if (ratio < 0.35 || ratio > 3.0 || w * h > image_area * 0.25) {
            return false;
        }
        // 首次捕获时装甲板在 2~3 m 处通常只有几十像素；近处整块底座/灯带
        // 会达到 150~300 px，不能让它成为视觉制导目标。已锁定后允许框随距离变大。
        // 按图像高度等比缩放（360p 保持 140 px，AR0234 600p 为 233 px）。
        const double max_init_box = std::max(140.0, static_cast<double>(result.height) * (140.0 / 360.0));
        if (!track.valid && (w > max_init_box || h > max_init_box)) {
            return false;
        }
        // 低空正对装甲时，装甲板中心应在画面中部；贴地的底座/地面红块会落到
        // 画面下缘，首次捕获时排除。
        // 按图像高度 94.4%（340/360）等比缩放：360p 为 340 px，AR0234 600p 为 566.7 px。
        const double center_v = (static_cast<double>(box.y1) + box.y2) * 0.5;
        const double max_init_v = static_cast<double>(result.height) * (340.0 / 360.0);
        if (!track.valid && center_v > max_init_v) {
            return false;
        }
        return true;
    };
    int best_index = -1;
    double best_score = std::numeric_limits<double>::infinity();
    const bool have_previous = track.valid && now_ns - track.last_ns <= 300000000LL;
    if (have_previous) {
        for (int index = 0; index < result.count; ++index) {
            const auto& box = result.boxes[index];
            if (!plausible(box)) {
                continue;
            }
            const double u = (static_cast<double>(box.x1) + box.x2) * 0.5;
            const double v = (static_cast<double>(box.y1) + box.y2) * 0.5;
            const double w = box.x2 - box.x1;
            const double h = box.y2 - box.y1;
            const double du = std::abs(u - track.u);
            const double dv = std::abs(v - track.v);
            const double max_du = std::max(70.0, track.w * 1.5);
            const double max_dv = std::max(70.0, track.h * 1.5);
            if (du > max_du || dv > max_dv) {
                continue;
            }
            const double size_penalty = 20.0 * (std::abs(w - track.w) / std::max(track.w, 1.0) + std::abs(h - track.h) / std::max(track.h, 1.0));
            const double score = std::hypot(du, dv) + size_penalty + (1.0 - box.conf) * 10.0;
            if (score < best_score) {
                best_score = score;
                best_index = index;
            }
        }
    }
    if (best_index < 0) {
        // 没有历史目标，或目标被遮挡/跳变：取置信度最高的合理框。
        for (int index = 0; index < result.count; ++index) {
            const auto& box = result.boxes[index];
            if (plausible(box) && (best_index < 0 || box.conf > result.boxes[best_index].conf)) {
                best_index = index;
            }
        }
    }
    if (best_index < 0) {
        // 所有框都不满足装甲板的几何门限（整块底座/灯带/贴地红块）时，
        // 宁可输出“无目标”，也不要退化成上一个/任意框把制导带向底座。
        track.valid = false;
        result.present = false;
        return;
    }
    const auto& box = result.boxes[best_index];
    result.u_px = (static_cast<double>(box.x1) + box.x2) * 0.5;
    result.v_px = (static_cast<double>(box.y1) + box.y2) * 0.5;
    result.w_px = box.x2 - box.x1;
    result.h_px = box.y2 - box.y1;
    result.conf = box.conf;
    result.class_id = box.class_id;
    track.u = result.u_px;
    track.v = result.v_px;
    track.w = result.w_px;
    track.h = result.h_px;
    track.last_ns = now_ns;
    track.valid = true;
}
}  // namespace

bool validateRuntimeConfig(const RuntimeConfig& config, std::string& error) {
    if (config.imgsz != 640 || config.num_classes < 1 || config.num_classes > 1000 || !std::isfinite(config.conf_thr) || config.conf_thr <= 0 || config.conf_thr > 1 || !std::isfinite(config.iou_thr) || config.iou_thr <= 0 || config.iou_thr > 1 || config.max_det < 1 ||
        config.max_det > kMaxDetections || config.max_hz < 1 || config.max_hz > 60 || config.max_age_ms < 1 || config.max_age_ms > 2000 || config.target_class < -1 || config.target_class >= config.num_classes || config.model_path.empty()) {
        error =
            "Invalid detection config: imgsz=640, classes=1..1000, thresholds=(0,1], "
            "max_det=1..300, max_hz=1..60, max_age_ms=1..2000, target_class=-1 or valid class ID";
        return false;
    }
    error.clear();
    return true;
}

cv::Mat decodeColorFrame(const EncodedColorFrame& frame) {
    if (frame.width < 1 || frame.height < 1 || frame.width > 4096 || frame.height > 2160 || frame.bytes.empty() || frame.bytes.type() != CV_8UC1 || !frame.bytes.isContinuous()) {
        throw std::runtime_error("Invalid encoded color frame");
    }
    cv::Mat bgr;
    if (frame.encoding == ColorEncoding::jpeg) {
        bgr = cv::imdecode(frame.bytes, cv::IMREAD_COLOR);
    } else {
        const int channels = frame.encoding == ColorEncoding::yuyv ? 2 : 3;
        const size_t required = static_cast<size_t>(frame.width) * frame.height * channels;
        if (frame.bytes.total() != required || (frame.encoding == ColorEncoding::yuyv && frame.width % 2 != 0)) {
            throw std::runtime_error("Encoded color buffer size does not match profile");
        }
        cv::Mat pixels(frame.height, frame.width, CV_MAKETYPE(CV_8U, channels), frame.bytes.data);
        if (frame.encoding == ColorEncoding::rgb) {
            cv::cvtColor(pixels, bgr, cv::COLOR_RGB2BGR);
        } else if (frame.encoding == ColorEncoding::yuyv) {
            cv::cvtColor(pixels, bgr, cv::COLOR_YUV2BGR_YUYV);
        } else if (frame.encoding == ColorEncoding::bgr) {
            bgr = pixels.clone();
        } else {
            throw std::runtime_error("Unsupported color encoding");
        }
    }
    if (bgr.type() != CV_8UC3 || bgr.cols != frame.width || bgr.rows != frame.height) {
        throw std::runtime_error("Decoded color frame does not match profile");
    }
    return bgr;
}

struct DetectionRuntime::Impl {
    RuntimeConfig config;
    DepthRangeCalibration range_calibration;
    StereoCalibration stereo_calibration;
    std::unique_ptr<InferenceBackend> backend;
    mutable std::mutex mutex;
    std::condition_variable cv;
    std::thread worker;
    bool stopping = true, ready = false;
    std::atomic<bool> active{false};
    std::optional<EncodedColorFrame> pending;
    RoiRect pending_roi;
    TargetSnapshot snapshot;
    Stats counters;
    uint64_t session = 0, generation = 0, epoch = 0, last_seq = 0;
    int64_t cutoff_ns = 0, last_capture_ns = 0, last_admitted_ns = 0;
    PrimaryTrack primary_track;

    Impl(const RuntimeConfig& settings, std::unique_ptr<InferenceBackend> engine, const DepthRangeCalibration& calibration, const StereoCalibration& stereo)
        : config(settings), range_calibration(calibration), stereo_calibration(stereo), backend(std::move(engine)) {
    }

    void run() noexcept {
        try {
            std::string error;
            if (!backend->load(config, error)) {
                throw std::runtime_error("Detection model load: " + error);
            }
            DepthRangeProjector projector;
            projector.configure(range_calibration);
            StereoRoiRanger stereo_ranger;
            if (!projector.configured() && stereo_calibration.valid()) {
                stereo_ranger.configure(stereo_calibration);
            }
            {
                std::scoped_lock lock(mutex);
                ready = true;
                active.store(true);
            }
            cv.notify_all();
            while (true) {
                EncodedColorFrame frame;
                uint64_t frame_epoch;
                uint64_t frame_session;
                uint64_t frame_generation;
                RoiRect roi;
                {
                    std::unique_lock<std::mutex> lock(mutex);
                    cv.wait(lock, [&] { return stopping || pending.has_value(); });
                    if (stopping) {
                        break;
                    }
                    frame = std::move(*pending);
                    pending.reset();
                    roi = pending_roi;
                    frame_epoch = epoch;
                    frame_session = session;
                    frame_generation = generation;
                }
                if (!fresh(frame.host_ns, steadyNs(), config.max_age_ms)) {
                    std::scoped_lock lock(mutex);
                    ++counters.stale;
                    continue;
                }
                const cv::Mat bgr = decodeColorFrame(frame);
                cv::Mat infer_bgr = bgr;
                int roi_offset_x = 0, roi_offset_y = 0;
                if (roi.valid && roi.x >= 0 && roi.y >= 0 && roi.w >= 32 && roi.h >= 32 && roi.x + roi.w <= bgr.cols && roi.y + roi.h <= bgr.rows) {
                    infer_bgr = bgr(cv::Rect(roi.x, roi.y, roi.w, roi.h));
                    roi_offset_x = roi.x;
                    roi_offset_y = roi.y;
                } else {
                    if (roi.valid) {
                        std::scoped_lock lock(mutex);
                        ++counters.roi_fallback;
                    }
                    roi = RoiRect{};
                }
                FrameResult result{};
                if (!backend->infer(infer_bgr, result, error)) {
                    throw std::runtime_error("Detection inference: " + error);
                }
                for (int index = 0; index < result.count; ++index) {
                    result.boxes[index].x1 += static_cast<float>(roi_offset_x);
                    result.boxes[index].x2 += static_cast<float>(roi_offset_x);
                    result.boxes[index].y1 += static_cast<float>(roi_offset_y);
                    result.boxes[index].y2 += static_cast<float>(roi_offset_y);
                }
                result.width = frame.width;
                result.height = frame.height;
                if (!validResult(result, config, frame.width, frame.height)) {
                    throw std::runtime_error("Detection backend returned invalid boxes or model classes");
                }
                if (roi.valid) {
                    std::scoped_lock lock(mutex);
                    ++counters.roi_frames;
                }
                const bool backend_has_range = result.has_range && std::isfinite(result.range_m) && result.range_m > 0.0;
                const double backend_range_m = backend_has_range ? result.range_m : 0.0;
                // selectPrimary 的“合理框”过滤使用原图尺寸；框已回映射到原图。
                selectPrimary(result, primary_track);
                // 同一任务持有彩色及深度（或同 seq 双目左右目），推理延迟不会换成较新的帧。
                const auto color_us = frame.host_ns > 0 ? static_cast<uint64_t>(frame.host_ns / 1000) : 0;
                if (!result.present) {
                    if (projector.configured()) {
                        projector.clear();
                    }
                    result.has_range = false;
                    result.range_m = 0.0;
                } else if (backend_has_range) {
                    result.has_range = true;
                    result.range_m = backend_range_m;
                    static const bool stereo_debug = std::getenv("PURE_DEPTH_DEBUG") != nullptr;
                    if (stereo_debug && stereo_ranger.configured() && !frame.stereo_left_gray.empty() && !frame.stereo_right_gray.empty()) {
                        const auto sample = stereo_ranger.measure(frame.stereo_left_gray, frame.stereo_right_gray, result.u_px, result.v_px, result.w_px, result.h_px);
                        std::fprintf(stderr, "[stereodbg] seq=%llu pnp=%.3fm st_ok=%d st=%.3fm disp=%.2fpx ncc=%.3f margin=%.3f uv=(%.1f,%.1f)\n",
                                     static_cast<unsigned long long>(frame.seq), backend_range_m, sample.has_range ? 1 : 0, sample.range_m, sample.disparity_px, sample.ncc, sample.peak_margin,
                                     result.u_px, result.v_px);
                    }
                } else if (projector.configured()) {
                    if (frame.width == range_calibration.color.width && frame.height == range_calibration.color.height) {
                        const uint64_t depth_ts = depthTimestampFromColor(color_us, frame.device_us, frame.depth_device_us);
                        const bool updated = projector.update(frame.depth_mm, depth_ts);
                        static const bool depth_debug = std::getenv("PURE_DEPTH_DEBUG") != nullptr;
                        if (depth_debug) {
                            static int debug_count = 0;
                            if (++debug_count % 5 == 1) {
                                std::fprintf(stderr, "[depthdbg] calib=%d configured=%d depth=%dx%d type=%d empty=%d color_us=%llu dev_us=%lld depth_dev_us=%lld ts=%llu updated=%d u=%.1f v=%.1f\n", range_calibration.valid() ? 1 : 0, projector.configured() ? 1 : 0, frame.depth_mm.cols,
                                             frame.depth_mm.rows, frame.depth_mm.type(), frame.depth_mm.empty() ? 1 : 0, static_cast<unsigned long long>(color_us), static_cast<long long>(frame.device_us), static_cast<long long>(frame.depth_device_us), static_cast<unsigned long long>(depth_ts),
                                             updated ? 1 : 0, result.u_px, result.v_px);
                            }
                        }
                    } else {
                        projector.clear();
                    }
                    fillTargetDepthRange(result, projector, color_us);
                } else if (stereo_ranger.configured() && !frame.stereo_left_gray.empty() && !frame.stereo_right_gray.empty()) {
                    const auto sample = stereo_ranger.measure(frame.stereo_left_gray, frame.stereo_right_gray, result.u_px, result.v_px, result.w_px, result.h_px);
                    result.has_range = sample.has_range;
                    result.range_m = sample.has_range ? sample.range_m : 0.0;
                    static const bool stereo_debug = std::getenv("PURE_DEPTH_DEBUG") != nullptr;
                    if (stereo_debug) {
                        std::fprintf(stderr, "[stereodbg] seq=%llu ok=%d r=%.3fm disp=%.2fpx ncc=%.3f margin=%.3f uv=(%.1f,%.1f) wh=(%.1f,%.1f)\n",
                                     static_cast<unsigned long long>(frame.seq), sample.has_range ? 1 : 0, sample.range_m, sample.disparity_px, sample.ncc, sample.peak_margin,
                                     result.u_px, result.v_px, result.w_px, result.h_px);
                    }
                } else {
                    result.has_range = false;
                    result.range_m = 0.0;
                }
                result.host_us = 0;
                result.device_us = frame.device_us > 0 ? static_cast<uint64_t>(frame.device_us) : 0;
                result.seq = frame.seq;
                result.width = frame.width;
                result.height = frame.height;
                const int64_t produced_ns = steadyNs();
                std::scoped_lock lock(mutex);
                if (stopping) {
                    break;
                }
                if (frame_epoch != epoch) {
                    ++counters.invalidated;
                    continue;
                }
                if (!fresh(frame.host_ns, produced_ns, config.max_age_ms)) {
                    ++counters.stale;
                    continue;
                }
                snapshot = {true, result, frame.host_ns, produced_ns, frame_session, frame_generation};
                ++counters.processed;
                if (result.present) {
                    ++counters.detected;
                }
                counters.last_infer_ms = result.infer_ms;
            }
        } catch (const std::exception& error) {
            std::scoped_lock lock(mutex);
            counters.last_error = error.what();
        } catch (...) {
            std::scoped_lock lock(mutex);
            counters.last_error = "Unknown exception in detection worker";
        }
        {
            std::scoped_lock lock(mutex);
            snapshot = {};
            pending.reset();
            pending_roi = {};
            ready = true;
            stopping = true;
            active.store(false);
        }
        backend->close();
        cv.notify_all();
    }
};

DetectionRuntime::DetectionRuntime(const RuntimeConfig& config, std::unique_ptr<InferenceBackend> backend, const DepthRangeCalibration& calibration, const StereoCalibration& stereo_calibration)
    : impl_(std::make_unique<Impl>(config, std::move(backend), calibration, stereo_calibration)) {
}
DetectionRuntime::~DetectionRuntime() {
    stop();
}
bool DetectionRuntime::start(std::string* error) {
    std::string reason;
    if (!validateRuntimeConfig(impl_->config, reason) || !impl_->backend) {
        if (error != nullptr) {
            *error = reason.empty() ? "NPU backend unavailable in this build" : reason;
        }
        return false;
    }
    if (impl_->worker.joinable()) {
        if (error != nullptr) {
            *error = "Detection worker already started";
        }
        return false;
    }
    {
        std::scoped_lock lock(impl_->mutex);
        impl_->stopping = false;
        impl_->ready = false;
        impl_->counters = {};
        impl_->snapshot = {};
        impl_->pending.reset();
        impl_->pending_roi = {};
        impl_->last_seq = 0;
        impl_->last_capture_ns = impl_->last_admitted_ns = 0;
        impl_->cutoff_ns = steadyNs();
        ++impl_->epoch;
    }
    try {
        impl_->worker = std::thread([this] { impl_->run(); });
    } catch (const std::exception& failure) {
        if (error != nullptr) {
            *error = failure.what();
        }
        return false;
    }
    std::unique_lock<std::mutex> lock(impl_->mutex);
    impl_->cv.wait(lock, [&] { return impl_->ready; });
    if (!impl_->active.load()) {
        if (error != nullptr) {
            *error = impl_->counters.last_error;
        }
        lock.unlock();
        stop();
        return false;
    }
    if (error != nullptr) {
        error->clear();
    }
    return true;
}
void DetectionRuntime::stop() {
    {
        std::scoped_lock lock(impl_->mutex);
        impl_->stopping = true;
        impl_->snapshot = {};
        impl_->pending.reset();
        impl_->pending_roi = {};
    }
    impl_->cv.notify_all();
    if (impl_->worker.joinable()) {
        impl_->worker.join();
    }
}
bool DetectionRuntime::submit(const EncodedColorFrame& frame, const RoiRect& roi) noexcept {
    try {
        std::unique_lock<std::mutex> lock(impl_->mutex);
        if (impl_->stopping || !impl_->active.load()) {
            return false;
        }
        if (frame.bytes.empty() || frame.bytes.type() != CV_8UC1 || frame.bytes.total() > 32U * 1024U * 1024U) {
            ++impl_->counters.stale;
            return false;
        }
        if (!fresh(frame.host_ns, steadyNs(), impl_->config.max_age_ms) || frame.host_ns < impl_->cutoff_ns || frame.host_ns <= impl_->last_capture_ns || frame.seq == 0 || frame.seq <= impl_->last_seq) {
            ++impl_->counters.stale;
            return false;
        }
        const int64_t period_ns = 1000000000LL / impl_->config.max_hz;
        if (impl_->last_admitted_ns != 0 && frame.host_ns - impl_->last_admitted_ns < period_ns) {
            ++impl_->counters.rate_limited;
            return false;
        }
        const auto frame_epoch = impl_->epoch;
        impl_->last_admitted_ns = impl_->last_capture_ns = frame.host_ns;
        impl_->last_seq = frame.seq;
        lock.unlock();
        EncodedColorFrame owned = frame;
        owned.bytes = frame.bytes.clone();
        // 非法深度关闭本帧测距，彩色检测继续。
        owned.depth_mm.release();
        if (!frame.depth_mm.empty() && frame.depth_mm.type() == CV_16UC1 && frame.depth_mm.cols == impl_->range_calibration.depth.width && frame.depth_mm.rows == impl_->range_calibration.depth.height) {
            owned.depth_mm = frame.depth_mm.clone();
        }
        owned.stereo_left_gray.release();
        owned.stereo_right_gray.release();
        if (impl_->stereo_calibration.valid() && !frame.stereo_left_gray.empty() && !frame.stereo_right_gray.empty() &&
            frame.stereo_left_gray.type() == CV_8UC1 && frame.stereo_right_gray.type() == CV_8UC1 &&
            frame.stereo_left_gray.cols == impl_->stereo_calibration.left.width && frame.stereo_left_gray.rows == impl_->stereo_calibration.left.height &&
            frame.stereo_right_gray.cols == impl_->stereo_calibration.right.width && frame.stereo_right_gray.rows == impl_->stereo_calibration.right.height) {
            owned.stereo_left_gray = frame.stereo_left_gray.clone();
            owned.stereo_right_gray = frame.stereo_right_gray.clone();
        }
        lock.lock();
        if (impl_->stopping || frame_epoch != impl_->epoch || frame.seq != impl_->last_seq) {
            ++impl_->counters.invalidated;
            return false;
        }
        if (impl_->pending) {
            ++impl_->counters.replaced;
        }
        impl_->pending = std::move(owned);
        impl_->pending_roi = roi;
        ++impl_->counters.submitted;
        impl_->cv.notify_one();
        return true;
    } catch (...) {
        std::scoped_lock lock(impl_->mutex);
        impl_->counters.last_error = "Cannot copy encoded detection frame";
        impl_->stopping = true;
        impl_->snapshot = {};
        impl_->pending.reset();
        impl_->pending_roi = {};
        impl_->cv.notify_all();
        return false;
    }
}
void DetectionRuntime::setEpoch(uint64_t session, uint64_t generation) {
    std::scoped_lock lock(impl_->mutex);
    if (session == impl_->session && generation == impl_->generation) {
        return;
    }
    impl_->session = session;
    impl_->generation = generation;
    ++impl_->epoch;
    impl_->cutoff_ns = steadyNs();
    impl_->last_capture_ns = impl_->last_admitted_ns = 0;
    impl_->last_seq = 0;
    impl_->pending.reset();
    impl_->pending_roi = {};
    impl_->snapshot = {};
}
bool DetectionRuntime::latest(TargetSnapshot& out, int64_t now_ns) const {
    std::scoped_lock lock(impl_->mutex);
    if (impl_->stopping || !impl_->active.load() || !impl_->snapshot.valid || !fresh(impl_->snapshot.captured_host_ns, now_ns, impl_->config.max_age_ms) || !fresh(impl_->snapshot.produced_host_ns, now_ns, impl_->config.max_age_ms)) {
        out = {};
        return false;
    }
    out = impl_->snapshot;
    return true;
}
bool DetectionRuntime::running() const {
    return impl_->active.load();
}
DetectionRuntime::Stats DetectionRuntime::stats() const {
    std::scoped_lock lock(impl_->mutex);
    return impl_->counters;
}

}  // namespace pure_uav::detection
