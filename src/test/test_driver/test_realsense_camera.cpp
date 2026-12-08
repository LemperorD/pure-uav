#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "camera_config.hpp"
#include "camera_geometry.hpp"
#include "camera_shm.hpp"
#include "realsense_camera.hpp"

namespace {

using namespace pure_uav;
using namespace pure_uav::camera;

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool near(double a, double b, double tol = 1e-5) {
    return std::abs(a - b) <= tol;
}

void testOutputParsing() {
    RealSenseOutput output = RealSenseOutput::color;
    check(parseRealSenseOutput("ir_stereo", &output) && output == RealSenseOutput::ir_stereo, "ir_stereo parse failed");
    check(parseRealSenseOutput("STEREO", &output) && output == RealSenseOutput::ir_stereo, "stereo alias parse failed");
    check(parseRealSenseOutput("ir_left", &output) && output == RealSenseOutput::ir_left, "ir_left parse failed");
    check(parseRealSenseOutput("left", &output) && output == RealSenseOutput::ir_left, "left alias parse failed");
    check(parseRealSenseOutput("color", &output) && output == RealSenseOutput::color, "color parse failed");
    check(parseRealSenseOutput("RGB", &output) && output == RealSenseOutput::color, "rgb alias parse failed");
    check(!parseRealSenseOutput("stitched", &output), "unsupported output accepted");
    check(!parseRealSenseOutput("ir_stereo", nullptr), "null output pointer accepted");
    check(std::string(realSenseOutputName(RealSenseOutput::ir_stereo)) == "ir_stereo", "ir_stereo name mismatch");
    check(std::string(realSenseOutputName(RealSenseOutput::ir_left)) == "ir_left", "ir_left name mismatch");
    check(std::string(realSenseOutputName(RealSenseOutput::color)) == "color", "color name mismatch");
}

void testConfigValidation() {
    std::string error;
    RealSenseCamera::Config cfg;
    check(RealSenseCamera::validateConfig(cfg, &error), error.c_str());

    auto bad = cfg;
    bad.width = 100;
    check(!RealSenseCamera::validateConfig(bad, &error), "width < 320 accepted");

    bad = cfg;
    bad.color_hz = 10;
    bad.color_width = 1280;
    bad.color_height = 720;
    check(!RealSenseCamera::validateConfig(bad, &error), "mismatched color resolution accepted");

    bad = cfg;
    bad.color_hz = 0;
    bad.color_width = 1280;
    bad.color_height = 720;
    check(RealSenseCamera::validateConfig(bad, &error), "unused color resolution rejected");

    bad = cfg;
    bad.use_depth = true;
    bad.depth_width = 640;
    bad.depth_height = 480;
    bad.depth_fps = 30;
    check(RealSenseCamera::validateConfig(bad, &error), "valid depth config rejected");

    bad.depth_width = 64;
    check(!RealSenseCamera::validateConfig(bad, &error), "depth width out of range accepted");

    bad = cfg;
    bad.enable_imu = true;
    bad.gyro_fps = 10;
    check(!RealSenseCamera::validateConfig(bad, &error), "gyro_fps < 50 accepted");

    bad = cfg;
    bad.laser_power = 400.0F;
    check(!RealSenseCamera::validateConfig(bad, &error), "laser_power > 360 accepted");

    bad = cfg;
    bad.exposure = 0;
    check(!RealSenseCamera::validateConfig(bad, &error), "exposure <= 0 accepted");

    bad = cfg;
    bad.auto_exposure_limit_us = 0;
    check(!RealSenseCamera::validateConfig(bad, &error), "auto_exposure_limit_us <= 0 accepted");
    bad.auto_exposure_limit_us = 5000;
    check(RealSenseCamera::validateConfig(bad, &error), "valid auto_exposure_limit_us rejected");

    bad = cfg;
    bad.auto_gain_limit = 8;
    check(!RealSenseCamera::validateConfig(bad, &error), "auto_gain_limit < 16 accepted");
    bad.auto_gain_limit = 96;
    check(RealSenseCamera::validateConfig(bad, &error), "valid auto_gain_limit rejected");
}

void testImuSynchronizer() {
    RealSenseImuSynchronizer sync(100000);  // 100 ms gap limit

    // 早于首条 accel 的 gyro 应被丢弃。
    sync.pushGyro(500, 0.1F, 0.2F, 0.3F);
    sync.pushAccel(1000, 0.0F, -9.8F, 0.0F);
    sync.pushGyro(1250, 0.4F, 0.5F, 0.6F);
    sync.pushGyro(1750, 0.7F, 0.8F, 0.9F);
    // 非法/乱序样本被拒绝。
    sync.pushGyro(1750, 9.0F, 9.0F, 9.0F);
    sync.pushAccel(1000, 1.0F, 1.0F, 1.0F);
    sync.pushAccel(1500, std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F);
    // 第二条合法 accel 到达后触发线性插值。
    sync.pushAccel(2000, 4.0F, -9.8F, 2.0F);

    std::vector<CameraImuSample> out;
    sync.drain(out, 64);
    check(out.size() == 2U, "expected 2 interpolated IMU samples");
    check(out[0].device_us == 1250 && out[1].device_us == 1750, "interpolated timestamps mismatch");
    check(near(out[0].ax, 1.0) && near(out[0].ay, -9.8) && near(out[0].az, 0.5), "first accel interpolation wrong");
    check(near(out[0].gx, 0.4) && near(out[0].gy, 0.5) && near(out[0].gz, 0.6), "first gyro values wrong");
    check(near(out[1].ax, 3.0) && near(out[1].ay, -9.8) && near(out[1].az, 1.5), "second accel interpolation wrong");

    // 超过 gap 上限的加速度间隔不得插值。
    sync.pushGyro(50000, 1.0F, 0.0F, 0.0F);
    sync.pushAccel(200000, 0.0F, -9.8F, 0.0F);
    sync.drain(out, 64);
    check(out.empty(), "gyro across oversized accel gap was interpolated");

    // 验证 drain 上限只保留最新样本且保持严格单调。
    sync.reset();
    sync.pushAccel(1000, 0.0F, -9.8F, 0.0F);
    for (int i = 1; i <= 20; ++i) {
        sync.pushGyro(1000 + i * 100, static_cast<float>(i), 0.0F, 0.0F);
    }
    sync.pushAccel(4000, 0.0F, -9.8F, 0.0F);
    sync.drain(out, 5);
    check(out.size() == 5U, "drain max_samples cap failed");
    check(out.front().device_us == 2600 && out.back().device_us == 3000, "drain did not keep newest samples");
    for (size_t i = 1; i < out.size(); ++i) {
        check(out[i].device_us > out[i - 1].device_us, "drained IMU timestamps not strictly monotonic");
    }
}

void testExtrinsicsRoundTrip() {
    // 来自实测 D435i（SN=244222071697）的 Infrared 1/Depth -> Color 外参。
    // librealsense2 rs2_extrinsics::rotation 按列主序存储。
    const float rs_col_major[9] = {
        0.999686F,   -0.024492F,  -0.00520005F,  // col 0
        0.0245023F,   0.999698F,   0.00193113F,  // col 1
        0.00515118F, -0.00205794F, 0.999985F,    // col 2
    };
    const double t_d2c_m[3] = {0.0149378711357713, -0.000242910100496374, 0.00038353179115802};

    double R_d2c_row[9] = {};
    RealSenseCamera::columnMajorToRowMajor(rs_col_major, R_d2c_row);
    check(near(R_d2c_row[1], 0.0245023, 1e-6), "columnMajorToRowMajor(0,1) wrong");
    check(near(R_d2c_row[3], -0.024492, 1e-6), "columnMajorToRowMajor(1,0) wrong");

    double R_c2d_row[9] = {};
    double t_c2d_mm[3] = {};
    RealSenseCamera::invertExtrinsicsToColorToDepth(R_d2c_row, t_d2c_m, R_c2d_row, t_c2d_mm);

    StreamMeta meta;
    meta.width = 640;
    meta.height = 480;
    meta.fps = 30;
    meta.has_depth = 1;
    meta.range_calibration_valid = 1;
    meta.depth_width = 640;
    meta.depth_height = 480;
    meta.fx = 385.7221;
    meta.fy = 385.7221;
    meta.cx = 323.3649;
    meta.cy = 234.7903;
    meta.color_fx = 607.0861;
    meta.color_fy = 606.7062;
    meta.color_cx = 328.2094;
    meta.color_cy = 253.5069;
    for (int i = 0; i < 9; ++i) {
        meta.R_c2d[i] = R_c2d_row[i];
    }
    for (int i = 0; i < 3; ++i) {
        meta.t_mm[i] = t_c2d_mm[i];
    }

    const DepthRangeCalibration cal = pure_uav::camera::rangeCalibration(meta);
    check(cal.valid(), "D435i rangeCalibration round-trip invalid");
    for (int i = 0; i < 9; ++i) {
        check(near(cal.R_depth_to_color.val[i], R_d2c_row[i], 1e-5), "R_depth_to_color round-trip mismatch");
    }
    for (int i = 0; i < 3; ++i) {
        check(near(cal.t_depth_to_color_m[i], t_d2c_m[i], 1e-5), "t_depth_to_color_m round-trip mismatch");
    }
}

void testSeparateColorCalibration() {
    CaptureConfig rs_cfg;
    std::string error;
    check(loadCaptureConfig("config/camera.yaml", rs_cfg, error), error.c_str());
    check(rs_cfg.width == 848 && rs_cfg.height == 480 && rs_cfg.fps == 30, "RealSense camera.yaml geometry mismatch");
    // 必须加载独立 RGB 彩色内参（fx≈607.09），而不是 IR1 双目红外内参（fx≈425.90）。
    check(rs_cfg.color.valid(), "RealSense RGB color calibration invalid");
    check(near(rs_cfg.color.fx, 607.085998535156, 1e-3), "RealSense capture.color.fx did not load RGB calibration");
    check(near(rs_cfg.color.fy, 606.706237792969, 1e-3), "RealSense capture.color.fy did not load RGB calibration");
    check(rs_cfg.color_calibration_path.find("color_calibration.yaml") != std::string::npos, "RealSense color_calibration_path did not use separate color_calibration.yaml");

    CaptureConfig usb2_cfg;
    check(loadCaptureConfig("config/camera-realsense-usb2.yaml", usb2_cfg, error), error.c_str());
    check(usb2_cfg.width == 640 && usb2_cfg.height == 480 && usb2_cfg.fps == 30, "RealSense USB2 camera config geometry mismatch");
    check(near(usb2_cfg.color.fx, 607.086059570312, 1e-3) && near(usb2_cfg.color.cx, 328.209411621094, 1e-3), "RealSense USB2 RGB color calibration mismatch");

    CaptureConfig ar_cfg;
    check(loadCaptureConfig("config/camera-ar0234.yaml", ar_cfg, error), error.c_str());
    check(ar_cfg.width == 960 && ar_cfg.height == 600 && near(ar_cfg.color.fx, 297.6435, 1e-2), "AR0234 fallback color calibration regression");
}

int runLiveProbe(int argc, char** argv) {
    RealSenseCamera::Config cfg;
    cfg.width = 848;
    cfg.height = 480;
    cfg.fps = 30;
    cfg.output = RealSenseOutput::ir_stereo;
    cfg.color_hz = 10;
    cfg.use_depth = false;
    cfg.enable_imu = true;
    cfg.gyro_fps = 400;
    cfg.accel_fps = 400;
    cfg.emitter_enabled = false;
    cfg.auto_exposure = true;
    cfg.auto_exposure_limit_us = 8500;
    cfg.auto_gain_limit = 160;
    cfg.warmup_frames = 5;

    std::string prefix;
    int duration_s = 3;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--no-imu") {
            cfg.enable_imu = false;
        } else if (arg == "--no-color") {
            cfg.color_hz = 0;
        } else if (arg == "--depth") {
            cfg.use_depth = true;
        } else if (arg == "--emitter") {
            cfg.emitter_enabled = true;
        } else if (arg == "--ae-limit" && i + 1 < argc) {
            cfg.auto_exposure_limit_us = std::atoi(argv[++i]);
        } else if (arg == "--gain-limit" && i + 1 < argc) {
            cfg.auto_gain_limit = std::atoi(argv[++i]);
        } else if (arg == "--seconds" && i + 1 < argc) {
            duration_s = std::max(1, std::atoi(argv[++i]));
        } else if (arg == "--output" && i + 1 < argc) {
            if (!parseRealSenseOutput(argv[++i], &cfg.output)) {
                std::fprintf(stderr, "无效的 --output\n");
                return 2;
            }
        } else if (!arg.empty() && arg[0] != '-') {
            prefix = arg;
        }
    }

    std::mutex snap_mutex;
    cv::Mat snap_left;
    cv::Mat snap_right;
    cv::Mat snap_color;
    cv::Mat snap_depth;
    std::atomic<uint64_t> frames_count{0};
    std::atomic<uint64_t> color_count{0};
    std::atomic<uint64_t> depth_count{0};
    std::atomic<uint64_t> imu_count{0};
    double acc_sum[3] = {0.0, 0.0, 0.0};
    double gyro_sum[3] = {0.0, 0.0, 0.0};
    int64_t first_frame_us = 0;
    int64_t last_frame_us = 0;
    int64_t last_imu_us = 0;

    RealSenseCamera camera;
    std::string error;
    if (!camera.startWithFrames(
            cfg,
            [&](const CameraFrames& f) {
                frames_count.fetch_add(1, std::memory_order_relaxed);
                if (!f.color_encoded.empty()) {
                    color_count.fetch_add(1, std::memory_order_relaxed);
                }
                if (f.has_depth && !f.depth_mm.empty()) {
                    depth_count.fetch_add(1, std::memory_order_relaxed);
                }
                std::lock_guard<std::mutex> lock(snap_mutex);
                if (first_frame_us == 0) {
                    first_frame_us = f.device_us;
                }
                last_frame_us = f.device_us;
                for (const auto& s : f.imu) {
                    imu_count.fetch_add(1, std::memory_order_relaxed);
                    acc_sum[0] += s.ax;
                    acc_sum[1] += s.ay;
                    acc_sum[2] += s.az;
                    gyro_sum[0] += s.gx;
                    gyro_sum[1] += s.gy;
                    gyro_sum[2] += s.gz;
                    last_imu_us = s.device_us;
                }
                if (snap_left.empty() && !f.gray.empty()) {
                    snap_left = f.gray.clone();
                }
                if (snap_right.empty() && !f.gray_right.empty()) {
                    snap_right = f.gray_right.clone();
                }
                if (snap_color.empty() && !f.color_encoded.empty()) {
                    snap_color = f.color_encoded.clone();
                }
                if (snap_depth.empty() && !f.depth_mm.empty()) {
                    snap_depth = f.depth_mm.clone();
                }
            },
            &error)) {
        std::fprintf(stderr, "FAIL: RealSense 启动失败: %s\n", error.c_str());
        return 1;
    }

    const auto t0 = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::seconds(duration_s));
    const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    camera.stop();

    const uint64_t n_frames = frames_count.load();
    const uint64_t n_color = color_count.load();
    const uint64_t n_depth = depth_count.load();
    const uint64_t n_imu = imu_count.load();
    std::printf("Device: %s\n", camera.deviceSummary().c_str());
    std::printf("Elapsed: %.2fs | frames=%llu (%.1f Hz) | color=%llu (%.1f Hz) | depth=%llu | imu=%llu (%.1f Hz)\n", elapsed_s, static_cast<unsigned long long>(n_frames), static_cast<double>(n_frames) / elapsed_s, static_cast<unsigned long long>(n_color), static_cast<double>(n_color) / elapsed_s,
                static_cast<unsigned long long>(n_depth), static_cast<unsigned long long>(n_imu), static_cast<double>(n_imu) / elapsed_s);
    if (!snap_left.empty()) {
        std::printf("Luma mean: left=%.1f right=%.1f\n", cv::mean(snap_left)[0], snap_right.empty() ? 0.0 : cv::mean(snap_right)[0]);
    }
    if (n_imu > 0) {
        const double inv = 1.0 / static_cast<double>(n_imu);
        const double ax = acc_sum[0] * inv;
        const double ay = acc_sum[1] * inv;
        const double az = acc_sum[2] * inv;
        const double norm = std::sqrt(ax * ax + ay * ay + az * az);
        std::printf("IMU mean accel=[%.3f, %.3f, %.3f] m/s^2 (|a|=%.3f) | gyro=[%.4f, %.4f, %.4f] rad/s | last_imu-last_frame=%lld us\n", ax, ay, az, norm, gyro_sum[0] * inv, gyro_sum[1] * inv, gyro_sum[2] * inv, static_cast<long long>(last_imu_us - last_frame_us));
    }

    if (!prefix.empty()) {
        if (!snap_left.empty()) {
            cv::imwrite(prefix + "_left.png", snap_left);
        }
        if (!snap_right.empty()) {
            cv::imwrite(prefix + "_right.png", snap_right);
        }
        if (!snap_color.empty()) {
            cv::imwrite(prefix + "_color.jpg", snap_color);
        }
        if (!snap_depth.empty()) {
            cv::imwrite(prefix + "_depth.png", snap_depth);
        }
        std::printf("Saved snapshots with prefix: %s\n", prefix.c_str());
    }

    if (n_frames < 5U) {
        std::fprintf(stderr, "FAIL: 采集帧数过少 (%llu)\n", static_cast<unsigned long long>(n_frames));
        return 1;
    }
    if (cfg.color_hz > 0 && n_color == 0U) {
        std::fprintf(stderr, "FAIL: 未采集到 RGB 彩色帧\n");
        return 1;
    }
    if (cfg.use_depth && n_depth == 0U) {
        std::fprintf(stderr, "FAIL: 未采集到深度帧\n");
        return 1;
    }
    if (cfg.enable_imu && n_imu < 20U) {
        std::fprintf(stderr, "FAIL: IMU 样本数过少 (%llu)\n", static_cast<unsigned long long>(n_imu));
        return 1;
    }
    std::printf("PASS: RealSense live probe succeeded\n");
    return 0;
}

int runServerProbe(const std::string& prefix) {
    ShmChannelReader vio_reader;
    ShmChannelReader color_reader;
    std::string error;
    if (!vio_reader.open(kVioChannel, ChannelType::vio, 5000, &error)) {
        std::fprintf(stderr, "FAIL: open VIO shm failed: %s\n", error.c_str());
        return 1;
    }
    const auto stream = vio_reader.streamMeta();
    std::printf("SHM StreamMeta: %ux%u@%u stereo=%u imu=%u depth=%u range_cal=%u color_fx=%.3f depth_fx=%.3f\n", stream.width, stream.height, stream.fps, stream.has_stereo, stream.has_imu, stream.has_depth, stream.range_calibration_valid, stream.color_fx, stream.fx);
    if (stream.range_calibration_valid == 1U) {
        CaptureConfig cfg;
        if (loadCaptureConfig("config/camera.yaml", cfg, error) && cfg.width == static_cast<int>(stream.width) && cfg.height == static_cast<int>(stream.height)) {
            check(near(cfg.color.fx, stream.color_fx, 1e-6) && near(cfg.color.fy, stream.color_fy, 1e-6) && near(cfg.color.cx, stream.color_cx, 1e-6) && near(cfg.color.cy, stream.color_cy, 1e-6),
                  "StreamMeta RGB intrinsics differ from camera.yaml range_color_calibration_path");
            std::printf("Color calibration match: OK (fx=%.6f fy=%.6f cx=%.6f cy=%.6f)\n", stream.color_fx, stream.color_fy, stream.color_cx, stream.color_cy);
        }
    }

    FrameMeta vio_meta{};
    std::vector<uint8_t> vio_payload;
    uint64_t session = 0;
    uint64_t generation = 0;
    bool got_vio = false;
    for (int i = 0; i < 100; ++i) {
        if (vio_reader.readLatest(vio_meta, vio_payload, session, generation)) {
            got_vio = true;
            break;
        }
        ::usleep(20000);
    }
    if (!got_vio) {
        std::fprintf(stderr, "FAIL: no VIO frame received from camera_server\n");
        return 1;
    }
    std::printf("VIO frame: seq=%llu %ux%u gray=%u right=%u imu=%u(%zu samples) depth=%u flags=0x%x\n", static_cast<unsigned long long>(vio_meta.seq), vio_meta.width, vio_meta.height, vio_meta.gray_bytes, vio_meta.right_bytes, vio_meta.imu_bytes,
                static_cast<size_t>(vio_meta.imu_bytes) / sizeof(ShmImuSample), vio_meta.depth_bytes, vio_meta.flags);

    if (!prefix.empty() && vio_meta.gray_bytes > 0) {
        const cv::Mat left(static_cast<int>(vio_meta.height), static_cast<int>(vio_meta.width), CV_8UC1, vio_payload.data());
        cv::imwrite(prefix + "_vio_left.png", left);
        if (vio_meta.right_bytes > 0) {
            const cv::Mat right(static_cast<int>(vio_meta.height), static_cast<int>(vio_meta.width), CV_8UC1, vio_payload.data() + vio_meta.gray_bytes);
            cv::imwrite(prefix + "_vio_right.png", right);
        }
    }

    if (color_reader.open(kColorChannel, ChannelType::color, 2000, &error)) {
        FrameMeta color_meta{};
        std::vector<uint8_t> color_payload;
        for (int i = 0; i < 50; ++i) {
            if (color_reader.readLatest(color_meta, color_payload, session, generation)) {
                std::printf("COLOR frame: seq=%llu %ux%u color=%u encoding=%u depth=%u\n", static_cast<unsigned long long>(color_meta.seq), color_meta.width, color_meta.height, color_meta.color_bytes, color_meta.color_encoding, color_meta.depth_bytes);
                if (!prefix.empty() && color_meta.color_encoding == static_cast<uint32_t>(ColorEncoding::bgr)) {
                    const cv::Mat bgr(static_cast<int>(color_meta.height), static_cast<int>(color_meta.width), CV_8UC3, color_payload.data() + color_meta.depth_bytes);
                    cv::imwrite(prefix + "_color.jpg", bgr);
                }
                break;
            }
            ::usleep(20000);
        }
    }
    std::printf("PASS: RealSense server probe succeeded\n");
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc >= 2 && std::string(argv[1]) == "--live") {
            return runLiveProbe(argc, argv);
        }
        if (argc >= 2 && std::string(argv[1]) == "--server") {
            return runServerProbe(argc >= 3 ? argv[2] : "");
        }
        testOutputParsing();
        testConfigValidation();
        testImuSynchronizer();
        testExtrinsicsRoundTrip();
        testSeparateColorCalibration();
        std::printf("PASS: RealSense unit tests (sdk=%s)\n", RealSenseCamera::compiledWithSdk() ? "enabled" : "stub");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
