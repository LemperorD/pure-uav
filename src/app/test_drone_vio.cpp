// test_drone_vio：单进程融合程序（AR0234 UVC 双目 VIO + test_drone 自动起飞/悬停/降落）。
//
// 解决双进程同时占飞控串口（/dev/ttyS2）的问题：
//   1) 本进程只打开一条飞控串口（Communicator）；
//   2) 后台启动 camera_server + VioRuntime（AR0234 双目 + 帧内嵌 IMU），经同一条 Communicator
//      以 50 Hz 门控持续向 PX4 发送 MAVLink ODOMETRY；
//   3) 等待 VIO 初始化完成、ODOMETRY 稳定外发且 EKF2 收敛后，直接执行 test_drone 完整飞行流程；
//   4) 飞行与安全中止（safeAbort）期间 VIO 持续供数，仅在落地/上锁/退出收尾后统一停 VIO 与串口。
//
// 不改动 main，也不影响独立版 bin/test_drone。

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <optional>
#include <string>
#include <thread>

#include "common/mavlink.h"
#include "communicator.hpp"
#include "embedded_vio_feeder.hpp"
#include "test_drone_flight.hpp"

namespace {

using Clock = std::chrono::steady_clock;

struct CliArgs {
    // test_drone 参数
    pure_uav::test_drone_app::FlightOptions flight;
    // VIO 与通信参数（静止起飞场景默认静态初始化，无需晃动机身）
    pure_uav::app::EmbeddedVioFeeder::Config vio = [] {
        pure_uav::app::EmbeddedVioFeeder::Config cfg;
        cfg.static_init = true;
        return cfg;
    }();
    std::string driver_config = "config/driver.yaml";
    std::string serial_override;
    int baud_override = 0;
    int vio_wait_s = 10;
    bool vio_only = false;
    bool check_config = false;
    bool help = false;
    bool out_dir_set = false;
};

std::string defaultOutDir() {
    const std::time_t now = std::time(nullptr);
    std::tm tm{};
    localtime_r(&now, &tm);
    char buf[64];
    std::strftime(buf, sizeof(buf), "out/vio_takeoff_%Y%m%d_%H%M%S", &tm);
    return buf;
}

void printUsage(const char* program) {
    std::printf(
        "用法: %s [选项]\n"
        "\n"
        "单进程融合 AR0234 双目 VIO 与 test_drone 起飞流程（共用同一飞控串口）。\n"
        "\n"
        "飞行控制选项（与 test_drone 一致）:\n"
        "  --config FILE           test_drone 配置（默认 config/test_drone.yaml）\n"
        "  --self-takeoff          OFFBOARD 速度爬升（默认走 PX4 NAV_TAKEOFF）\n"
        "  --climb-out VX VY       自起飞时叠加水平速度 m/s（默认 0 0）\n"
        "  --no-pos                无位置模式（跳过 EKF 绝对水平位置等待，仍后台运行 VIO）\n"
        "  --ignore-battery        台架用：跳过电量百分比判据\n"
        "\n"
        "VIO 与链路选项:\n"
        "  --camera-config FILE    相机配置（默认 config/camera.yaml，AR0234 UVC 双目）\n"
        "  --vio-config FILE       VIO 配置（默认 config/vio.yaml）\n"
        "  --driver-config FILE    串口配置（默认 config/driver.yaml）\n"
        "  --serial DEV            临时覆盖飞控串口（例如 /dev/ttyS2 或 /dev/ttyACM0）\n"
        "  --baud N                临时覆盖串口波特率（例如 1500000）\n"
        "  --external-camera       复用已运行的 camera_server（默认自动启停）\n"
        "  --static, --static-init 静止初始化（默认开启；地面保持静止即可自动完成，无需晃动机身）\n"
        "  --dynamic-init          改用动态初始化\n"
        "  --online-timeoffset     开启在线 cam-IMU 时移估计\n"
        "  --no-online-timeoffset  关闭在线 cam-IMU 时移估计（AR0234 默认关闭）\n"
        "  --imu-to-body-rpy R P Y 覆盖 IMU→机体安装旋转角（ZYX 欧拉角，度）\n"
        "  --vio-wait-s S          进入预检前等待 VIO 与 EKF 收敛的最大秒数（默认 10）\n"
        "  --vio-only              只运行 VIO 并向飞控发 ODOMETRY（不进入解锁/起飞，Ctrl-C 退出）\n"
        "  --no-send-vio           后台跑 VIO 但不发 ODOMETRY（仅调试）\n"
        "  --out DIR               VIO 轨迹/位姿输出目录（默认 out/vio_takeoff_<时间戳>；空串关闭）\n"
        "  --check-config          校验所有配置后退出（不打开硬件）\n"
        "  -h, --help              查看帮助\n",
        program);
}

bool parseArgs(int argc, char** argv, CliArgs& args, std::string& error) {
    auto need = [&](int& i, const char* flag) -> const char* {
        if (i + 1 >= argc) {
            error = std::string(flag) + " 缺少参数";
            return nullptr;
        }
        return argv[++i];
    };

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            args.help = true;
            return true;
        }
        if (a == "--config") {
            const char* v = need(i, "--config");
            if (!v) return false;
            args.flight.config = v;
        } else if (a == "--self-takeoff") {
            args.flight.self_takeoff = true;
        } else if (a == "--no-pos") {
            args.flight.no_pos = true;
        } else if (a == "--ignore-battery") {
            args.flight.ignore_battery = true;
        } else if (a == "--climb-out") {
            if (i + 2 >= argc) {
                error = "--climb-out 需要两个参数 (vx vy)";
                return false;
            }
            args.flight.climb_out_x = std::strtof(argv[++i], nullptr);
            args.flight.climb_out_y = std::strtof(argv[++i], nullptr);
        } else if (a == "--camera-config") {
            const char* v = need(i, "--camera-config");
            if (!v) return false;
            args.vio.camera_config = v;
        } else if (a == "--vio-config") {
            const char* v = need(i, "--vio-config");
            if (!v) return false;
            args.vio.vio_config = v;
        } else if (a == "--driver-config") {
            const char* v = need(i, "--driver-config");
            if (!v) return false;
            args.driver_config = v;
        } else if (a == "--serial") {
            const char* v = need(i, "--serial");
            if (!v) return false;
            args.serial_override = v;
        } else if (a == "--baud") {
            const char* v = need(i, "--baud");
            if (!v) return false;
            args.baud_override = std::atoi(v);
            if (args.baud_override <= 0) {
                error = "--baud 必须大于 0";
                return false;
            }
        } else if (a == "--external-camera") {
            args.vio.external_camera = true;
        } else if (a == "--static" || a == "--static-init") {
            args.vio.static_init = true;
        } else if (a == "--dynamic-init") {
            args.vio.static_init = false;
        } else if (a == "--online-timeoffset") {
            args.vio.online_timeoffset = true;
        } else if (a == "--no-online-timeoffset") {
            args.vio.online_timeoffset = false;
        } else if (a == "--imu-to-body-rpy") {
            if (i + 3 >= argc) {
                error = "--imu-to-body-rpy 需要三个角度参数 (roll pitch yaw)";
                return false;
            }
            args.vio.imu_to_body_rpy_deg = std::array<double, 3>{
                std::strtod(argv[++i], nullptr),
                std::strtod(argv[++i], nullptr),
                std::strtod(argv[++i], nullptr),
            };
        } else if (a == "--vio-wait-s") {
            const char* v = need(i, "--vio-wait-s");
            if (!v) return false;
            args.vio_wait_s = std::atoi(v);
            if (args.vio_wait_s < 1 || args.vio_wait_s > 600) {
                error = "--vio-wait-s 范围应为 [1, 600]";
                return false;
            }
        } else if (a == "--vio-only") {
            args.vio_only = true;
        } else if (a == "--no-send-vio") {
            args.vio.send_odometry = false;
        } else if (a == "--out") {
            const char* v = need(i, "--out");
            if (!v) return false;
            args.vio.out_dir = v;
            args.out_dir_set = true;
        } else if (a == "--check-config") {
            args.check_config = true;
        } else {
            error = "未知参数: " + a;
            return false;
        }
    }
    return true;
}

bool waitBasicPx4Heartbeat(pure_uav::Communicator& comm, int timeout_s) {
    const auto start = Clock::now();
    auto next_log = start;
    while (Clock::now() - start < std::chrono::seconds(timeout_s)) {
        if (pure_uav::test_drone_app::isInterrupted()) {
            std::printf("[LINK] 等待飞控心跳时收到中断\n");
            return false;
        }
        if (comm.isConnected() && comm.targetLocked()) {
            if (comm.getAutopilot() == MAV_AUTOPILOT_PX4) {
                std::printf("[LINK] 飞控已连接: autopilot=%s mode=%s\n", comm.getAutopilotNameCn(), comm.getFlightModeNameCn());
                std::fflush(stdout);
                return true;
            }
            if (comm.getAutopilot() != 0) {
                std::fprintf(stderr, "[LINK][ERROR] 固件不是 PX4: autopilot=%s\n", comm.getAutopilotNameCn());
                return false;
            }
        }
        if (Clock::now() >= next_log) {
            std::printf("[LINK] 等待 PX4 心跳… connected=%d locked=%d heartbeatAgeMs=%lld\n",
                        comm.isConnected() ? 1 : 0, comm.targetLocked() ? 1 : 0,
                        static_cast<long long>(comm.lastHeartbeatAgeMs()));
            std::fflush(stdout);
            next_log += std::chrono::seconds(1);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::fprintf(stderr, "[LINK][ERROR] %d 秒内未收到 PX4 心跳\n", timeout_s);
    return false;
}

bool waitVioAndEkfReady(pure_uav::Communicator& comm, const pure_uav::app::EmbeddedVioFeeder& feeder,
                        int timeout_s, int estimator_max_age_ms, bool require_ekf_pos, bool send_odometry) {
    constexpr uint64_t kMinSentPoses = 10;
    // 实机 PX4 固件上电与融合 VIO 后 ESTIMATOR_STATUS.flags 实测为 302 -> 830：
    // pos_horiz_abs(16) + pos_vert_abs(32) + pred_pos_horiz_abs(512) 均已置位，但 bit0(attitude) 长期为 0。
    // 姿态新鲜度与有限性由 ATTITUDE 遥测单独核验，这里严格要求绝对水平+垂直位置位。
    constexpr uint16_t kRequiredEkfPos = pure_uav::kEstimatorPosHorizAbs | pure_uav::kEstimatorPosVertAbs;

    if (feeder.staticInitEnabled()) {
        std::printf("[WAIT_VIO] 静止初始化：保持机体在地面静止，等待双目 VIO 初始化与飞控 EKF 收敛（最多 %ds，无需晃动机身）…\n",
                    timeout_s);
    } else {
        std::printf("[WAIT_VIO] 等待 VIO 初始化与飞控 EKF 收敛（最多 %ds；地面静止可由 ZUPT 自动静初始化，也可平稳移动）…\n",
                    timeout_s);
    }
    std::fflush(stdout);

    const auto start = Clock::now();
    auto next_log = start;
    bool requested_streams = false;
    while (Clock::now() - start < std::chrono::seconds(timeout_s)) {
        if (pure_uav::test_drone_app::isInterrupted()) {
            std::printf("[WAIT_VIO] 等待 VIO 就绪时收到中断\n");
            return false;
        }
        const auto st = feeder.status();
        if (!st.running || !st.camera_running) {
            std::fprintf(stderr, "[WAIT_VIO][ERROR] VIO 或相机服务已退出：%s\n", st.last_error.empty() ? "-" : st.last_error.c_str());
            return false;
        }

        const bool vio_ok = st.initialized &&
                            st.health == static_cast<int>(pure_uav::VioHealthState::OK) &&
                            (!send_odometry || st.sent >= kMinSentPoses);
        pure_uav::EstimatorStatus est;
        const bool est_fresh = comm.getEstimatorStatus(est, estimator_max_age_ms);
        pure_uav::Attitude att;
        const bool att_fresh = comm.getAttitude(att, 500);
        const bool ekf_pos_ok = est_fresh && (est.flags & kRequiredEkfPos) == kRequiredEkfPos;
        const bool ekf_ok = !require_ekf_pos || (ekf_pos_ok && att_fresh);

        if (vio_ok && ekf_ok) {
            if (require_ekf_pos && est_fresh && (est.flags & pure_uav::kEstimatorAttitude) == 0) {
                std::printf("[WAIT_VIO][WARN] EKF flags=%d 已置位 pos_horiz_abs+pos_vert_abs（VIO 已融合），attitude 位未置位但 ATTITUDE 遥测正常（attAge=%lldms），继续进入预检\n",
                            static_cast<int>(est.flags), static_cast<long long>(comm.attitudeAgeMs()));
            }
            std::printf("[WAIT_VIO] ✅ VIO 与飞控 EKF 已就绪：health=OK feat=%d sent=%llu ekf_flags=%d\n",
                        st.features, static_cast<unsigned long long>(st.sent),
                        est_fresh ? static_cast<int>(est.flags) : -1);
            std::fflush(stdout);
            return true;
        }

        if (require_ekf_pos && !requested_streams &&
            Clock::now() - start >= std::chrono::seconds(2) &&
            (!est_fresh || !att_fresh)) {
            comm.requestDefaultStreams();
            requested_streams = true;
            std::printf("[WAIT_VIO][WARN] 飞控遥测未齐（estAge=%lldms attAge=%lldms），已重新请求默认消息流\n",
                        static_cast<long long>(comm.estimatorStatusAgeMs()),
                        static_cast<long long>(comm.attitudeAgeMs()));
            std::fflush(stdout);
        }

        if (Clock::now() >= next_log) {
            const int elapsed = static_cast<int>(std::chrono::duration_cast<std::chrono::seconds>(Clock::now() - start).count());
            std::printf("[WAIT_VIO] %d/%ds init=%d health=%s feat=%d sent=%llu ekf_ok=%d(pos_ok=%d att_ok=%d attAge=%lldms flags=%d)\n",
                        elapsed, timeout_s, st.initialized ? 1 : 0,
                        pure_uav::toString(static_cast<pure_uav::VioHealthState>(st.health)),
                        st.features, static_cast<unsigned long long>(st.sent),
                        ekf_ok ? 1 : 0, ekf_pos_ok ? 1 : 0, att_fresh ? 1 : 0,
                        static_cast<long long>(comm.attitudeAgeMs()),
                        est_fresh ? static_cast<int>(est.flags) : -1);
            std::fflush(stdout);
            next_log += std::chrono::seconds(2);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    const auto st = feeder.status();
    pure_uav::EstimatorStatus est;
    const bool est_fresh = comm.getEstimatorStatus(est, estimator_max_age_ms);
    pure_uav::Attitude att;
    const bool att_fresh = comm.getAttitude(att, 500);
    const bool ekf_pos_ok = est_fresh && (est.flags & kRequiredEkfPos) == kRequiredEkfPos;
    const char* hint = "请检查 VIO 与飞控状态";
    if (!st.initialized) {
        hint = "VIO 尚未初始化（请保持机体静止、确认前方有纹理且未遮挡/过曝，或适当调大 --vio-wait-s）";
    } else if (st.health != static_cast<int>(pure_uav::VioHealthState::OK) || (send_odometry && st.sent < kMinSentPoses)) {
        hint = "VIO 健康或 ODOMETRY 外发数量不足（检查 age 是否超 max_age_ms 或视觉特征数）";
    } else if (require_ekf_pos && !est_fresh) {
        hint = "未收到飞控 ESTIMATOR_STATUS 遥测";
    } else if (require_ekf_pos && !ekf_pos_ok) {
        hint = "PX4 EKF 尚未置位 pos_horiz_abs+pos_vert_abs，请检查 EKF2_EV_CTRL 参数";
    } else if (require_ekf_pos && !att_fresh) {
        hint = "未收到飞控 ATTITUDE 遥测，请检查 MAVLink 流配置";
    }
    std::fprintf(stderr,
                 "[WAIT_VIO][ERROR] 超时（%ds）未就绪：init=%d health=%s feat=%d sent=%llu pos_ok=%d att_ok=%d(attAge=%lldms) ekf_flags=%d（%s）\n",
                 timeout_s, st.initialized ? 1 : 0,
                 pure_uav::toString(static_cast<pure_uav::VioHealthState>(st.health)),
                 st.features, static_cast<unsigned long long>(st.sent),
                 ekf_pos_ok ? 1 : 0, att_fresh ? 1 : 0,
                 static_cast<long long>(comm.attitudeAgeMs()),
                 est_fresh ? static_cast<int>(est.flags) : -1, hint);
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    CliArgs args;
    std::string error;
    if (!parseArgs(argc, argv, args, error)) {
        std::fprintf(stderr, "参数错误: %s\n", error.c_str());
        printUsage(argv[0]);
        return 2;
    }
    if (args.help) {
        printUsage(argv[0]);
        return 0;
    }
    if (!args.out_dir_set && !args.check_config) {
        args.vio.out_dir = defaultOutDir();
    }

    // 1. 校验三份配置：test_drone.yaml、driver.yaml、camera.yaml + vio.yaml
    int link_timeout_s = 10;
    int estimator_max_age_ms = 1000;
    std::string resolved_td_path;
    if (!pure_uav::test_drone_app::validateTestDroneConfigFile(args.flight.config, link_timeout_s, estimator_max_age_ms, resolved_td_path, error)) {
        std::fprintf(stderr, "[CONFIG][ERROR] %s\n", error.c_str());
        return 2;
    }

    const std::string resolved_driver_path = pure_uav::findConfigFile(args.driver_config);
    pure_uav::CommConfig comm_cfg;
    if (!pure_uav::loadCommConfig(resolved_driver_path, comm_cfg)) {
        std::fprintf(stderr, "[CONFIG][ERROR] 通信配置加载失败: %s\n", resolved_driver_path.c_str());
        return 2;
    }
    if (!args.serial_override.empty()) {
        comm_cfg.device = args.serial_override;
    }
    if (args.baud_override > 0) {
        comm_cfg.baudrate = args.baud_override;
    }

    pure_uav::app::EmbeddedVioFeeder feeder;
    if (!feeder.loadConfig(args.vio, error)) {
        std::fprintf(stderr, "[CONFIG][ERROR] VIO/相机配置错误: %s\n", error.c_str());
        return 2;
    }

    if (args.check_config) {
        std::printf("Configuration OK (test_drone_vio)\n");
        std::printf("  test_drone    : %s (link_timeout_s=%d, vio_wait_s=%d, vio_only=%s)\n",
                    resolved_td_path.c_str(), link_timeout_s, args.vio_wait_s, args.vio_only ? "true" : "false");
        std::printf("  driver_config : %s (%s @ %d)\n", resolved_driver_path.c_str(), comm_cfg.device.c_str(), comm_cfg.baudrate);
        feeder.printConfig();
        return 0;
    }

    pure_uav::test_drone_app::installSignalHandlers();

    // 2. 打开唯一飞控串口并等 PX4 心跳
    pure_uav::Communicator comm;
    comm.setSystemId(2);
    comm.setComponentId(1);
    if (!comm.start(comm_cfg)) {
        std::fprintf(stderr, "[LINK][ERROR] 串口打开失败: %s @ %d\n", comm_cfg.device.c_str(), comm_cfg.baudrate);
        return 1;
    }
    std::printf("[LINK] 已打开唯一飞控串口: %s @ %d（VIO 与飞行控制共用）\n", comm_cfg.device.c_str(), comm_cfg.baudrate);
    std::fflush(stdout);

    if (!waitBasicPx4Heartbeat(comm, link_timeout_s)) {
        comm.stop();
        return 1;
    }

    // 3. 启动内嵌 VIO（自动拉起 AR0234 camera_server，后台 50 Hz 推送 ODOMETRY）
    std::atomic<bool> startup_stop{false};
    std::thread sig_bridge([&] {
        while (!startup_stop.load(std::memory_order_relaxed)) {
            if (pure_uav::test_drone_app::isInterrupted()) {
                startup_stop.store(true);
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    });
    const bool vio_started = feeder.start(comm, startup_stop, error);
    startup_stop.store(true);
    if (sig_bridge.joinable()) {
        sig_bridge.join();
    }
    if (!vio_started) {
        if (!pure_uav::test_drone_app::isInterrupted()) {
            std::fprintf(stderr, "[VIO][ERROR] 内嵌 VIO 启动失败: %s\n", error.c_str());
        }
        comm.stop();
        return pure_uav::test_drone_app::isInterrupted() ? 0 : 1;
    }

    int exit_code = 0;
    if (args.vio_only) {
        std::printf("[VIO] --vio-only 模式：仅向飞控发送 ODOMETRY，不进入解锁/起飞（按 Ctrl-C 退出）\n");
        std::fflush(stdout);
        while (!pure_uav::test_drone_app::isInterrupted()) {
            const auto st = feeder.status();
            if (!st.running || !st.camera_running) {
                std::fprintf(stderr, "[VIO][ERROR] VIO 或相机服务已停止：%s\n", st.last_error.empty() ? "-" : st.last_error.c_str());
                exit_code = 1;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    } else {
        // 4. 等待 VIO 初始化完成并向飞控稳定喂出 ODOMETRY（且非 --no-pos 时等 EKF 收敛）
        const bool require_ekf_pos = !args.flight.no_pos && args.vio.send_odometry;
        if (!waitVioAndEkfReady(comm, feeder, args.vio_wait_s, estimator_max_age_ms, require_ekf_pos, args.vio.send_odometry)) {
            exit_code = pure_uav::test_drone_app::isInterrupted() ? 0 : 1;
        } else {
            // 5. 执行完整 test_drone 飞行流程（期间 VIO 持续在后台发 ODOMETRY，即使触发 safeAbort 也不会断流）
            args.flight.skip_system_time_check = feeder.cameraImu();
            exit_code = pure_uav::test_drone_app::runFlightWithOpenLink(comm, args.flight);
        }
    }

    // 6. 落地/退出后再停 VIO、停 camera_server、最后关串口
    const auto final_st = feeder.status();
    feeder.stop();
    comm.stop();

    std::printf("\n[VIO] 结束汇总：frames=%llu poses=%llu sent=%llu send_errors=%llu blocked=%llu\n",
                static_cast<unsigned long long>(final_st.frames_fed),
                static_cast<unsigned long long>(final_st.poses),
                static_cast<unsigned long long>(final_st.sent),
                static_cast<unsigned long long>(final_st.send_errors),
                static_cast<unsigned long long>(final_st.blocked));
    if (!feeder.outDir().empty()) {
        std::printf("[VIO] 轨迹输出：%s\n", feeder.outDir().c_str());
        std::printf("      python3 src/vio/scripts/analyze_live.py %s\n", feeder.outDir().c_str());
    }
    return exit_code;
}
