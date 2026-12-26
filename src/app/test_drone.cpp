// test_drone：机载真机流程测试。
//
// 只验证飞控侧链路与飞行模式流程，不启动相机、VIO、检测：
//   wait_link → preflight → arm → AUTO_TAKEOFF → 爬升
//   → OFFBOARD 零速度悬停 → AUTO_LAND → disarm
//
// 参数见 config/test_drone.yaml；绝对安全上限仍由本文件的 constexpr 限制。

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

#include "common/mavlink.h"
#include "communicator.hpp"
#ifdef PURE_TEST_DRONE_LIBRARY
#include "test_drone_flight.hpp"
#endif

namespace {

using namespace pure_uav;
using Clock = std::chrono::steady_clock;

// 代码中的硬上限：YAML 只能在这个范围内调参。
constexpr float kHardMaxTakeoffAltitudeM = 3.0F;
constexpr int kHardMaxHoverSeconds = 60;
constexpr int kHardMinOffboardHz = 10;
constexpr int kHardMaxOffboardHz = 50;
constexpr int kHardMaxTimeoutSeconds = 120;
constexpr double kMaxGroundReferenceStddevM = 0.05;
// 起飞高度可行性校验裕量：相对高度 = current_distance - ground_range_m，
// 必须保证 takeoff_altitude_m + ground_range_m + 裕量 ≤ 通信层测距接受上限。
constexpr double kDownRangeFeasibilityMarginM = 0.10;
constexpr int kGroundReferenceSamples = 20;
constexpr int kGroundReferenceIntervalMs = 50;
constexpr int kMainLoopPeriodMs = 50;
constexpr int kStatusPeriodMs = 1000;
constexpr int kBatteryAlarmPercent = 20;
constexpr double kLandAltitudeM = 0.10;
constexpr double kLandClimbMps = 0.10;
// 无位置模式降落：贴地判据。比 kLandAltitudeM 略宽，留出测距高度基准
// 在下降过程中的漂移余量；只用高度、不等速度（下降速率本身就是 0.10 m/s）。
constexpr double kNoPosTouchdownAltM = 0.12;
// 硬兜底：读数已经明显低于起飞点（基准漂移或过冲），不再等待，立即结束下降（交遥控器，不自动上锁）。
constexpr double kNoPosHardFloorAltM = -0.05;
// 返航到位判据：水平偏差阈值 (机库平台 0.59 m 见方，留出半个体宽的余量)
constexpr double kReturnToleranceM = 0.10;
constexpr double kReturnKp = 1.2;         // 位置误差 -> 速度 (1/s)
constexpr double kReturnMaxSpeed = 0.30;  // 水平限幅 m/s
constexpr double kReturnMaxClimb = 0.25;  // 垂直限幅 m/s
constexpr double kReturnDeadband = 0.03;  // 位置死区 m
// 光流相对位置水平保持：位置误差 -> 速度 + 实测水平速度阻尼。
// 仅爬升段仍用这套 PD（offboardHover 的非 no-pos 分支也还在用）；
// --no-pos 的悬停/降落水平保持已改为 x/y 位置 setpoint 交 PX4 原生位置环。
constexpr double kFlowHoldKd = 0.25;              // 水平速度阻尼
constexpr double kFlowLandAlignTolM = 0.05;        // 下降前对中容差 m
constexpr double kFlowLandAlignSpeedMps = 0.08;    // 下降前水平速度容差 m/s
constexpr double kFlowLandAlignStableS = 0.30;     // 对中后稳定时间 s
constexpr double kFlowLandAbortErrorM = 0.40;      // 下降中水平偏差保护阈值 m
constexpr double kFlowLandTouchdownTolM = 0.08;    // 贴地前水平位置容差 m
constexpr double kFlowLandTouchdownSpeedMps = 0.06;  // 贴地前水平速度容差 m/s
constexpr double kFlowLandTouchdownStableS = 0.20;   // 贴地前水平稳定时间 s
constexpr double kRadToDeg = 57.29577951308232;
constexpr double kQuatNormTolerance = 1e-3;

enum class Phase {
    kConfig,
    kWaitLink,
    kPreflight,
    kGroundReference,
    kArm,
    kTakeoffMode,
    kTakeoffCommand,
    kClimb,
    kOffboard,
    kHover,
    kLand,
    kDisarm,
    kAbort,
    kDone,
};

const char* phaseName(Phase phase) {
    switch (phase) {
        case Phase::kConfig:
            return "CONFIG";
        case Phase::kWaitLink:
            return "WAIT_LINK";
        case Phase::kPreflight:
            return "PREFLIGHT";
        case Phase::kGroundReference:
            return "GROUND_REF";
        case Phase::kArm:
            return "ARM";
        case Phase::kTakeoffMode:
            return "TAKEOFF_MODE";
        case Phase::kTakeoffCommand:
            return "TAKEOFF_CMD";
        case Phase::kClimb:
            return "CLIMB";
        case Phase::kOffboard:
            return "OFFBOARD";
        case Phase::kHover:
            return "HOVER";
        case Phase::kLand:
            return "LAND";
        case Phase::kDisarm:
            return "DISARM";
        case Phase::kAbort:
            return "ABORT";
        case Phase::kDone:
            return "DONE";
    }
    return "UNKNOWN";
}

volatile std::sig_atomic_t g_interrupted = 0;

void onSignal(int /*unused*/) {
    g_interrupted = 1;
}

bool interrupted() {
    return g_interrupted != 0;
}

// 进入安全退出流程后清掉中断标志：一次 Ctrl+C/SIGTERM 只负责触发退出，
// 不应让清理/交接流程第一行的 interrupted() 直接失败（旧 bug：safeAbort 什么都没做就退出，
// 飞机被留在 armed + OFFBOARD 且停流，飞控进 offboard 失联 failsafe，遥控器切不回去）。
// 清理期间再按一次 Ctrl+C 仍会重新置位，可强制中止清理。
void clearInterrupted() {
    g_interrupted = 0;
}

// ============================================================================
//  配置
// ============================================================================

struct TestDroneConfig {
    float takeoff_altitude_m = 1.0F;
    int hover_s = 10;

    int link_timeout_s = 10;
    int heartbeat_max_age_ms = 3000;
    int attitude_max_age_ms = 200;
    int local_position_max_age_ms = 200;
    // 下视测距 DISTANCE_SENSOR.current_distance 最大允许年龄：test_drone 唯一的高度标准。
    int altitude_max_age_ms = 200;
    int system_time_max_age_ms = 2000;
    // 【2026-12-11】EKF 收敛标志（ESTIMATOR_STATUS）最大允许年龄。超过即视为没有可信的位置结论。
    int estimator_max_age_ms = 1000;

    int ack_timeout_ms = 2000;
    int arm_timeout_s = 5;
    int mode_timeout_s = 5;

    int min_battery_percent = 30;
    double max_tilt_deg = 10.0;
    double max_vertical_speed_mps = 0.2;

    int takeoff_timeout_s = 30;
    double height_tolerance_m = 0.15;
    double height_stable_s = 1.0;
    // 自起飞 (OFFBOARD 速度爬升) 的垂速上限与加速度上限.
    // 默认 0.4 m/s / 0.4 m/s^2: 机库平台只有 0.59 m 见方, 慢爬比快冲安全.
    double climb_max_mps = 0.4;
    double climb_accel_mps2 = 0.4;

    int offboard_rate_hz = 20;
    double offboard_prestream_s = 1.0;
    double hover_altitude_tolerance_m = 0.3;

    int land_timeout_s = 30;
};

bool checkKeys(const YAML::Node& node, std::initializer_list<const char*> allowed, const char* section, std::string& error) {
    if (!node) {
        return true;
    }
    if (!node.IsMap()) {
        error = std::string(section) + " 必须是映射";
        return false;
    }
    for (const auto& item : node) {
        if (!item.first.IsScalar()) {
            error = std::string(section) + " 存在非字符串键";
            return false;
        }
        const std::string key = item.first.as<std::string>();
        bool known = false;
        for (const char* name : allowed) {
            if (key == name) {
                known = true;
                break;
            }
        }
        if (!known) {
            error = std::string(section) + " 存在未知键: " + key;
            return false;
        }
    }
    return true;
}

bool readInt(const YAML::Node& node, const char* key, int& out, std::string& error) {
    if (!node || !node[key]) {
        return true;
    }
    try {
        out = node[key].as<int>();
    } catch (const YAML::Exception&) {
        error = std::string("键 ") + key + " 不是整数";
        return false;
    }
    return true;
}

bool readDouble(const YAML::Node& node, const char* key, double& out, std::string& error) {
    if (!node || !node[key]) {
        return true;
    }
    try {
        out = node[key].as<double>();
    } catch (const YAML::Exception&) {
        error = std::string("键 ") + key + " 不是数字";
        return false;
    }
    return true;
}

bool readFloat(const YAML::Node& node, const char* key, float& out, std::string& error) {
    double value = static_cast<double>(out);
    if (!readDouble(node, key, value, error)) {
        return false;
    }
    out = static_cast<float>(value);
    return true;
}

bool rangeError(const char* field, double value, const char* range, std::string& error) {
    std::ostringstream os;
    os << field << "=" << value << " 超出允许范围 " << range;
    error = os.str();
    return false;
}

bool validateConfig(const TestDroneConfig& cfg, std::string& error) {
    if (cfg.takeoff_altitude_m < 0.3F || cfg.takeoff_altitude_m > kHardMaxTakeoffAltitudeM) {
        return rangeError("takeoff_altitude_m", cfg.takeoff_altitude_m, "[0.3, 3.0]", error);
    }
    if (cfg.hover_s < 1 || cfg.hover_s > kHardMaxHoverSeconds) {
        return rangeError("hover_s", cfg.hover_s, "[1, 60]", error);
    }
    if (cfg.link_timeout_s < 1 || cfg.link_timeout_s > 60) {
        return rangeError("link.timeout_s", cfg.link_timeout_s, "[1, 60]", error);
    }
    if (cfg.heartbeat_max_age_ms < 500 || cfg.heartbeat_max_age_ms > 10000) {
        return rangeError("link.heartbeat_max_age_ms", cfg.heartbeat_max_age_ms, "[500, 10000]", error);
    }
    if (cfg.attitude_max_age_ms < 50 || cfg.attitude_max_age_ms > 1000) {
        return rangeError("link.attitude_max_age_ms", cfg.attitude_max_age_ms, "[50, 1000]", error);
    }
    if (cfg.local_position_max_age_ms < 50 || cfg.local_position_max_age_ms > 1000) {
        return rangeError("link.local_position_max_age_ms", cfg.local_position_max_age_ms, "[50, 1000]", error);
    }
    if (cfg.altitude_max_age_ms < 50 || cfg.altitude_max_age_ms > 1000) {
        return rangeError("link.altitude_max_age_ms", cfg.altitude_max_age_ms, "[50, 1000]", error);
    }
    if (cfg.system_time_max_age_ms < 500 || cfg.system_time_max_age_ms > 5000) {
        return rangeError("link.system_time_max_age_ms", cfg.system_time_max_age_ms, "[500, 5000]", error);
    }
    if (cfg.estimator_max_age_ms < 100 || cfg.estimator_max_age_ms > 5000) {
        return rangeError("link.estimator_max_age_ms", cfg.estimator_max_age_ms, "[100, 5000]", error);
    }
    if (cfg.ack_timeout_ms < 200 || cfg.ack_timeout_ms > 10000) {
        return rangeError("command.ack_timeout_ms", cfg.ack_timeout_ms, "[200, 10000]", error);
    }
    if (cfg.arm_timeout_s < 1 || cfg.arm_timeout_s > 30) {
        return rangeError("command.arm_timeout_s", cfg.arm_timeout_s, "[1, 30]", error);
    }
    if (cfg.mode_timeout_s < 1 || cfg.mode_timeout_s > 30) {
        return rangeError("command.mode_timeout_s", cfg.mode_timeout_s, "[1, 30]", error);
    }
    if (cfg.min_battery_percent < 10 || cfg.min_battery_percent > 100) {
        return rangeError("preflight.min_battery_percent", cfg.min_battery_percent, "[10, 100]", error);
    }
    if (cfg.max_tilt_deg < 1.0 || cfg.max_tilt_deg > 30.0) {
        return rangeError("preflight.max_tilt_deg", cfg.max_tilt_deg, "[1, 30]", error);
    }
    if (cfg.max_vertical_speed_mps < 0.0 || cfg.max_vertical_speed_mps > 1.0) {
        return rangeError("preflight.max_vertical_speed_mps", cfg.max_vertical_speed_mps, "[0, 1]", error);
    }
    if (cfg.takeoff_timeout_s < 5 || cfg.takeoff_timeout_s > kHardMaxTimeoutSeconds) {
        return rangeError("takeoff.timeout_s", cfg.takeoff_timeout_s, "[5, 120]", error);
    }
    if (cfg.height_tolerance_m < 0.05 || cfg.height_tolerance_m > 0.5) {
        return rangeError("takeoff.height_tolerance_m", cfg.height_tolerance_m, "[0.05, 0.5]", error);
    }
    if (cfg.height_stable_s < 0.2 || cfg.height_stable_s > 5.0) {
        return rangeError("takeoff.height_stable_s", cfg.height_stable_s, "[0.2, 5.0]", error);
    }
    if (cfg.climb_max_mps < 0.1 || cfg.climb_max_mps > 1.5) {
        return rangeError("takeoff.climb_max_mps", cfg.climb_max_mps, "[0.1, 1.5]", error);
    }
    if (cfg.climb_accel_mps2 < 0.1 || cfg.climb_accel_mps2 > 3.0) {
        return rangeError("takeoff.climb_accel_mps2", cfg.climb_accel_mps2, "[0.1, 3.0]", error);
    }
    if (cfg.offboard_rate_hz < kHardMinOffboardHz || cfg.offboard_rate_hz > kHardMaxOffboardHz) {
        return rangeError("offboard.rate_hz", cfg.offboard_rate_hz, "[10, 50]", error);
    }
    if (cfg.offboard_prestream_s < 0.2 || cfg.offboard_prestream_s > 5.0) {
        return rangeError("offboard.prestream_s", cfg.offboard_prestream_s, "[0.2, 5.0]", error);
    }
    if (cfg.hover_altitude_tolerance_m < 0.1 || cfg.hover_altitude_tolerance_m > 1.0) {
        return rangeError("offboard.hover_altitude_tolerance_m", cfg.hover_altitude_tolerance_m, "[0.1, 1.0]", error);
    }
    if (cfg.land_timeout_s < 5 || cfg.land_timeout_s > kHardMaxTimeoutSeconds) {
        return rangeError("land.timeout_s", cfg.land_timeout_s, "[5, 120]", error);
    }
    return true;
}

bool loadConfig(const std::string& path, TestDroneConfig& cfg, std::string& error) {
    YAML::Node root;
    try {
        root = YAML::LoadFile(path);
    } catch (const YAML::Exception& e) {
        error = "打不开或解析失败: " + path + " (" + e.what() + ")";
        return false;
    }
    if (!root.IsMap()) {
        error = "配置根节点必须是映射";
        return false;
    }
    if (!checkKeys(root, {"test_drone", "link", "preflight", "command", "takeoff", "offboard", "land"}, "root", error)) {
        return false;
    }

    const YAML::Node td = root["test_drone"];
    if (!td || !td.IsMap()) {
        error = "缺少 test_drone 段";
        return false;
    }
    if (!checkKeys(td, {"takeoff_altitude_m", "hover_s"}, "test_drone", error)) {
        return false;
    }
    if (!td["takeoff_altitude_m"] || !td["hover_s"]) {
        error = "test_drone 必须包含 takeoff_altitude_m 和 hover_s";
        return false;
    }
    if (!readFloat(td, "takeoff_altitude_m", cfg.takeoff_altitude_m, error) || !readInt(td, "hover_s", cfg.hover_s, error)) {
        return false;
    }

    const YAML::Node link = root["link"];
    if (!checkKeys(link, {"timeout_s", "heartbeat_max_age_ms", "attitude_max_age_ms", "local_position_max_age_ms", "altitude_max_age_ms", "system_time_max_age_ms", "estimator_max_age_ms"}, "link", error)) {
        return false;
    }
    if (!readInt(link, "timeout_s", cfg.link_timeout_s, error) || !readInt(link, "heartbeat_max_age_ms", cfg.heartbeat_max_age_ms, error) || !readInt(link, "attitude_max_age_ms", cfg.attitude_max_age_ms, error) || !readInt(link, "local_position_max_age_ms", cfg.local_position_max_age_ms, error) ||
        !readInt(link, "altitude_max_age_ms", cfg.altitude_max_age_ms, error) || !readInt(link, "system_time_max_age_ms", cfg.system_time_max_age_ms, error) || !readInt(link, "estimator_max_age_ms", cfg.estimator_max_age_ms, error)) {
        return false;
    }

    const YAML::Node command = root["command"];
    if (!checkKeys(command, {"ack_timeout_ms", "arm_timeout_s", "mode_timeout_s"}, "command", error)) {
        return false;
    }
    if (!readInt(command, "ack_timeout_ms", cfg.ack_timeout_ms, error) || !readInt(command, "arm_timeout_s", cfg.arm_timeout_s, error) || !readInt(command, "mode_timeout_s", cfg.mode_timeout_s, error)) {
        return false;
    }

    const YAML::Node preflight = root["preflight"];
    if (!checkKeys(preflight, {"min_battery_percent", "max_tilt_deg", "max_vertical_speed_mps"}, "preflight", error)) {
        return false;
    }
    if (!readInt(preflight, "min_battery_percent", cfg.min_battery_percent, error) || !readDouble(preflight, "max_tilt_deg", cfg.max_tilt_deg, error) || !readDouble(preflight, "max_vertical_speed_mps", cfg.max_vertical_speed_mps, error)) {
        return false;
    }

    const YAML::Node takeoff = root["takeoff"];
    if (!checkKeys(takeoff, {"timeout_s", "height_tolerance_m", "height_stable_s", "climb_max_mps", "climb_accel_mps2"}, "takeoff", error)) {
        return false;
    }
    if (!readInt(takeoff, "timeout_s", cfg.takeoff_timeout_s, error) || !readDouble(takeoff, "height_tolerance_m", cfg.height_tolerance_m, error) || !readDouble(takeoff, "height_stable_s", cfg.height_stable_s, error) ||
        !readDouble(takeoff, "climb_max_mps", cfg.climb_max_mps, error) || !readDouble(takeoff, "climb_accel_mps2", cfg.climb_accel_mps2, error)) {
        return false;
    }

    const YAML::Node offboard = root["offboard"];
    if (!checkKeys(offboard, {"rate_hz", "prestream_s", "hover_altitude_tolerance_m"}, "offboard", error)) {
        return false;
    }
    if (!readInt(offboard, "rate_hz", cfg.offboard_rate_hz, error) || !readDouble(offboard, "prestream_s", cfg.offboard_prestream_s, error) || !readDouble(offboard, "hover_altitude_tolerance_m", cfg.hover_altitude_tolerance_m, error)) {
        return false;
    }

    const YAML::Node land = root["land"];
    if (!checkKeys(land, {"timeout_s"}, "land", error)) {
        return false;
    }
    if (!readInt(land, "timeout_s", cfg.land_timeout_s, error)) {
        return false;
    }

    return validateConfig(cfg, error);
}

// ============================================================================
//  日志
// ============================================================================

class Logger {
  public:
    bool open(std::string& error) {
        std::error_code ec;
        std::filesystem::create_directories("Log", ec);
        if (ec) {
            error = "创建 Log 目录失败: " + ec.message();
            return false;
        }

        const auto now = std::chrono::system_clock::now();
        const std::time_t t = std::chrono::system_clock::to_time_t(now);
        std::tm tm{};
#if defined(_WIN32)
        localtime_s(&tm, &t);
#else
        localtime_r(&t, &tm);
#endif
        char name[64] = {};
        std::strftime(name, sizeof(name), "Log/test_drone_%Y%m%d_%H%M%S.log", &tm);

        file_.open(name, std::ios::out | std::ios::trunc);
        if (!file_.is_open()) {
            error = std::string("打开日志文件失败: ") + name;
            return false;
        }
        return true;
    }

    void info(Phase phase, const std::string& message) {
        write("INFO", phase, message);
    }

    void warn(Phase phase, const std::string& message) {
        write("WARN", phase, message);
    }

    void error(Phase phase, const std::string& message) {
        write("ERROR", phase, message);
    }

  private:
    void write(const char* level, Phase phase, const std::string& message) {
        const auto now = std::chrono::system_clock::now();
        const std::time_t t = std::chrono::system_clock::to_time_t(now);
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
        std::tm tm{};
#if defined(_WIN32)
        localtime_s(&tm, &t);
#else
        localtime_r(&t, &tm);
#endif
        char clock[16] = {};
        std::strftime(clock, sizeof(clock), "%H:%M:%S", &tm);

        std::ostringstream line;
        line << "[" << clock << "." << std::setw(3) << std::setfill('0') << ms.count() << "][" << phaseName(phase) << "][" << level << "] " << message;
        const std::string text = line.str();
        std::printf("%s\n", text.c_str());
        std::fflush(stdout);
        if (file_.is_open()) {
            file_ << text << '\n';
            file_.flush();
        }
    }

    std::ofstream file_;
};

// ============================================================================
//  通用工具
// ============================================================================

struct TestContext {
    explicit TestContext(Communicator& communicator) : comm(communicator) {
    }
    TestDroneConfig cfg;
    Communicator& comm;
    Logger log;
    std::uint64_t reconnect_count = 0;
    double ground_range_m = 0.0;  // 起飞点静止时采样的下视测距基准（m）
    double home_x = 0.0;    // 解锁前的水平坐标 (local NED)
    double home_y = 0.0;
    double launch_x = 0.0;  // 离地前一刻的水平坐标: 返航/降落的目标点
    double launch_y = 0.0;
    bool launch_valid = false;
    bool airborne = false;
    // 【2026-12-11】--no-pos：不要求绝对水平位置（pos_horiz_abs）/VIO。
    // 若光流局部 x/y/vx/vy 可用，起飞/悬停/降落自动使用相对位置 PD 保持；
    // 局部位置不可用时才退化为水平零速度（会漂）。
    bool no_pos = false;
    // 台架测试：BAT1_CAPACITY/BAT1_N_CELLS 没配时 PX4 会报 remaining=0%，但电压正常。
    bool ignore_battery = false;
    // 由外部融合程序（test_drone_vio）提前打开同一条串口时置为 true。
    bool comm_already_started = false;
    // AR0234 使用相机内置硬件时钟，不依赖飞控 SYSTEM_TIME。
    bool skip_system_time_check = false;
};

std::string fixed(double value, int precision = 2) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(precision) << value;
    return os.str();
}

std::string modeText(const Communicator& comm) {
    std::ostringstream os;
    os << comm.getFlightModeNameCn() << " (0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << comm.getCustomMode() << ")";
    return os.str();
}

bool sleepInterruptible(int milliseconds) {
    const auto deadline = Clock::now() + std::chrono::milliseconds(milliseconds);
    while (Clock::now() < deadline) {
        if (interrupted()) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return !interrupted();
}

template <typename Predicate>
bool waitUntil(const std::chrono::milliseconds timeout, Predicate predicate) {
    const auto deadline = Clock::now() + timeout;
    while (Clock::now() < deadline) {
        if (interrupted()) {
            return false;
        }
        if (predicate()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kMainLoopPeriodMs));
    }
    return !interrupted() && predicate();
}

// 把 PX4 的 STATUSTEXT 转进本地日志。
// 解锁被拒时 COMMAND_ACK 只给一个 result=1（临时拒绝），真正原因（"Arming denied: ..."、
// failsafe、传感器告警）全在这条消息里；不解析它，日志上看不出任何线索。
void drainStatusText(TestContext& ctx, Phase phase) {
    uint8_t severity = 0;
    std::string text;
    while (ctx.comm.popStatusText(severity, text)) {
        if (severity <= MAV_SEVERITY_WARNING) {
            ctx.log.warn(phase, "PX4: " + text);
        } else {
            ctx.log.info(phase, "PX4: " + text);
        }
    }
}

bool linkAlive(TestContext& ctx, Phase phase, std::string& error) {
    drainStatusText(ctx, phase);
    if (!ctx.comm.isConnected()) {
        error = "飞控链路断开";
        return false;
    }
    const std::int64_t heartbeat_age = ctx.comm.lastHeartbeatAgeMs();
    if (heartbeat_age < 0 || heartbeat_age > ctx.cfg.heartbeat_max_age_ms) {
        error = "心跳超时: lastHeartbeatAgeMs=" + std::to_string(heartbeat_age);
        return false;
    }
    return true;
}

bool readAltitude(TestContext& ctx, double& altitude_m, double& climb_mps, std::string& error) {
    // 高度标准：使用光流模块下视测距上报的 MAVLink DISTANCE_SENSOR.current_distance。
    // 原始量单位 cm，communicate 接收时统一 cm→m；相对高度 = 当前下视距离 - 起飞点基准。
    // 垂直速度仍取 LOCAL_POSITION_NED.vz（EKF2 垂直速度），只用于阻尼/稳定判据。
    DistanceDown distance_down;
    if (!ctx.comm.getDistanceDown(distance_down, ctx.cfg.altitude_max_age_ms)) {
        error = "测距高度无效: DISTANCE_SENSOR.current_distance 未收到/已过期/为 0，distanceAgeMs=" + std::to_string(ctx.comm.distanceDownAgeMs());
        return false;
    }
    LocalPosition position;
    if (!ctx.comm.getLocalPosition(position, ctx.cfg.local_position_max_age_ms)) {
        error = "垂直速度不可用: localPositionAgeMs=" + std::to_string(ctx.comm.localPositionAgeMs());
        return false;
    }
    if (!std::isfinite(position.vz)) {
        error = "垂直速度出现 NaN/Inf";
        return false;
    }
    altitude_m = static_cast<double>(distance_down.range_m) - ctx.ground_range_m;
    climb_mps = -static_cast<double>(position.vz);
    return true;
}

double horizontalDistance(const LocalPosition& position, double anchor_x, double anchor_y) {
    const double dx = static_cast<double>(position.x) - anchor_x;
    const double dy = static_cast<double>(position.y) - anchor_y;
    return std::sqrt(dx * dx + dy * dy);
}

// --no-pos 悬停/降落把水平位置交给 PX4 原生位置环前，确认光流仍在参与 EKF 水平融合。
// 真机实测 ESTIMATOR_STATUS.flags=302 含 velocity_horiz(bit1)+pos_horiz_rel(bit3)；
// 光流丢失/被门控时 LOCAL_POSITION_NED 仍可能按惯性外推继续刷新，单看消息新鲜度和
// x/y 有限性发现不了，必须额外看这两个有效位，失效就中止并切 ALTCTL 交遥控器。
bool horizontalRelativePositionValid(TestContext& ctx, std::string& error) {
    EstimatorStatus estimator;
    if (!ctx.comm.getEstimatorStatus(estimator, ctx.cfg.estimator_max_age_ms)) {
        error = "EKF 状态不新鲜: estimatorStatusAgeMs=" + std::to_string(ctx.comm.estimatorStatusAgeMs());
        return false;
    }
    constexpr uint16_t kRequired = static_cast<uint16_t>(kEstimatorVelocityHoriz | kEstimatorPosHorizRel);
    if ((estimator.flags & kRequired) != kRequired) {
        error = "PX4 水平相对位置无效（光流未参与融合或 EKF 故障）: flags=" + std::to_string(estimator.flags) + "（需要 velocity_horiz+pos_horiz_rel）";
        return false;
    }
    return true;
}

// 光流相对定位保持：只使用 EKF 局部 x/y/vx/vy，输出 PX4 OFFBOARD 水平速度指令。
void computeFlowHoldVelocity(const LocalPosition& position, double anchor_x, double anchor_y, double max_speed, float& vx_out, float& vy_out) {
    const double dx = static_cast<double>(position.x) - anchor_x;
    const double dy = static_cast<double>(position.y) - anchor_y;
    const double vx = -kReturnKp * dx - kFlowHoldKd * static_cast<double>(position.vx);
    const double vy = -kReturnKp * dy - kFlowHoldKd * static_cast<double>(position.vy);
    vx_out = static_cast<float>(std::clamp(vx, -max_speed, max_speed));
    vy_out = static_cast<float>(std::clamp(vy, -max_speed, max_speed));
}

// ============================================================================
//  wait_link
// ============================================================================

bool waitLink(TestContext& ctx) {
    if (!ctx.comm_already_started) {
        const std::string path = findConfigFile("config/driver.yaml");
        CommConfig comm_cfg;
        if (!loadCommConfig(path, comm_cfg)) {
            ctx.log.error(Phase::kWaitLink, "通信配置加载失败: " + path);
            return false;
        }

        ctx.comm.setSystemId(2);
        ctx.comm.setComponentId(1);
        if (!ctx.comm.start(comm_cfg)) {
            ctx.log.error(Phase::kWaitLink, "串口打开失败: device=" + comm_cfg.device + " baud=" + std::to_string(comm_cfg.baudrate));
            return false;
        }

        ctx.log.info(Phase::kWaitLink, "串口已打开: device=" + comm_cfg.device + " baud=" + std::to_string(comm_cfg.baudrate));
    } else {
        ctx.log.info(Phase::kWaitLink, "复用已打开的飞控串口（与 VIO 共用同一 Communicator），复核遥测就绪…");
    }
    const auto start = Clock::now();
    auto next_log = start;
    bool requested_streams = false;

    while (Clock::now() - start < std::chrono::seconds(ctx.cfg.link_timeout_s)) {
        if (interrupted()) {
            ctx.log.warn(Phase::kWaitLink, "等待链路时收到中断");
            return false;
        }

        const bool connected = ctx.comm.isConnected();
        const bool locked = ctx.comm.targetLocked();
        const bool px4 = ctx.comm.getAutopilot() == MAV_AUTOPILOT_PX4;
        const std::int64_t heartbeat_age = ctx.comm.lastHeartbeatAgeMs();
        const std::int64_t attitude_age = ctx.comm.attitudeAgeMs();
        const std::int64_t local_age = ctx.comm.localPositionAgeMs();
        const std::int64_t distance_age = ctx.comm.distanceDownAgeMs();
        const std::int64_t system_age = ctx.comm.systemTimeAgeMs();
        const bool battery_seen = ctx.comm.getCountBattery() > 0;
        DistanceDown distance_down;
        const bool distance_down_ok = ctx.comm.getDistanceDown(distance_down, ctx.cfg.altitude_max_age_ms);

        // --no-pos 或使用相机内置 IMU 时不强制要求 SYSTEM_TIME。
        const bool system_ok = (ctx.no_pos || ctx.skip_system_time_check) ? true : (system_age >= 0 && system_age <= ctx.cfg.system_time_max_age_ms);
        const bool ready = connected && locked && px4 && heartbeat_age >= 0 && heartbeat_age <= ctx.cfg.heartbeat_max_age_ms && attitude_age >= 0 && attitude_age <= ctx.cfg.attitude_max_age_ms && local_age >= 0 && local_age <= ctx.cfg.local_position_max_age_ms && distance_down_ok && system_ok && battery_seen;
        if (ready) {
            ctx.reconnect_count = ctx.comm.reconnectCount();
            ctx.log.info(Phase::kWaitLink, "链路就绪: autopilot=" + std::string(ctx.comm.getAutopilotNameCn()) + " mode=" + modeText(ctx.comm));
            return true;
        }

        if (locked && !px4 && ctx.comm.getAutopilot() != 0) {
            ctx.log.error(Phase::kWaitLink, "固件不是 PX4: autopilot=" + std::string(ctx.comm.getAutopilotNameCn()));
            return false;
        }

        if (!requested_streams && Clock::now() - start > std::chrono::seconds(2) && (attitude_age < 0 || local_age < 0 || system_age < 0 || !distance_down_ok)) {
            ctx.comm.requestDefaultStreams();
            requested_streams = true;
            ctx.log.warn(Phase::kWaitLink, "遥测流未齐，已重新请求默认消息流");
        }

        if (Clock::now() >= next_log) {
            drainStatusText(ctx, Phase::kWaitLink);  // PX4 上电后的自检/传感器告警都在这里
            ctx.log.info(Phase::kWaitLink, "等待中: connected=" + std::to_string(connected) + " locked=" + std::to_string(locked) + " autopilot=" + std::string(ctx.comm.getAutopilotNameCn()) + " heartbeatAgeMs=" + std::to_string(heartbeat_age) + " attitudeAgeMs=" + std::to_string(attitude_age) +
                                               " localAgeMs=" + std::to_string(local_age) + " distanceAgeMs=" + std::to_string(distance_age) +
                                               " distanceDown=" + (distance_down_ok ? fixed(distance_down.range_m, 3) + "m" : "invalid") + " systemAgeMs=" + std::to_string(system_age) + " batterySeen=" + std::to_string(battery_seen));
            next_log += std::chrono::milliseconds(kStatusPeriodMs);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(kMainLoopPeriodMs));
    }

    ctx.log.error(Phase::kWaitLink, "链路超时: connected=" + std::to_string(ctx.comm.isConnected()) + " locked=" + std::to_string(ctx.comm.targetLocked()) + " autopilot=" + std::string(ctx.comm.getAutopilotNameCn()) + " heartbeatAgeMs=" + std::to_string(ctx.comm.lastHeartbeatAgeMs()) +
                                        " attitudeAgeMs=" + std::to_string(ctx.comm.attitudeAgeMs()) + " localAgeMs=" + std::to_string(ctx.comm.localPositionAgeMs()) + " distanceAgeMs=" + std::to_string(ctx.comm.distanceDownAgeMs()) +
                                        " systemAgeMs=" + std::to_string(ctx.comm.systemTimeAgeMs()) + " batteryCount=" + std::to_string(ctx.comm.getCountBattery()));
    return false;
}

// ============================================================================
//  preflight
// ============================================================================

constexpr std::size_t kPreflightCheckCount = 19;

struct CheckItem {
    const char* name = "";
    int ok = 0;  // 0 = 失败，1 = 成功
    std::string reason;
};

using PreflightChecks = std::array<CheckItem, kPreflightCheckCount>;

void setCheck(PreflightChecks& checks, std::size_t index, const char* name, bool ok, std::string reason) {
    checks[index] = CheckItem{name, ok ? 1 : 0, ok ? std::string{} : std::move(reason)};
}

bool runPreflight(TestContext& ctx) {
    Attitude attitude;
    LocalPosition position;
    Battery battery;
    SystemTime system_time;

    const bool attitude_ok = ctx.comm.getAttitude(attitude, ctx.cfg.attitude_max_age_ms);
    const bool position_ok = ctx.comm.getLocalPosition(position, ctx.cfg.local_position_max_age_ms);
    DistanceDown distance_down;
    const bool distance_down_ok = ctx.comm.getDistanceDown(distance_down, ctx.cfg.altitude_max_age_ms);
    const bool system_time_ok = ctx.comm.getSystemTime(system_time, ctx.cfg.system_time_max_age_ms);
    const bool battery_ok = ctx.comm.getCountBattery() > 0;
    ctx.comm.getBattery(battery);

    const bool quat_finite = std::isfinite(attitude.q[0]) && std::isfinite(attitude.q[1]) && std::isfinite(attitude.q[2]) && std::isfinite(attitude.q[3]);
    const double quat_norm = quat_finite ? std::sqrt(attitude.q[0] * attitude.q[0] + attitude.q[1] * attitude.q[1] + attitude.q[2] * attitude.q[2] + attitude.q[3] * attitude.q[3]) : 0.0;
    const bool attitude_finite = attitude_ok && std::isfinite(attitude.roll) && std::isfinite(attitude.pitch) && std::isfinite(attitude.yaw) && quat_finite && std::fabs(quat_norm - 1.0) <= kQuatNormTolerance;
    const bool attitude_level = attitude_ok && std::fabs(static_cast<double>(attitude.roll)) * kRadToDeg <= ctx.cfg.max_tilt_deg && std::fabs(static_cast<double>(attitude.pitch)) * kRadToDeg <= ctx.cfg.max_tilt_deg;

    const bool position_finite = position_ok && std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z) && std::isfinite(position.vx) && std::isfinite(position.vy) && std::isfinite(position.vz);
    const bool vertical_speed_ok = position_ok && std::fabs(static_cast<double>(position.vz)) <= ctx.cfg.max_vertical_speed_mps;

    // 【2026-12-11】位置"有效性"：LOCAL_POSITION_NED 只给数值不给可信度，必须看 EKF 的
    // ESTIMATOR_STATUS.flags。EKF 没融合到水平位置时，位置消息照样 20~50 Hz 更新、
    // 数值平滑、方差极小（仿真里 GROUND_REF 甚至锁出 stddev=0.001 m 的假高度），
    // 只查"新鲜 + 无 NaN"的旧判据放得住，最后靠 PX4 拒解锁兜底，报错点又远又难查。
    EstimatorStatus estimator;
    bool estimator_ok = ctx.comm.getEstimatorStatus(estimator, ctx.cfg.estimator_max_age_ms);
    // 【2026-12-11】真机上电后 ESTIMATOR_STATUS 的第一帧可能 attitude=0（实测 flags=302），
    // 一两秒后自己就变正常。无位置模式给它最多 10 s，别在第一帧上直接判死。
    if (ctx.no_pos && (!estimator_ok || (estimator.flags & kEstimatorAttitude) == 0)) {
        const auto ekf_deadline = Clock::now() + std::chrono::seconds(10);
        while (Clock::now() < ekf_deadline && !interrupted()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            estimator_ok = ctx.comm.getEstimatorStatus(estimator, ctx.cfg.estimator_max_age_ms);
            if (estimator_ok && (estimator.flags & kEstimatorAttitude) != 0) {
                ctx.log.info(Phase::kPreflight, "EKF attitude 标志已就绪: flags=" + std::to_string(estimator.flags));
                break;
            }
            ctx.log.info(Phase::kPreflight, "等待 EKF attitude 标志: flags=" + std::to_string(estimator.flags) + " ageMs=" + std::to_string(ctx.comm.estimatorStatusAgeMs()));
        }
    }
    // 【2026-12-11】--no-pos：不要求水平/垂直绝对位置；正常模式严格要求 pos_horiz_abs + pos_vert_abs。
    constexpr uint16_t kRequiredPosFlags = kEstimatorPosHorizAbs | kEstimatorPosVertAbs;
    constexpr uint16_t kFullEstimatorFlags = kEstimatorAttitude | kRequiredPosFlags;
    const uint16_t required_estimator_flags = ctx.no_pos ? static_cast<uint16_t>(kEstimatorAttitude) : kFullEstimatorFlags;
    bool estimator_converged = estimator_ok && (estimator.flags & required_estimator_flags) == required_estimator_flags;
    // 真机实测：这台飞控上电后 ESTIMATOR_STATUS 长期报 flags=302（无 VIO）或 flags=830（VIO 已融合，
    // pos_horiz_abs + pos_vert_abs + pred_pos_horiz_abs 全置位），bit0(attitude) 一直不置位，
    // 但 ATTITUDE 遥测连续正常、PX4 也能正常进 POSCTL/OFFBOARD。
    // 因此当所需位置位均已就绪且 ATTITUDE 遥测有限正常时，仅对缺失 bit0 打告警，不拦死；
    // 姿态有限性/水平度仍由第 12、13 项把关，PX4 侧也会在解锁时做最终姿态检查。
    const bool required_pos_ok = ctx.no_pos || (estimator.flags & kRequiredPosFlags) == kRequiredPosFlags;
    const bool attitude_flag_fallback = estimator_ok && required_pos_ok && attitude_finite && (estimator.flags & kEstimatorAttitude) == 0;
    if (attitude_flag_fallback) {
        ctx.log.warn(Phase::kPreflight, "EKF 未报 attitude 位（flags=" + std::to_string(estimator.flags) + "），但位置标志与 ATTITUDE 遥测正常；按通过处理");
        estimator_converged = true;
    }
    GlobalPosition global_pos;
    const bool global_ok = ctx.comm.getGlobalPosition(global_pos, ctx.cfg.estimator_max_age_ms);
    const bool global_valid = global_ok && global_pos.valid();

    // 全局位置只在"当前模式需要它"时才是硬条件——这是照着 PX4 自己的模式要求表来的
    // （ModeUtil/mode_requirements.cpp，多旋翼）：AUTO_MISSION / AUTO_LOITER / AUTO_RTL
    // 挂 mode_req_global_position；POSCTL / ALTCTL / OFFBOARD 不挂，POSCTL 只要求
    // "遥控在线 + 局部位置"。
    // 为什么不能一律要求：真机室内 VIO-only 时，带遥控在 POSCTL 下手动解锁是合法的，
    // 硬要求 GLOBAL_POSITION_INT 会把这种正常流程挡在门外。
    const std::uint32_t mode = ctx.comm.getCustomMode();
    const bool mode_requires_global = mode == px4_mode::AUTO_MISSION || mode == px4_mode::AUTO_LOITER || mode == px4_mode::AUTO_RTL;
    // 无位置模式连"当前模式需要全局位置"也不判——模式本身已经交给操作员。
    const bool position_valid = estimator_converged && (ctx.no_pos || !mode_requires_global || global_valid);

    const bool mode_safe = mode != 0 && mode != px4_mode::OFFBOARD && mode != px4_mode::AUTO_TAKEOFF && mode != px4_mode::AUTO_LAND && mode != px4_mode::AUTO_MISSION && mode != px4_mode::AUTO_RTL;
    // 【2026-12-11】模式不再作为硬判据：由操作员决定，程序只提示。
    // POSCTL / AUTO_LOITER 在没有局部/全局位置时会在 arm 阶段被 PX4 拒，那时日志里带着 PX4 的 text，足够定位。
    if (ctx.no_pos && mode != px4_mode::ALTCTL) {
        ctx.log.warn(Phase::kPreflight, "当前模式不是 ALTCTL（" + modeText(ctx.comm) + "）：无位置模式下 POSCTL/自动模式会被 PX4 拒解锁，建议拨到高度模式");
    }

    PreflightChecks checks{};
    setCheck(checks, 0, "link_connected", ctx.comm.isConnected(), "isConnected=0");
    setCheck(checks, 1, "target_locked", ctx.comm.targetLocked(), "targetLocked=0");
    setCheck(checks, 2, "autopilot_px4", ctx.comm.getAutopilot() == MAV_AUTOPILOT_PX4, "autopilot=" + std::string(ctx.comm.getAutopilotNameCn()));
    setCheck(checks, 3, "heartbeat_fresh", ctx.comm.lastHeartbeatAgeMs() >= 0 && ctx.comm.lastHeartbeatAgeMs() <= ctx.cfg.heartbeat_max_age_ms, "lastHeartbeatAgeMs=" + std::to_string(ctx.comm.lastHeartbeatAgeMs()));
    setCheck(checks, 4, "attitude_fresh", attitude_ok, "attitudeAgeMs=" + std::to_string(ctx.comm.attitudeAgeMs()));
    setCheck(checks, 5, "local_position_fresh", position_ok, "localPositionAgeMs=" + std::to_string(ctx.comm.localPositionAgeMs()));
    setCheck(checks, 6, "system_time_fresh", ctx.no_pos || ctx.skip_system_time_check || system_time_ok, "systemTimeAgeMs=" + std::to_string(ctx.comm.systemTimeAgeMs()));
    setCheck(checks, 7, "not_armed", !ctx.comm.isArmed(), "isArmed=1");
    setCheck(checks, 8, "mode_safe", mode_safe, "mode=" + modeText(ctx.comm));
    setCheck(checks, 9, "battery_received", battery_ok, "batteryCount=" + std::to_string(ctx.comm.getCountBattery()));
    setCheck(checks, 10, "battery_voltage_valid", battery_ok && std::isfinite(battery.voltage) && battery.voltage > 0.0F, "voltage=" + fixed(battery.voltage));
    const bool battery_level_pass = battery_ok && (ctx.ignore_battery || battery.remaining >= ctx.cfg.min_battery_percent);
    setCheck(checks, 11, "battery_level_ok", battery_level_pass, "remaining=" + std::to_string(static_cast<int>(battery.remaining)) + "% < " + std::to_string(ctx.cfg.min_battery_percent) + "% voltage=" + fixed(battery.voltage) + "V（百分比为 0 但电压正常时，多半是 BAT1_CAPACITY/BAT1_N_CELLS 没配；台架可加 --ignore-battery）");
    setCheck(checks, 12, "attitude_finite", attitude_finite, "attitude 含 NaN/Inf 或四元数模长异常");
    setCheck(checks, 13, "attitude_level", attitude_level, "roll=" + fixed(static_cast<double>(attitude.roll) * kRadToDeg) + "deg pitch=" + fixed(static_cast<double>(attitude.pitch) * kRadToDeg) + "deg");
    setCheck(checks, 14, "local_position_finite", position_finite, "位置或速度含 NaN/Inf");
    setCheck(checks, 15, "vertical_speed_small", vertical_speed_ok, "vz=" + fixed(static_cast<double>(position.vz)));
    setCheck(checks, 16, "reconnect_stable", ctx.reconnect_count == ctx.comm.reconnectCount(), "reconnectCount=" + std::to_string(ctx.comm.reconnectCount()));
    {
        // 缺哪一项就点名，省得再回头去猜"为什么 PX4 拒绝解锁"。
        std::string reason;
        if (!estimator_ok) {
            reason = "estimatorStatusAgeMs=" + std::to_string(ctx.comm.estimatorStatusAgeMs());
        } else if (!estimator_converged) {
            reason = "EKF flags=" + std::to_string(estimator.flags);
            if ((estimator.flags & kEstimatorAttitude) == 0) reason += " 缺 attitude";
            if (!ctx.no_pos && (estimator.flags & kEstimatorPosHorizAbs) == 0) reason += " 缺 pos_horiz_abs";
            if (!ctx.no_pos && (estimator.flags & kEstimatorPosVertAbs) == 0) reason += " 缺 pos_vert_abs";
        } else if (mode_requires_global && !global_ok) {
            reason = "当前模式需要全局位置，但 GLOBAL_POSITION_INT 未收到（PX4 会拒解锁；或先用 MAV_CMD_SET_GPS_GLOBAL_ORIGIN 设原点）";
        } else if (mode_requires_global && !global_valid) {
            reason = "当前模式需要全局位置，但 lat/lon 为 0: lat=" + std::to_string(global_pos.lat) + " lon=" + std::to_string(global_pos.lon);
        }
        setCheck(checks, 17, "position_valid", position_valid, reason);
    }
    setCheck(checks, 18, "distance_down_valid", distance_down_ok,
             "DISTANCE_SENSOR.current_distance 未收到/已过期/为 0: distanceAgeMs=" + std::to_string(ctx.comm.distanceDownAgeMs()));

    const bool pass = std::all_of(checks.begin(), checks.end(), [](const CheckItem& item) { return item.ok == 1; });
    if (estimator_converged && !global_valid && !mode_requires_global) {
        // 不拦，但要提示：这种组合在真机上有遥控 + COM_ARM_WO_GPS=1 才能解锁，
        // 仿真里没有遥控，POSCTL 会因缺"手动控制"被 PX4 拒。
        ctx.log.warn(Phase::kPreflight, "PX4 无全局位置，当前模式不要求；解锁还需遥控在线且 COM_ARM_WO_GPS=1");
    }
    if (ctx.no_pos) {
        ctx.log.warn(Phase::kPreflight, "无位置模式：不要求绝对水平位置/VIO、不强制飞行模式。光流局部 x/y 可用时悬停和降落会自动水平保持；不可用时退化为零速度会漂");
        if (!system_time_ok) {
            ctx.log.warn(Phase::kPreflight, "systemTimeAgeMs=" + std::to_string(ctx.comm.systemTimeAgeMs()) + "（无位置模式不拦，只影响 VIO 时间同步）");
        }
    }
    for (const auto& item : checks) {
        if (item.ok == 0) {
            ctx.log.error(Phase::kPreflight, std::string(item.name) + ": " + item.reason);
        }
    }

    if (pass) {
        ctx.log.info(Phase::kPreflight, "自检通过 19/19");
    } else {
        ctx.log.error(Phase::kPreflight, "自检失败，禁止解锁");
    }
    return pass;
}

// ============================================================================
//  地面参考与高度
// ============================================================================

bool captureGroundReference(TestContext& ctx) {
    // 起飞前先确认 EKF 位置标志可信，再对光流下视测距 current_distance（cm→m）连续采样，
    // 记录起飞点的测距基准。此后所有相对高度都用 当前下视距离 - 该基准。
    {
        EstimatorStatus estimator;
        constexpr uint16_t kRequiredPos = kEstimatorPosHorizAbs | kEstimatorPosVertAbs;
        constexpr uint16_t kFull = kEstimatorAttitude | kRequiredPos;
        const uint16_t required = ctx.no_pos ? static_cast<uint16_t>(kEstimatorAttitude) : kFull;
        if (!ctx.comm.getEstimatorStatus(estimator, ctx.cfg.estimator_max_age_ms)) {
            ctx.log.error(Phase::kGroundReference, "拒绝锁定地面参考: EKF 标志未就绪 estimatorStatusAgeMs=" + std::to_string(ctx.comm.estimatorStatusAgeMs()));
            return false;
        }
        if ((estimator.flags & required) != required) {
            Attitude att;
            const bool att_ok = ctx.comm.getAttitude(att, ctx.cfg.attitude_max_age_ms);
            const bool pos_ok = ctx.no_pos || (estimator.flags & kRequiredPos) == kRequiredPos;
            // 这台飞控 attitude 位长期不置位（见 runPreflight 说明）；所需位置位已收敛且 ATTITUDE 正常时放行。
            if (pos_ok && att_ok && (estimator.flags & kEstimatorAttitude) == 0) {
                ctx.log.warn(Phase::kGroundReference, "EKF 未报 attitude 位（flags=" + std::to_string(estimator.flags) + "），位置标志与 ATTITUDE 正常，继续锁地面参考");
            } else {
                ctx.log.error(Phase::kGroundReference, "拒绝锁定地面参考: EKF 未收敛 flags=" + std::to_string(estimator.flags) + "（要求 " + std::to_string(static_cast<int>(required)) + "）");
                return false;
            }
        }
        const std::uint32_t mode = ctx.comm.getCustomMode();
        const bool mode_requires_global = mode == px4_mode::AUTO_MISSION || mode == px4_mode::AUTO_LOITER || mode == px4_mode::AUTO_RTL;
        GlobalPosition global_pos;
        if (mode_requires_global && !(ctx.comm.getGlobalPosition(global_pos, ctx.cfg.estimator_max_age_ms) && global_pos.valid())) {
            ctx.log.error(Phase::kGroundReference, "拒绝锁定地面参考: 当前模式需要全局位置，而 PX4 没有（这种状态下解锁也会被拒）");
            return false;
        }
    }

    double sum = 0.0;
    double sum_sq = 0.0;
    double sum_x = 0.0;
    double sum_y = 0.0;
    int count = 0;

    for (int i = 0; i < kGroundReferenceSamples; ++i) {
        if (interrupted()) {
            ctx.log.warn(Phase::kGroundReference, "采集地面参考时收到中断");
            return false;
        }
        LocalPosition position;
        DistanceDown distance_down;
        if (!ctx.comm.getDistanceDown(distance_down, ctx.cfg.altitude_max_age_ms)) {
            ctx.log.error(Phase::kGroundReference, "测距高度基准读取失败: DISTANCE_SENSOR.current_distance 无效 distanceAgeMs=" + std::to_string(ctx.comm.distanceDownAgeMs()));
            return false;
        }
        if (!ctx.comm.getLocalPosition(position, ctx.cfg.local_position_max_age_ms) || !std::isfinite(position.x) || !std::isfinite(position.y)) {
            ctx.log.error(Phase::kGroundReference, "地面参考水平位置读取失败: localPositionAgeMs=" + std::to_string(ctx.comm.localPositionAgeMs()));
            return false;
        }
        sum += static_cast<double>(distance_down.range_m);
        sum_sq += static_cast<double>(distance_down.range_m) * static_cast<double>(distance_down.range_m);
        sum_x += static_cast<double>(position.x);
        sum_y += static_cast<double>(position.y);
        ++count;
        if (!sleepInterruptible(kGroundReferenceIntervalMs)) {
            ctx.log.warn(Phase::kGroundReference, "采集地面参考时收到中断");
            return false;
        }
    }

    if (count != kGroundReferenceSamples) {
        ctx.log.error(Phase::kGroundReference, "地面参考样本不足: " + std::to_string(count));
        return false;
    }
    const double mean = sum / static_cast<double>(count);
    const double variance = std::max(0.0, sum_sq / static_cast<double>(count) - mean * mean);
    const double stddev = std::sqrt(variance);
    if (stddev > kMaxGroundReferenceStddevM) {
        ctx.log.error(Phase::kGroundReference, "地面参考抖动过大: stddev=" + fixed(stddev, 3) + "m");
        return false;
    }

    // 起飞高度可行性校验：配置校验上限是静态的 3.0 m（相对高度），真正能拿到的
    // 最大相对高度 = 通信层测距接受上限 - 地面基准（传感器安装高度）。两者不一致时
    // 会在爬升/悬停到上限以上后失去高度反馈，这里在地面就把问题提前暴露。
    const double required_range_m = static_cast<double>(ctx.cfg.takeoff_altitude_m) + mean + kDownRangeFeasibilityMarginM;
    if (required_range_m > static_cast<double>(Communicator::kDownRangeMaxM)) {
        ctx.log.error(Phase::kGroundReference, "起飞高度超出下视测距可用上限: takeoff_altitude_m=" + fixed(ctx.cfg.takeoff_altitude_m) + "m + ground_range=" + fixed(mean, 3) + "m + 裕量=" + fixed(kDownRangeFeasibilityMarginM, 3) +
                                                   "m > 测距上限=" + fixed(static_cast<double>(Communicator::kDownRangeMaxM), 2) + "m；请降低 takeoff_altitude_m");
        return false;
    }

    ctx.ground_range_m = mean;
    ctx.home_x = sum_x / static_cast<double>(count);
    ctx.home_y = sum_y / static_cast<double>(count);
    ctx.log.info(Phase::kGroundReference, "地面参考已锁定: current_distance=" + fixed(ctx.ground_range_m, 3) + "m stddev=" + fixed(stddev, 3) + "m 起点=(" + fixed(ctx.home_x, 2) + ", " + fixed(ctx.home_y, 2) + ")");
    ctx.log.info(Phase::kGroundReference, "起飞高度可用: 目标=" + fixed(ctx.cfg.takeoff_altitude_m) + "m + 基准=" + fixed(mean, 3) + "m ≤ 测距上限=" + fixed(static_cast<double>(Communicator::kDownRangeMaxM), 2) + "m");
    return true;
}

bool waitAltitude(TestContext& ctx, double target_altitude_m, int timeout_s) {
    const auto deadline = Clock::now() + std::chrono::seconds(timeout_s);
    auto next_log = Clock::now();
    std::optional<Clock::time_point> stable_since;

    while (Clock::now() < deadline) {
        if (interrupted()) {
            ctx.log.warn(Phase::kClimb, "爬升时收到中断");
            return false;
        }
        std::string link_error;
        if (!linkAlive(ctx, Phase::kClimb, link_error)) {
            ctx.log.error(Phase::kClimb, link_error);
            return false;
        }
        if (!ctx.comm.isArmed()) {
            ctx.log.error(Phase::kClimb, "爬升过程中检测到已解除武装");
            return false;
        }

        double altitude_m = 0.0;
        double climb_mps = 0.0;
        std::string height_error;
        const bool height_ok = readAltitude(ctx, altitude_m, climb_mps, height_error);
        const std::uint32_t mode = ctx.comm.getCustomMode();

        if (height_ok && mode != px4_mode::AUTO_TAKEOFF && mode != px4_mode::AUTO_LOITER) {
            ctx.log.error(Phase::kClimb, "爬升模式异常: mode=" + modeText(ctx.comm));
            return false;
        }

        const bool near_target = height_ok && altitude_m >= target_altitude_m - ctx.cfg.height_tolerance_m && std::fabs(climb_mps) <= ctx.cfg.max_vertical_speed_mps;
        if (near_target) {
            if (!stable_since) {
                stable_since = Clock::now();
            }
            if (Clock::now() - *stable_since >= std::chrono::duration<double>(ctx.cfg.height_stable_s)) {
                ctx.log.info(Phase::kClimb, "到达目标高度: alt=" + fixed(altitude_m) + "m vz=" + fixed(climb_mps) + "m/s mode=" + modeText(ctx.comm));
                return true;
            }
        } else {
            stable_since.reset();
        }

        if (Clock::now() >= next_log) {
            if (height_ok) {
                ctx.log.info(Phase::kClimb, "alt=" + fixed(altitude_m) + "m vz=" + fixed(climb_mps) + "m/s mode=" + modeText(ctx.comm));
            } else {
                ctx.log.warn(Phase::kClimb, height_error);
            }
            next_log += std::chrono::milliseconds(kStatusPeriodMs);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(kMainLoopPeriodMs));
    }

    ctx.log.error(Phase::kClimb, "爬升超时: target=" + fixed(target_altitude_m) + "m timeout=" + std::to_string(timeout_s) + "s");
    return false;
}

// ============================================================================
//  arm / mode / takeoff
// ============================================================================

bool arm(TestContext& ctx) {
    drainStatusText(ctx, Phase::kArm);  // 丢掉上电以来的旧文本，只看这次解锁相关的
    std::uint8_t ack = 0;
    if (!ctx.comm.sendArm(true, ctx.cfg.ack_timeout_ms, &ack)) {
        ctx.log.error(Phase::kArm, "解锁未收到 ACK: mode=" + modeText(ctx.comm));
        return false;
    }
    if (ack != MAV_RESULT_ACCEPTED) {
        // PX4 的拒因是紧跟在 ACK 后面的 STATUSTEXT（"Arming denied: ..."），
        // ACK 先到、文本后到，等一小会儿再取。
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        drainStatusText(ctx, Phase::kArm);
        ctx.log.error(Phase::kArm, "解锁被拒绝: result=" + std::to_string(static_cast<int>(ack)) + " text=" + std::string(ctx.comm.getLastAck()) + " mode=" + modeText(ctx.comm));
        return false;
    }
    if (!waitUntil(std::chrono::seconds(ctx.cfg.arm_timeout_s), [&ctx] { return ctx.comm.isArmed(); })) {
        ctx.log.error(Phase::kArm, "ACK 已接受但未进入解锁状态: armed=" + std::to_string(ctx.comm.isArmed()) + " mode=" + modeText(ctx.comm));
        return false;
    }

    ctx.log.info(Phase::kArm, "已解锁: mode=" + modeText(ctx.comm));
    return true;
}

bool switchMode(TestContext& ctx, std::uint32_t custom_mode, const char* name, Phase phase) {
    std::uint8_t ack = 0;
    ctx.log.info(phase, std::string("请求切换模式: ") + name);
    if (!ctx.comm.sendSetMode(custom_mode, ctx.cfg.ack_timeout_ms, &ack)) {
        ctx.log.error(phase, std::string("切换 ") + name + " 未收到 ACK: mode=" + modeText(ctx.comm));
        return false;
    }
    if (ack != MAV_RESULT_ACCEPTED) {
        ctx.log.error(phase, std::string("切换 ") + name + " 被拒绝: result=" + std::to_string(static_cast<int>(ack)) + " text=" + std::string(ctx.comm.getLastAck()) + " mode=" + modeText(ctx.comm));
        return false;
    }
    if (!waitUntil(std::chrono::seconds(ctx.cfg.mode_timeout_s), [&ctx, custom_mode] { return ctx.comm.getCustomMode() == custom_mode; })) {
        ctx.log.error(phase, std::string("模式未生效: 期望=") + name + " 当前=" + modeText(ctx.comm));
        return false;
    }

    ctx.log.info(phase, std::string("模式已切换: ") + name);
    return true;
}

bool takeoff(TestContext& ctx) {
    ctx.log.info(Phase::kTakeoffMode, "爬升由 PX4 闭环执行: 要 0.4 m/s 需在 QGC 设 MPC_TKO_SPEED=0.4、MPC_ACC_UP_MAX=0.4");
    if (!switchMode(ctx, px4_mode::AUTO_TAKEOFF, "AUTO_TAKEOFF", Phase::kTakeoffMode)) {
        return false;
    }

    std::uint8_t ack = 0;
    if (!ctx.comm.sendTakeoff(ctx.cfg.takeoff_altitude_m, ctx.cfg.ack_timeout_ms, &ack)) {
        ctx.log.error(Phase::kTakeoffCommand, "NAV_TAKEOFF 未收到 ACK: mode=" + modeText(ctx.comm));
        return false;
    }
    if (ack != MAV_RESULT_ACCEPTED) {
        ctx.log.error(Phase::kTakeoffCommand, "NAV_TAKEOFF 被拒绝: result=" + std::to_string(static_cast<int>(ack)) + " text=" + std::string(ctx.comm.getLastAck()) + " mode=" + modeText(ctx.comm));
        return false;
    }

    ctx.airborne = true;
    ctx.log.info(Phase::kTakeoffCommand, "起飞命令已接受: target=" + fixed(ctx.cfg.takeoff_altitude_m) + "m");
    return true;
}

// ============================================================================
//  OFFBOARD 零速度推流
// ============================================================================

class OffboardStreamer {
  public:
    OffboardStreamer(Communicator& comm, int rate_hz) : comm_(comm), period_us_(1000000 / rate_hz) {
    }

    ~OffboardStreamer() {
        stop();
    }

    OffboardStreamer(const OffboardStreamer&) = delete;
    OffboardStreamer& operator=(const OffboardStreamer&) = delete;

    bool start(std::string& error) {
        if (running_.load()) {
            return true;
        }
        if (period_us_.count() <= 0) {
            error = "OFFBOARD 频率非法";
            return false;
        }
        running_.store(true);
        thread_ = std::thread(&OffboardStreamer::run, this);
        return true;
    }

    void stop() {
        running_.store(false);
        if (thread_.joinable()) {
            thread_.join();
        }
    }

    // NED 速度指令；vz < 0 表示上升。
    void setVelocity(float vx, float vy, float vz) {
        vx_.store(vx);
        vy_.store(vy);
        vz_.store(vz);
        mode_.store(kModeVelocity);
    }

    // NED 位置指令 (local 系, z 向下), 用于定点悬停: 纯速度悬停会随时间漂移。
    void setPosition(float x, float y, float z) {
        px_.store(x);
        py_.store(y);
        pz_.store(z);
        mode_.store(kModePosition);
    }

    // 逐轴混合指令：水平位置 (x/y) 交 PX4 原生位置环，垂直速度 vz（NED，负=上升）仍由
    // 程序侧下视测距闭环控制；z 位置/水平速度在通信层按 type_mask 忽略。
    void setPositionXYVelocityZ(float x, float y, float vz) {
        px_.store(x);
        py_.store(y);
        vz_.store(vz);
        mode_.store(kModePositionXYVelocityZ);
    }

    std::uint64_t sent() const {
        return sent_.load();
    }

    std::uint64_t failed() const {
        return failed_.load();
    }

    bool running() const {
        return running_.load();
    }

  private:
    void run() {
        auto next = Clock::now();
        while (running_.load()) {
            GuidanceCmd cmd;
            const int mode = mode_.load();
            if (mode == kModePosition) {
                cmd.mode = GuidanceMode::POSITION;
                cmd.x = px_.load();
                cmd.y = py_.load();
                cmd.z = pz_.load();
            } else if (mode == kModePositionXYVelocityZ) {
                cmd.mode = GuidanceMode::POSITION_XY_VELOCITY_Z;
                cmd.x = px_.load();
                cmd.y = py_.load();
                cmd.vz = vz_.load();
            } else {
                cmd.mode = GuidanceMode::VELOCITY;
                cmd.vx = vx_.load();
                cmd.vy = vy_.load();
                cmd.vz = vz_.load();
            }
            if (comm_.pushGuidanceCmd(cmd)) {
                sent_.fetch_add(1);
            } else {
                failed_.fetch_add(1);
            }
            next += period_us_;
            std::this_thread::sleep_until(next);
        }
    }

    static constexpr int kModeVelocity = 0;
    static constexpr int kModePosition = 1;
    static constexpr int kModePositionXYVelocityZ = 2;
    Communicator& comm_;
    std::chrono::microseconds period_us_;
    std::atomic<bool> running_{false};
    std::thread thread_;
    std::atomic<int> mode_{kModeVelocity};
    std::atomic<float> px_{0.0F};
    std::atomic<float> py_{0.0F};
    std::atomic<float> pz_{0.0F};
    std::atomic<float> vx_{0.0F};
    std::atomic<float> vy_{0.0F};
    std::atomic<float> vz_{0.0F};
    std::atomic<std::uint64_t> sent_{0};
    std::atomic<std::uint64_t> failed_{0};
};

bool offboardHover(TestContext& ctx, OffboardStreamer& streamer) {
    std::string start_error;
    if (!streamer.start(start_error)) {
        ctx.log.error(Phase::kOffboard, start_error);
        return false;
    }
    if (!sleepInterruptible(static_cast<int>(ctx.cfg.offboard_prestream_s * 1000.0))) {
        ctx.log.warn(Phase::kOffboard, "OFFBOARD 预推流时收到中断");
        return false;
    }
    if (streamer.failed() > 0 || streamer.sent() == 0) {
        ctx.log.error(Phase::kOffboard, "OFFBOARD 预推流失败: sent=" + std::to_string(streamer.sent()) + " failed=" + std::to_string(streamer.failed()));
        return false;
    }

    if (!switchMode(ctx, px4_mode::OFFBOARD, "OFFBOARD", Phase::kOffboard)) {
        return false;
    }

    const auto deadline = Clock::now() + std::chrono::seconds(ctx.cfg.hover_s);
    auto next_log = Clock::now();
    while (Clock::now() < deadline) {
        if (interrupted()) {
            ctx.log.warn(Phase::kHover, "悬停时收到中断");
            return false;
        }
        std::string link_error;
        if (!linkAlive(ctx, Phase::kHover, link_error)) {
            ctx.log.error(Phase::kHover, link_error);
            return false;
        }
        if (!ctx.comm.isArmed()) {
            ctx.log.error(Phase::kHover, "悬停过程中检测到已解除武装");
            return false;
        }
        if (ctx.comm.getCustomMode() != px4_mode::OFFBOARD) {
            ctx.log.error(Phase::kHover, "OFFBOARD 模式丢失: mode=" + modeText(ctx.comm));
            return false;
        }
        if (streamer.failed() > 0) {
            ctx.log.error(Phase::kHover, "OFFBOARD setpoint 发送失败: failed=" + std::to_string(streamer.failed()));
            return false;
        }

        double altitude_m = 0.0;
        double climb_mps = 0.0;
        std::string height_error;
        if (!readAltitude(ctx, altitude_m, climb_mps, height_error)) {
            ctx.log.error(Phase::kHover, height_error);
            return false;
        }
        if (std::fabs(altitude_m - static_cast<double>(ctx.cfg.takeoff_altitude_m)) > ctx.cfg.hover_altitude_tolerance_m) {
            ctx.log.error(Phase::kHover, "悬停高度偏差过大: alt=" + fixed(altitude_m) + "m target=" + fixed(ctx.cfg.takeoff_altitude_m) + "m");
            return false;
        }

        Battery battery;
        ctx.comm.getBattery(battery);
        if (!ctx.ignore_battery && battery.remaining >= 0 && battery.remaining < kBatteryAlarmPercent) {
            ctx.log.error(Phase::kHover, "电量过低: remaining=" + std::to_string(static_cast<int>(battery.remaining)) + "% voltage=" + fixed(battery.voltage) + "V");
            return false;
        }

        if (Clock::now() >= next_log) {
            ctx.log.info(Phase::kHover, "alt=" + fixed(altitude_m) + "m vz=" + fixed(climb_mps) + "m/s mode=" + modeText(ctx.comm) + " sent=" + std::to_string(streamer.sent()));
            next_log += std::chrono::milliseconds(kStatusPeriodMs);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(kMainLoopPeriodMs));
    }

    ctx.log.info(Phase::kHover, "OFFBOARD 悬停完成: " + std::to_string(ctx.cfg.hover_s) + "s");
    return true;
}

// --no-pos 悬停：高度用下视测距闭环；若已记录光流局部坐标起飞点，水平把
// launch_x/launch_y 作为位置目标交给 PX4 原生位置环（OFFBOARD 逐轴混合 setpoint：
// x/y 位置 + z 速度），与 POSCTL 共用同一套 PositionControl，不再用程序侧弱 PD。
// 只有在光流局部 x/y 不可用（launch_valid=false）时才退化为水平零速度。
bool offboardHoverNoPos(TestContext& ctx, OffboardStreamer& streamer) {
    std::string start_error;
    if (!streamer.start(start_error)) {
        ctx.log.error(Phase::kHover, start_error);
        return false;
    }
    // --no-pos 下 selfTakeoff 已经切到 OFFBOARD 并持续推流；这里不再重发
    // DO_SET_MODE(OFFBOARD)（旧逻辑在 1 s 预推流后又会强切一次，会把飞手刚拨走的
    // 遥控器模式抢回 OFFBOARD，且飞控不会为“拨回同一档位”再发切换事件）。
    // 进入悬停时模式不是 OFFBOARD 就直接放弃，把控制权留给遥控器。
    if (ctx.comm.getCustomMode() != px4_mode::OFFBOARD) {
        ctx.log.error(Phase::kHover, "进入悬停时模式已不是 OFFBOARD: mode=" + modeText(ctx.comm) + "，不抢模式，直接退出");
        return false;
    }

    const double target_alt = static_cast<double>(ctx.cfg.takeoff_altitude_m);
    const bool flow_hold = ctx.launch_valid;
    constexpr double kAbortAltErrorM = 0.80;  // 无位置模式高度基准会漂，放宽到 0.8 m 才判死
    const auto deadline = Clock::now() + std::chrono::seconds(ctx.cfg.hover_s);
    auto next_log = Clock::now();
    double vz_cmd = 0.0;
    double last_hdist = 0.0;
    double last_hspeed = 0.0;
    if (flow_hold) {
        ctx.log.info(Phase::kHover, "光流相对位置水平保持: PX4 原生位置环 x/y + 测距速度环 z, anchor=(" + fixed(ctx.launch_x, 2) + ", " + fixed(ctx.launch_y, 2) + ")");
    }
    while (Clock::now() < deadline) {
        if (interrupted()) {
            ctx.log.warn(Phase::kHover, "悬停时收到中断");
            return false;
        }
        std::string link_error;
        if (!linkAlive(ctx, Phase::kHover, link_error)) {
            ctx.log.error(Phase::kHover, link_error);
            return false;
        }
        if (!ctx.comm.isArmed()) {
            ctx.log.error(Phase::kHover, "悬停过程中检测到已解除武装");
            return false;
        }
        if (ctx.comm.getCustomMode() != px4_mode::OFFBOARD) {
            ctx.log.error(Phase::kHover, "OFFBOARD 模式丢失: mode=" + modeText(ctx.comm));
            return false;
        }

        double altitude_m = 0.0;
        double climb_mps = 0.0;
        std::string height_error;
        if (!readAltitude(ctx, altitude_m, climb_mps, height_error)) {
            ctx.log.error(Phase::kHover, height_error);
            return false;
        }
        const double error_m = target_alt - altitude_m;
        if (std::fabs(error_m) > kAbortAltErrorM) {
            ctx.log.error(Phase::kHover, "悬停高度偏差过大: alt=" + fixed(altitude_m) + "m target=" + fixed(target_alt) + "m");
            return false;
        }

        // 高度 P 控制 -> NED 垂速（负=上升），带斜坡限幅。
        double target_vz = 0.0;
        if (std::fabs(error_m) > kReturnDeadband) {
            target_vz = -std::clamp(static_cast<double>(kReturnKp) * error_m, -static_cast<double>(kReturnMaxClimb), static_cast<double>(kReturnMaxClimb));
        }
        constexpr double kDt = static_cast<double>(kMainLoopPeriodMs) / 1000.0;
        const double max_step = ctx.cfg.climb_accel_mps2 * kDt;
        vz_cmd += std::clamp(target_vz - vz_cmd, -max_step, max_step);
        if (flow_hold) {
            std::string xy_error;
            if (!horizontalRelativePositionValid(ctx, xy_error)) {
                ctx.log.error(Phase::kHover, xy_error);
                return false;
            }
            LocalPosition position;
            if (!ctx.comm.getLocalPosition(position, ctx.cfg.local_position_max_age_ms)) {
                ctx.log.error(Phase::kHover, "光流水平位置不新鲜: localPositionAgeMs=" + std::to_string(ctx.comm.localPositionAgeMs()));
                return false;
            }
            if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.vx) || !std::isfinite(position.vy)) {
                ctx.log.error(Phase::kHover, "光流水平位置/速度出现 NaN/Inf");
                return false;
            }
            // 水平偏差/水平速度只用于日志和后续降落对中判据，不再由程序算水平速度指令。
            last_hdist = horizontalDistance(position, ctx.launch_x, ctx.launch_y);
            last_hspeed = std::hypot(static_cast<double>(position.vx), static_cast<double>(position.vy));
            streamer.setPositionXYVelocityZ(static_cast<float>(ctx.launch_x), static_cast<float>(ctx.launch_y), static_cast<float>(vz_cmd));
        } else {
            streamer.setVelocity(0.0F, 0.0F, static_cast<float>(vz_cmd));
        }

        Battery battery;
        ctx.comm.getBattery(battery);
        if (!ctx.ignore_battery && battery.remaining >= 0 && battery.remaining < kBatteryAlarmPercent) {
            ctx.log.error(Phase::kHover, "电量过低: remaining=" + std::to_string(static_cast<int>(battery.remaining)) + "% voltage=" + fixed(battery.voltage) + "V");
            return false;
        }

        if (Clock::now() >= next_log) {
            if (flow_hold) {
                ctx.log.info(Phase::kHover, "光流保持悬停(PX4位置环) alt=" + fixed(altitude_m) + "m vz=" + fixed(climb_mps) + "m/s cmd=" + fixed(vz_cmd) + "m/s 水平偏差=" + fixed(last_hdist, 2) + "m 水平速度=" + fixed(last_hspeed, 2) + "m/s");
            } else {
                ctx.log.warn(Phase::kHover, "无位置悬停 alt=" + fixed(altitude_m) + "m vz=" + fixed(climb_mps) + "m/s cmd=" + fixed(vz_cmd) + "m/s（光流水平位置不可用，仅零速度会漂）");
            }
            next_log += std::chrono::milliseconds(kStatusPeriodMs);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kMainLoopPeriodMs));
    }

    if (flow_hold) {
        streamer.setPositionXYVelocityZ(static_cast<float>(ctx.launch_x), static_cast<float>(ctx.launch_y), 0.0F);
    } else {
        streamer.setVelocity(0.0F, 0.0F, 0.0F);
    }
    ctx.log.info(Phase::kHover, "无位置悬停完成: " + std::to_string(ctx.cfg.hover_s) + "s");
    return true;
}

// 定点悬停 / 返航：把无人机钉回起飞点正上方。
// 机库平台只有 0.59 m 见方，纯速度悬停 10 s 会漂 0.3 m，足以落出平台，
// 所以自起飞分支用位置目标收住水平漂移，同时也就完成了"返航到起飞点"。
bool offboardHoldPosition(TestContext& ctx, OffboardStreamer& streamer) {
    std::string start_error;
    if (!streamer.start(start_error)) {
        ctx.log.error(Phase::kHover, start_error);
        return false;
    }
    // 返航基准取"爬升结束时的位置": 起飞是垂直的, 这里就在机库平台正上方。
    // 不用解锁前采样的 home_x/home_y——那时 EKF 原点还在收敛, 换算是错的。
    LocalPosition ref;
    if (!ctx.comm.getLocalPosition(ref, ctx.cfg.local_position_max_age_ms)) {
        ctx.log.error(Phase::kHover, "返航基准读取失败: localPositionAgeMs=" + std::to_string(ctx.comm.localPositionAgeMs()));
        return false;
    }
    const double ref_x = ctx.launch_valid ? ctx.launch_x : static_cast<double>(ref.x);
    const double ref_y = ctx.launch_valid ? ctx.launch_y : static_cast<double>(ref.y);
    ctx.log.info(Phase::kHover, "返航目标=起飞点 (" + fixed(ref_x, 2) + ", " + fixed(ref_y, 2) + ") alt=" + fixed(ctx.cfg.takeoff_altitude_m) + "m");

    const auto deadline = Clock::now() + std::chrono::seconds(ctx.cfg.hover_s);
    auto next_log = Clock::now();
    bool returned = false;
    double last_dist = -1.0;
    std::uint64_t last_sent = streamer.sent();
    auto last_progress = Clock::now();

    while (Clock::now() < deadline) {
        if (interrupted()) {
            ctx.log.warn(Phase::kHover, "定点悬停时收到中断");
            return false;
        }
        std::string link_error;
        if (!linkAlive(ctx, Phase::kHover, link_error)) {
            ctx.log.error(Phase::kHover, link_error);
            return false;
        }
        if (!ctx.comm.isArmed()) {
            ctx.log.error(Phase::kHover, "定点悬停过程中检测到已解除武装");
            return false;
        }
        if (ctx.comm.getCustomMode() != px4_mode::OFFBOARD) {
            ctx.log.error(Phase::kHover, "OFFBOARD 模式丢失: mode=" + modeText(ctx.comm));
            return false;
        }
        const std::uint64_t sent_now = streamer.sent();
        if (sent_now != last_sent) {
            last_sent = sent_now;
            last_progress = Clock::now();
        } else if (Clock::now() - last_progress > std::chrono::milliseconds(1500)) {
            ctx.log.error(Phase::kHover, "定点悬停 setpoint 停止发送: sent=" + std::to_string(sent_now));
            return false;
        }

        double altitude_m = 0.0;
        double climb_mps = 0.0;
        std::string height_error;
        if (!readAltitude(ctx, altitude_m, climb_mps, height_error)) {
            ctx.log.error(Phase::kHover, height_error);
            return false;
        }
        LocalPosition position;
        if (!ctx.comm.getLocalPosition(position, ctx.cfg.local_position_max_age_ms)) {
            ctx.log.error(Phase::kHover, "水平位置数据不新鲜: localPositionAgeMs=" + std::to_string(ctx.comm.localPositionAgeMs()));
            return false;
        }
        const double dx = static_cast<double>(position.x) - ref_x;
        const double dy = static_cast<double>(position.y) - ref_y;
        last_dist = std::sqrt(dx * dx + dy * dy);

        if (std::fabs(altitude_m - static_cast<double>(ctx.cfg.takeoff_altitude_m)) > ctx.cfg.hover_altitude_tolerance_m) {
            ctx.log.error(Phase::kHover, "悬停高度偏差过大: alt=" + fixed(altitude_m) + "m target=" + fixed(ctx.cfg.takeoff_altitude_m) + "m");
            return false;
        }
        // 位置误差 + 水平速度阻尼 -> 速度指令，走已验证的速度通道。
        // 高度误差用光流下视测距计算；ez = 当前相对高度 - 目标（NED 向上速度为负）。
        const double ez = altitude_m - static_cast<double>(ctx.cfg.takeoff_altitude_m);
        float vx = 0.0F;
        float vy = 0.0F;
        computeFlowHoldVelocity(position, ref_x, ref_y, kReturnMaxSpeed, vx, vy);
        const float vz = static_cast<float>(std::clamp(static_cast<double>(kReturnKp) * ez, -kReturnMaxClimb, kReturnMaxClimb));
        streamer.setVelocity(std::fabs(dx) < kReturnDeadband ? 0.0F : vx, std::fabs(dy) < kReturnDeadband ? 0.0F : vy, vz);

        if (!returned && last_dist < kReturnToleranceM) {
            returned = true;
            ctx.log.info(Phase::kHover, "返航到位: 水平偏差 " + fixed(last_dist, 2) + "m");
        }

        Battery battery;
        ctx.comm.getBattery(battery);
        if (!ctx.ignore_battery && battery.remaining >= 0 && battery.remaining < kBatteryAlarmPercent) {
            ctx.log.error(Phase::kHover, "电量过低: remaining=" + std::to_string(static_cast<int>(battery.remaining)) + "% voltage=" + fixed(battery.voltage) + "V");
            return false;
        }

        if (Clock::now() >= next_log) {
            ctx.log.info(Phase::kHover, "定点悬停 alt=" + fixed(altitude_m) + "m 水平偏差=" + fixed(last_dist, 2) + "m sent=" + std::to_string(streamer.sent()));
            next_log += std::chrono::milliseconds(kStatusPeriodMs);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(kMainLoopPeriodMs));
    }

    ctx.log.info(Phase::kHover, "OFFBOARD 悬停完成: " + std::to_string(ctx.cfg.hover_s) + "s, 水平偏差 " + fixed(last_dist, 2) + "m");
    return true;
}

// ============================================================================
//  SITL 自起飞：不走 NAV_TAKEOFF 的绝对高度语义
// ============================================================================

bool selfTakeoff(TestContext& ctx, OffboardStreamer& streamer, float climb_out_x, float climb_out_y) {
    // 先用零速度建立 OFFBOARD 信号，再切换模式，最后给向上速度。
    std::string start_error;
    if (!streamer.start(start_error)) {
        ctx.log.error(Phase::kOffboard, start_error);
        return false;
    }
    if (!sleepInterruptible(static_cast<int>(ctx.cfg.offboard_prestream_s * 1000.0))) {
        ctx.log.warn(Phase::kOffboard, "OFFBOARD 预推流时收到中断");
        return false;
    }
    if (streamer.failed() > 0 || streamer.sent() == 0) {
        ctx.log.error(Phase::kOffboard, "OFFBOARD 预推流失败: sent=" + std::to_string(streamer.sent()) + " failed=" + std::to_string(streamer.failed()));
        return false;
    }
    if (!switchMode(ctx, px4_mode::OFFBOARD, "OFFBOARD", Phase::kOffboard)) {
        return false;
    }
    // 离地前记录光流/EKF 局部坐标下的起飞点，作为爬升、悬停、降落的水平锚点。
    // 即使 --no-pos 也记录：当前定位来自光流相对位置，不要求 pos_horiz_abs / VIO。
    {
        LocalPosition launch;
        if (ctx.comm.getLocalPosition(launch, ctx.cfg.local_position_max_age_ms) && std::isfinite(launch.x) && std::isfinite(launch.y)) {
            ctx.launch_x = static_cast<double>(launch.x);
            ctx.launch_y = static_cast<double>(launch.y);
            ctx.launch_valid = true;
            ctx.log.info(Phase::kOffboard, "起飞点已记录: (" + fixed(ctx.launch_x, 2) + ", " + fixed(ctx.launch_y, 2) + ")");
        } else if (ctx.no_pos) {
            ctx.log.warn(Phase::kOffboard, "起飞点未记录：光流局部 x/y 不可用，水平保持将退化为零速度（会漂）");
        }
    }
    if (climb_out_x != 0.0F || climb_out_y != 0.0F) {
        ctx.log.info(Phase::kClimb, "爬升水平偏置: vx=" + fixed(climb_out_x, 2) + " vy=" + fixed(climb_out_y, 2) + " m/s");
    }

    ctx.airborne = true;
    const auto deadline = Clock::now() + std::chrono::seconds(ctx.cfg.takeoff_timeout_s);
    auto next_log = Clock::now();
    std::optional<Clock::time_point> stable_since;
    // 加速度受限斜坡的状态: 当前实际下发的垂速指令 (NED, 负=上升).
    double vz_cmd = 0.0;
    // 切换 OFFBOARD 期间链路可能短暂掉心跳 (connected_ 瞬时为 false), 会累积若干次发送失败.
    // 判据改为"发送是否有进展": 只要 sent 在增长就继续, 连续 1.5 s 没有新 setpoint 才判死.
    std::uint64_t last_sent = streamer.sent();
    auto last_progress = Clock::now();

    while (Clock::now() < deadline) {
        if (interrupted()) {
            ctx.log.warn(Phase::kClimb, "自起飞时收到中断");
            return false;
        }
        std::string link_error;
        if (!linkAlive(ctx, Phase::kClimb, link_error)) {
            ctx.log.error(Phase::kClimb, link_error);
            return false;
        }
        if (!ctx.comm.isArmed()) {
            ctx.log.error(Phase::kClimb, "自起飞过程中检测到已解除武装");
            return false;
        }
        if (ctx.comm.getCustomMode() != px4_mode::OFFBOARD) {
            ctx.log.error(Phase::kClimb, "自起飞过程中 OFFBOARD 丢失: mode=" + modeText(ctx.comm));
            return false;
        }
        const std::uint64_t sent_now = streamer.sent();
        if (sent_now != last_sent) {
            last_sent = sent_now;
            last_progress = Clock::now();
        } else if (Clock::now() - last_progress > std::chrono::milliseconds(1500)) {
            ctx.log.error(Phase::kClimb, "自起飞 setpoint 停止发送: sent=" + std::to_string(sent_now) + " failed=" + std::to_string(streamer.failed()));
            return false;
        }

        double altitude_m = 0.0;
        double climb_mps = 0.0;
        std::string height_error;
        if (!readAltitude(ctx, altitude_m, climb_mps, height_error)) {
            ctx.log.error(Phase::kClimb, height_error);
            return false;
        }

        float vx_out = climb_out_x;
        float vy_out = climb_out_y;
        if (ctx.launch_valid) {
            LocalPosition position;
            if (!ctx.comm.getLocalPosition(position, ctx.cfg.local_position_max_age_ms)) {
                ctx.log.error(Phase::kClimb, "光流水平位置不新鲜: localPositionAgeMs=" + std::to_string(ctx.comm.localPositionAgeMs()));
                return false;
            }
            if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.vx) || !std::isfinite(position.vy)) {
                ctx.log.error(Phase::kClimb, "光流水平位置/速度出现 NaN/Inf");
                return false;
            }
            float hold_vx = 0.0F;
            float hold_vy = 0.0F;
            computeFlowHoldVelocity(position, ctx.launch_x, ctx.launch_y, kReturnMaxSpeed, hold_vx, hold_vy);
            vx_out = static_cast<float>(std::clamp(static_cast<double>(climb_out_x) + static_cast<double>(hold_vx), -kReturnMaxSpeed, kReturnMaxSpeed));
            vy_out = static_cast<float>(std::clamp(static_cast<double>(climb_out_y) + static_cast<double>(hold_vy), -kReturnMaxSpeed, kReturnMaxSpeed));
        }

        const double error_m = static_cast<double>(ctx.cfg.takeoff_altitude_m) - altitude_m;
        const bool in_band = std::fabs(error_m) <= ctx.cfg.height_tolerance_m && std::fabs(climb_mps) <= ctx.cfg.max_vertical_speed_mps;

        // 目标垂速: 带内为 0, 带外按误差比例给速度, 限幅 [0.15, climb_max_mps].
        // NED: vz 为负表示向上；靠近目标时降速，避免过冲。
        double target_vz = 0.0;
        if (!in_band) {
            const double speed = std::clamp(std::fabs(error_m) * 0.8, 0.15, ctx.cfg.climb_max_mps);
            target_vz = (error_m > 0.0 ? -speed : speed);
        }

        // 加速度受限的斜坡: 每个控制周期垂速变化不超过 climb_accel_mps2 * dt,
        // 这样 OFFBOARD 速度 setpoint 不会阶跃, PX4 速度环也不会突然给大加速度.
        constexpr double kDt = static_cast<double>(kMainLoopPeriodMs) / 1000.0;
        const double max_step = ctx.cfg.climb_accel_mps2 * kDt;
        vz_cmd += std::clamp(target_vz - vz_cmd, -max_step, max_step);
        streamer.setVelocity(vx_out, vy_out, static_cast<float>(vz_cmd));

        if (in_band) {
            if (!stable_since) {
                stable_since = Clock::now();
            }
            if (Clock::now() - *stable_since >= std::chrono::duration<double>(ctx.cfg.height_stable_s)) {
                ctx.log.info(Phase::kClimb, "自起飞到位: alt=" + fixed(altitude_m) + "m vz=" + fixed(climb_mps) + "m/s");
                return true;
            }
        } else {
            stable_since.reset();
        }

        if (Clock::now() >= next_log) {
            ctx.log.info(Phase::kClimb, "自起飞 alt=" + fixed(altitude_m) + "m vz=" + fixed(climb_mps) + "m/s cmd=" + fixed(vz_cmd) + "m/s limit=" + fixed(ctx.cfg.climb_max_mps) + "m/s a=" + fixed(ctx.cfg.climb_accel_mps2) + "m/s2");
            next_log += std::chrono::milliseconds(kStatusPeriodMs);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kMainLoopPeriodMs));
    }

    streamer.setVelocity(0.0F, 0.0F, 0.0F);
    ctx.log.error(Phase::kClimb, "自起飞超时: target=" + fixed(ctx.cfg.takeoff_altitude_m) + "m timeout=" + std::to_string(ctx.cfg.takeoff_timeout_s) + "s");
    return false;
}

// ============================================================================
//  降落 / 解除武装 / 安全退出
// ============================================================================

bool waitLanded(TestContext& ctx, int timeout_s) {
    const auto deadline = Clock::now() + std::chrono::seconds(timeout_s);
    std::optional<Clock::time_point> stable_since;

    while (Clock::now() < deadline) {
        if (interrupted()) {
            ctx.log.warn(Phase::kLand, "等待落地时收到中断");
            return false;
        }
        if (!ctx.comm.isArmed()) {
            ctx.log.info(Phase::kLand, "飞控已自动解除武装");
            return true;
        }

        double altitude_m = 0.0;
        double climb_mps = 0.0;
        std::string height_error;
        if (readAltitude(ctx, altitude_m, climb_mps, height_error)) {
            if (altitude_m <= kLandAltitudeM && std::fabs(climb_mps) <= kLandClimbMps) {
                if (!stable_since) {
                    stable_since = Clock::now();
                }
                if (Clock::now() - *stable_since >= std::chrono::seconds(1)) {
                    ctx.log.info(Phase::kLand, "已落地: alt=" + fixed(altitude_m) + "m");
                    return true;
                }
            } else {
                stable_since.reset();
            }
        } else {
            stable_since.reset();
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(kMainLoopPeriodMs));
    }

    ctx.log.error(Phase::kLand, "降落超时: timeout=" + std::to_string(timeout_s) + "s armed=" + std::to_string(ctx.comm.isArmed()));
    return false;
}

bool disarm(TestContext& ctx) {
    if (!ctx.comm.isArmed()) {
        ctx.log.info(Phase::kDisarm, "已处于解除武装状态");
        return true;
    }

    // 落地检测比高度阈值晚几十到几百毫秒，PX4 可能先返回 TEMPORARILY_REJECTED。
    // 只重试普通 DISARM，不在这里使用强制停桨。
    const auto deadline = Clock::now() + std::chrono::seconds(ctx.cfg.arm_timeout_s);
    auto next_send = Clock::now();
    while (Clock::now() < deadline) {
        if (interrupted()) {
            ctx.log.warn(Phase::kDisarm, "解除武装时收到中断");
            return false;
        }
        if (!ctx.comm.isArmed()) {
            ctx.log.info(Phase::kDisarm, "已解除武装");
            return true;
        }
        if (Clock::now() >= next_send) {
            std::uint8_t ack = 0;
            if (!ctx.comm.sendArm(false, ctx.cfg.ack_timeout_ms, &ack)) {
                ctx.log.warn(Phase::kDisarm, "解除武装未收到 ACK，重试");
            } else if (ack != MAV_RESULT_ACCEPTED) {
                ctx.log.warn(Phase::kDisarm, "解除武装暂时被拒绝: result=" + std::to_string(static_cast<int>(ack)) + " text=" + std::string(ctx.comm.getLastAck()));
            }
            next_send = Clock::now() + std::chrono::milliseconds(500);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    ctx.log.error(Phase::kDisarm, "解除武装超时: armed=" + std::to_string(ctx.comm.isArmed()));
    return false;
}

// --no-pos 的备用降落（正常会优先尝试 PX4 AUTO_LAND；只有自动模式被拒/不可用时才走这里）。
// 不依赖 VIO / 绝对位置。光流局部 x/y/vx/vy 可用时：先用相对位置 PD 保持对中，再边下降边保持水平；
// 贴地高度先刹停水平漂移，位置/速度都收住后结束下降。**不自动上锁**：贴地判据只基于单一路
// 下视测距，可能出现野值/基准漂移/落点高差，强制上锁会绕过 PX4 落地检测在空中停桨；
// 这里改为单次切 ALTCTL 并停流，由遥控器确认落地后上锁。
// 局部位置不可用时才退化为原来的水平零速度下降。
// 注意：高度来自光流模块下视测距 DISTANCE_SENSOR.current_distance（cm→m，相对起飞点基准）。
// 它不依赖 EKF terrain estimator 的 dist_bottom_valid；台架测试旁边要有人守着 kill switch。
bool descendAndHandoverNoPos(TestContext& ctx, OffboardStreamer& streamer, int timeout_s) {
    std::string start_error;
    if (!streamer.start(start_error)) {
        ctx.log.error(Phase::kLand, start_error);
        return false;
    }
    const bool flow_hold = ctx.launch_valid;
    if (flow_hold) {
        ctx.log.warn(Phase::kLand, "光流水平保持降落: PX4 原生位置环 x/y + 测距速度环下降，贴地判据后不自动上锁、切 ALTCTL 交遥控器 target=(" + fixed(ctx.launch_x, 2) + ", " + fixed(ctx.launch_y, 2) + ")");
    } else {
        ctx.log.warn(Phase::kLand, "无位置模式降落: 光流局部 x/y 不可用，水平仅零速度（会漂）+ 测距下降，贴地判据后不自动上锁、切 ALTCTL 交遥控器");
    }

    const auto deadline = Clock::now() + std::chrono::seconds(timeout_s);
    auto next_log = Clock::now();
    std::optional<Clock::time_point> low_since;
    std::optional<Clock::time_point> aligned_since;
    std::optional<Clock::time_point> touchdown_stable_since;
    double vz_cmd = 0.0;  // NED: 正=下降
    bool descending = !flow_hold;
    bool reached_ground = false;
    double last_hdist = -1.0;
    double last_hspeed = -1.0;

    while (Clock::now() < deadline) {
        if (interrupted()) {
            ctx.log.warn(Phase::kLand, "降落时收到中断");
            return false;
        }
        std::string link_error;
        if (!linkAlive(ctx, Phase::kLand, link_error)) {
            ctx.log.error(Phase::kLand, link_error);
            return false;
        }
        if (!ctx.comm.isArmed()) {
            ctx.log.info(Phase::kLand, "飞控已自行上锁，视为落地");
            streamer.stop();
            ctx.airborne = false;
            return true;
        }
        if (ctx.comm.getCustomMode() != px4_mode::OFFBOARD) {
            ctx.log.error(Phase::kLand, "降落过程中 OFFBOARD 丢失: mode=" + modeText(ctx.comm));
            return false;
        }

        double altitude_m = 0.0;
        double climb_mps = 0.0;
        std::string height_error;
        if (!readAltitude(ctx, altitude_m, climb_mps, height_error)) {
            ctx.log.error(Phase::kLand, height_error);
            return false;
        }

        constexpr double kDt = static_cast<double>(kMainLoopPeriodMs) / 1000.0;
        double hdist = -1.0;
        double hspeed = -1.0;
        if (flow_hold) {
            std::string xy_error;
            if (!horizontalRelativePositionValid(ctx, xy_error)) {
                ctx.log.error(Phase::kLand, xy_error);
                return false;
            }
            LocalPosition position;
            if (!ctx.comm.getLocalPosition(position, ctx.cfg.local_position_max_age_ms)) {
                ctx.log.error(Phase::kLand, "降落中光流水平位置不新鲜: localPositionAgeMs=" + std::to_string(ctx.comm.localPositionAgeMs()));
                return false;
            }
            if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.vx) || !std::isfinite(position.vy)) {
                ctx.log.error(Phase::kLand, "降落中光流水平位置/速度出现 NaN/Inf");
                return false;
            }
            // 水平偏差/水平速度用于对中、贴地稳定和超限中止判据；水平修正由 PX4 位置环完成。
            hdist = horizontalDistance(position, ctx.launch_x, ctx.launch_y);
            hspeed = std::hypot(static_cast<double>(position.vx), static_cast<double>(position.vy));
            last_hdist = hdist;
            last_hspeed = hspeed;
        }

        const bool low = altitude_m <= kNoPosTouchdownAltM;
        if (!low) {
            low_since.reset();
        }
        // 光流保持模式：先在目标高度把水平位置/速度收进容差，再开始下降。
        if (!descending) {
            const bool aligned = hdist <= kFlowLandAlignTolM && hspeed <= kFlowLandAlignSpeedMps;
            if (aligned) {
                if (!aligned_since) {
                    aligned_since = Clock::now();
                }
                if (Clock::now() - *aligned_since >= std::chrono::duration<double>(kFlowLandAlignStableS)) {
                    descending = true;
                    aligned_since.reset();
                    ctx.log.info(Phase::kLand, "水平已对中: 偏差=" + fixed(hdist, 3) + "m 速度=" + fixed(hspeed, 3) + "m/s，开始下降");
                }
            } else {
                aligned_since.reset();
            }
        }

        if (flow_hold && descending && hdist > kFlowLandAbortErrorM) {
            ctx.log.error(Phase::kLand, "降落中水平偏差超限: " + fixed(hdist, 3) + "m > " + fixed(kFlowLandAbortErrorM, 2) + "m，停止下降并中止");
            return false;
        }

        double target_down = 0.0;
        if (descending) {
            if (low) {
                if (!low_since) {
                    low_since = Clock::now();
                }
                // 高度已经负了说明测距高度基准漂了，立即结束下降（不自动上锁）。
                if (altitude_m <= kNoPosHardFloorAltM) {
                    reached_ground = true;
                    break;
                }
                if (!flow_hold) {
                    // 没有光流水平反馈时的旧行为：低空继续慢降，保持 600 ms 后结束下降。
                    if (Clock::now() - *low_since >= std::chrono::milliseconds(600)) {
                        reached_ground = true;
                        break;
                    }
                    target_down = 0.10;
                } else {
                    // 光流水平保持：到达贴地高度后先停止下降，保持水平修正；
                    // 水平偏差与速度都收敛并稳定一小段时间后结束下降。
                    const bool xy_ok = hdist <= kFlowLandTouchdownTolM && hspeed <= kFlowLandTouchdownSpeedMps;
                    if (xy_ok) {
                        if (!touchdown_stable_since) {
                            touchdown_stable_since = Clock::now();
                        }
                        if (Clock::now() - *touchdown_stable_since >= std::chrono::duration<double>(kFlowLandTouchdownStableS)) {
                            ctx.log.info(Phase::kLand, "贴地判定: alt=" + fixed(altitude_m) + "m 水平偏差=" + fixed(hdist, 3) + "m 水平速度=" + fixed(hspeed, 3) + "m/s");
                            reached_ground = true;
                            break;
                        }
                        target_down = 0.05;  // 稳定确认期间只保留极慢下降；光流低空精度下降时主要靠水平保持刹停。
                    } else {
                        touchdown_stable_since.reset();
                        target_down = 0.0;  // 水平还在漂时不要再往下压。
                    }
                }
            } else {
                touchdown_stable_since.reset();
                // 目标下降速度：远离地面 0.20 m/s，进入 0.4 m 后压到 0.10 m/s。
                target_down = altitude_m < 0.40 ? 0.10 : 0.20;
                target_down = std::min(target_down, ctx.cfg.climb_max_mps);
            }
        }

        const double max_step = ctx.cfg.climb_accel_mps2 * kDt;
        vz_cmd += std::clamp(target_down - vz_cmd, -max_step, max_step);
        if (flow_hold) {
            streamer.setPositionXYVelocityZ(static_cast<float>(ctx.launch_x), static_cast<float>(ctx.launch_y), static_cast<float>(vz_cmd));
        } else {
            streamer.setVelocity(0.0F, 0.0F, static_cast<float>(vz_cmd));
        }

        if (Clock::now() >= next_log) {
            if (flow_hold) {
                ctx.log.info(Phase::kLand, std::string(descending ? "下降保持(PX4位置环)" : "降落前对中(PX4位置环)") + " alt=" + fixed(altitude_m) + "m vz=" + fixed(climb_mps) + "m/s cmd=" + fixed(vz_cmd) + "m/s 水平偏差=" + fixed(last_hdist, 3) + "m 水平速度=" + fixed(last_hspeed, 3) + "m/s");
            } else {
                ctx.log.info(Phase::kLand, "下降到地面 alt=" + fixed(altitude_m) + "m vz=" + fixed(climb_mps) + "m/s cmd=" + fixed(vz_cmd) + "m/s");
            }
            next_log += std::chrono::milliseconds(kStatusPeriodMs);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kMainLoopPeriodMs));
    }

    if (flow_hold) {
        // 超时/收尾期间仍保持 x/y 位置锚点，vz=0；随后切 ALTCTL，避免短暂纯零速度水平漂移。
        streamer.setPositionXYVelocityZ(static_cast<float>(ctx.launch_x), static_cast<float>(ctx.launch_y), 0.0F);
    } else {
        streamer.setVelocity(0.0F, 0.0F, 0.0F);
    }
    if (!reached_ground) {
        ctx.log.error(Phase::kLand, "无位置降落超时: 未确认贴地，停止推流并交回遥控器（ALTCTL）");
        return false;
    }

    // 不自动上锁：强制上锁（param2=21196）会绕过 PX4 落地检测，下视测距单帧野值、
    // 基准漂移或落点比起飞点高时，会在离地几十厘米处直接停桨。贴地判据触发后只单次
    // 切 ALTCTL 并停流退出，由遥控器确认落地后上锁（普通 disarm 在空中同样会被 PX4 拒绝）。
    if (switchMode(ctx, px4_mode::ALTCTL, "ALTCTL", Phase::kLand)) {
        ctx.log.info(Phase::kLand, "无位置模式降落完成: 已到贴地判据，不自动上锁；已切 ALTCTL，请遥控器确认落地后上锁");
    } else {
        ctx.log.warn(Phase::kLand, "无位置模式降落完成: 已到贴地判据，不自动上锁；切 ALTCTL 失败（仅尝试一次），停止推流后交遥控器/飞控 failsafe");
    }
    streamer.stop();
    ctx.airborne = false;
    return true;
}

enum class AutoLandEntry {
    kEntered,
    kUnavailable,
};

// 优先尝试把降落交给 PX4：只单次切一次 AUTO_LAND，确认进入后才停止 OFFBOARD 推流；
// 失败时保留推流，由调用方回退 OFFBOARD 降落或安全退出。
// PX4 对 MAV_CMD_NAV_LAND 的处理本质也是 _user_mode_intention.change(AUTO_LAND)，
// 所以不再“NAV_LAND 被拒再来一次 DO_SET_MODE”或超时重发，避免和遥控器抢模式。
AutoLandEntry tryEnterAutoLand(TestContext& ctx, OffboardStreamer& streamer) {
    if (!switchMode(ctx, px4_mode::AUTO_LAND, "AUTO_LAND", Phase::kLand)) {
        ctx.log.warn(Phase::kLand, "PX4 自动降落不可用（AUTO_LAND 单次尝试失败）: mode=" + modeText(ctx.comm));
        return AutoLandEntry::kUnavailable;
    }

    streamer.stop();
    ctx.log.info(Phase::kLand, "已进入 PX4 自动降落 AUTO_LAND，OFFBOARD 推流停止");
    return AutoLandEntry::kEntered;
}

bool finishAutoLand(TestContext& ctx) {
    if (!waitLanded(ctx, ctx.cfg.land_timeout_s)) {
        return false;
    }
    if (!disarm(ctx)) {
        return false;
    }

    ctx.airborne = false;
    ctx.log.info(Phase::kLand, "降落并解除武装完成");
    return true;
}

bool landAndDisarm(TestContext& ctx, OffboardStreamer& streamer) {
    if (tryEnterAutoLand(ctx, streamer) != AutoLandEntry::kEntered) {
        ctx.log.error(Phase::kLand, "进入 AUTO_LAND 失败（单次尝试）: mode=" + modeText(ctx.comm));
        return false;
    }
    return finishAutoLand(ctx);
}

void safeAbort(TestContext& ctx, OffboardStreamer* streamer) {
    // 一次 Ctrl+C/SIGTERM 只触发一次安全退出；进入收尾后清掉中断标志，
    // 否则收尾流程里的 waitUntil/waitLanded/disarm 会因为同一标志第一行就返回 false，
    // 飞机被留在 armed + OFFBOARD 且停流，飞控进 offboard 失联 failsafe，遥控器切不回去。
    // 清理期间再按一次 Ctrl+C 会重新置位，可强制中止清理。
    clearInterrupted();
    ctx.log.warn(Phase::kAbort, "进入安全退出");

    if (!ctx.comm.isConnected()) {
        ctx.log.error(Phase::kAbort, "链路已断，停止 OFFBOARD 推流，交给飞控 failsafe");
        if (streamer != nullptr) {
            streamer->stop();
        }
        return;
    }

    // 飞手已经把模式切离 OFFBOARD（遥控器接管）：绝不发任何模式/降落/上锁命令，
    // 只停推流退出，避免把控制权抢回来（旧代码在非 --no-pos 分支会发 NAV_LAND/AUTO_LAND）。
    if (ctx.airborne && ctx.comm.getCustomMode() != px4_mode::OFFBOARD) {
        ctx.log.warn(Phase::kAbort, "当前模式已不是 OFFBOARD: mode=" + modeText(ctx.comm) + "，判定为遥控器接管，停止推流并退出");
        if (streamer != nullptr) {
            streamer->stop();
        }
        return;
    }

    if (ctx.comm.isArmed() && ctx.airborne) {
        // 仍在 OFFBOARD 且在空中：单次尝试切到遥控器可操控的 ALTCTL（定高），再停流退出。
        // ALTCTL 不要求 offboard 信号，停流后不会触发 offboard 失联 failsafe，遥控器可以直接接管；
        // 这里不自动降落、不强制上锁，避免与遥控器抢控制/抢模式。
        if (switchMode(ctx, px4_mode::ALTCTL, "ALTCTL", Phase::kAbort)) {
            ctx.log.info(Phase::kAbort, "已切到 ALTCTL，控制权交回遥控器（不自动降落、不上锁）");
        } else {
            ctx.log.error(Phase::kAbort, "切 ALTCTL 失败（仅尝试一次），停止推流后交给飞控 failsafe/遥控器: mode=" + modeText(ctx.comm));
        }
        if (streamer != nullptr) {
            streamer->stop();
        }
        return;
    }

    if (streamer != nullptr) {
        streamer->stop();
    }
    if (ctx.comm.isArmed() && !ctx.airborne) {
        // 地面/未起飞：普通上锁；中断标志已清掉，disarm 的重试可以正常执行。
        disarm(ctx);
    }
}

// ============================================================================
//  命令行
// ============================================================================

struct Args {
    std::string config = "config/test_drone.yaml";
    bool self_takeoff = false;
    // 自起飞时的水平偏置速度 (m/s): 机库平台只有 0.42 m 的起飞通道,
    // 让无人机一边爬升一边朝场内侧让开塔身立柱.
    float climb_out_x = 0.0F;
    float climb_out_y = 0.0F;
    // 无位置模式：跳过绝对水平位置/VIO判据；光流局部 x/y 可用时悬停/降落做相对位置保持，否则退化零速度。
    bool no_pos = false;
    // 只用于台架：跳过电量百分比判据（电压仍打印），应对 BAT1_* 未配置导致 remaining=0% 的情况。
    bool ignore_battery = false;
    bool help = false;
};

void usage(const char* program) {
    std::printf(
        "用法: %s [--config FILE] [--self-takeoff] [--no-pos]\n"
        "  --config FILE   测试配置，默认 config/test_drone.yaml\n"
        "  --self-takeoff  OFFBOARD 速度爬升，不依赖 PX4 NAV_TAKEOFF 的绝对高度\n"
        "  --climb-out VX VY  自起飞时叠加的水平速度 m/s (默认 0 0)\n"
        "  --no-pos        无位置模式：不要求 VIO/绝对水平位置；光流局部 x/y 可用时\n"
        "                  起飞/悬停自动做相对位置保持，不可用时退化为零速度会漂。\n"
        "                  降落单次尝试 PX4 AUTO_LAND；失败时回退 OFFBOARD，\n"
        "                  用光流相对位置保持 + 测距下降，贴地后不自动上锁，\n"
        "                  切 ALTCTL 并停流交遥控器确认落地后上锁。\n"
        "                  自动隐含 --self-takeoff\n"
        "  --ignore-battery 台架用：跳过电量百分比判据（电压仍打印），应对 BAT1_* 未配置\n"
        "  -h, --help      查看帮助\n",
        program);
}

bool parseArgs(int argc, char** argv, Args& args, std::string& error) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            args.help = true;
            continue;
        }
        if (arg == "--config") {
            if (++i >= argc) {
                error = "--config 缺少参数";
                return false;
            }
            args.config = argv[i];
            continue;
        }
        if (arg == "--self-takeoff") {
            args.self_takeoff = true;
            continue;
        }
        if (arg == "--no-pos") {
            args.no_pos = true;
            continue;
        }
        if (arg == "--ignore-battery") {
            args.ignore_battery = true;
            continue;
        }
        if (arg == "--climb-out") {
            if (i + 2 >= argc) {
                error = "--climb-out 需要两个参数 (vx vy)";
                return false;
            }
            args.climb_out_x = std::strtof(argv[++i], nullptr);
            args.climb_out_y = std::strtof(argv[++i], nullptr);
            continue;
        }
        error = "未知参数: " + arg;
        return false;
    }
    return true;
}

int runTestDroneFlow(TestContext& ctx, Args args, bool manage_comm_stop) {
    std::string log_error;
    if (!ctx.log.open(log_error)) {
        std::fprintf(stderr, "日志文件打开失败，继续使用控制台日志: %s\n", log_error.c_str());
    }

    std::string config_error;
    const std::string config_path = findConfigFile(args.config);
    if (!loadConfig(config_path, ctx.cfg, config_error)) {
        ctx.log.error(Phase::kConfig, config_error);
        return 2;
    }
    ctx.log.info(Phase::kConfig, "配置加载成功: " + config_path);

    ctx.no_pos = args.no_pos;
    ctx.ignore_battery = args.ignore_battery;
    if (ctx.ignore_battery) {
        ctx.log.warn(Phase::kConfig, "已跳过电量百分比判据（--ignore-battery）：只适合台架，实飞前必须看电压");
    }
    if (ctx.no_pos && !args.self_takeoff) {
        // AUTO_TAKEOFF 也要求局部位置，没有 VIO 时只能走 OFFBOARD 自起飞。
        args.self_takeoff = true;
        ctx.log.warn(Phase::kConfig, "无位置模式自动启用 --self-takeoff（PX4 NAV_TAKEOFF 需要局部位置）");
    }
    if (ctx.no_pos) {
        ctx.log.warn(Phase::kConfig, "无位置模式：不要求 VIO/绝对水平位置；光流局部 x/y 可用时自动用于水平保持，不可用时仅零速度会漂");
    }

    if (!ctx.comm_already_started) {
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);
    }

    if (!waitLink(ctx)) {
        return 1;
    }
    if (!runPreflight(ctx)) {
        safeAbort(ctx, nullptr);
        return 1;
    }
    if (!captureGroundReference(ctx)) {
        safeAbort(ctx, nullptr);
        return 1;
    }

    OffboardStreamer streamer(ctx.comm, ctx.cfg.offboard_rate_hz);
    if (!arm(ctx)) {
        safeAbort(ctx, &streamer);
        return 1;
    }
    if (args.self_takeoff) {
        if (!selfTakeoff(ctx, streamer, args.climb_out_x, args.climb_out_y)) {
            safeAbort(ctx, &streamer);
            return 1;
        }
    } else {
        if (!takeoff(ctx)) {
            safeAbort(ctx, &streamer);
            return 1;
        }
        if (!waitAltitude(ctx, static_cast<double>(ctx.cfg.takeoff_altitude_m), ctx.cfg.takeoff_timeout_s)) {
            safeAbort(ctx, &streamer);
            return 1;
        }
    }
    if (ctx.no_pos) {
        if (ctx.launch_valid) {
            ctx.log.info(Phase::kHover, "无位置模式：光流相对位置水平保持已启用（PX4 原生位置环，anchor=" + fixed(ctx.launch_x, 2) + ", " + fixed(ctx.launch_y, 2) + "）");
        } else {
            ctx.log.warn(Phase::kHover, "无位置模式：光流局部 x/y 不可用，水平零速度会漂移");
        }
    }
    bool hover_ok = false;
    if (ctx.no_pos) {
        hover_ok = offboardHoverNoPos(ctx, streamer);
    } else if (args.self_takeoff) {
        hover_ok = offboardHoldPosition(ctx, streamer);
    } else {
        hover_ok = offboardHover(ctx, streamer);
    }
    if (!hover_ok) {
        safeAbort(ctx, &streamer);
        return 1;
    }
    bool land_ok = false;
    bool auto_land_committed = false;
    if (ctx.no_pos) {
        // 悬停完成后只单次尝试切 PX4 AUTO_LAND（不重试，避免和遥控器抢模式）；
        // 被拒/不可用时再回退到光流相对位置 PD 保持的 OFFBOARD 降落。
        ctx.log.info(Phase::kLand, "优先尝试 PX4 自动降落（单次尝试 AUTO_LAND），不可用时回退光流水平保持");
        if (tryEnterAutoLand(ctx, streamer) == AutoLandEntry::kEntered) {
            auto_land_committed = true;
            land_ok = finishAutoLand(ctx);
        } else if (ctx.comm.getCustomMode() != px4_mode::OFFBOARD) {
            ctx.log.warn(Phase::kLand, "尝试 AUTO_LAND 后模式为 " + modeText(ctx.comm) + "（非 OFFBOARD），判定为遥控器接管，不再回退 OFFBOARD 降落");
            safeAbort(ctx, &streamer);
            return 1;
        } else {
            ctx.log.warn(Phase::kLand, "PX4 自动降落不可用，回退光流相对位置水平保持 + OFFBOARD 测距降落（贴地后不自动上锁，交遥控器）");
            land_ok = descendAndHandoverNoPos(ctx, streamer, ctx.cfg.land_timeout_s + 20);
        }
    } else {
        land_ok = landAndDisarm(ctx, streamer);
    }
    if (!land_ok) {
        if (auto_land_committed) {
            ctx.log.error(Phase::kLand, "PX4 已进入 AUTO_LAND 但未在超时内完成落地并上锁，保持交给飞控/操作员处理");
            return 1;
        }
        safeAbort(ctx, &streamer);
        return 1;
    }

    if (manage_comm_stop) {
        ctx.comm.stop();
    }
    ctx.log.info(Phase::kDone, "test_drone 完成");
    return 0;
}

}  // namespace

#ifndef PURE_TEST_DRONE_LIBRARY
int main(int argc, char** argv) {
    Args args;
    std::string parse_error;
    if (!parseArgs(argc, argv, args, parse_error)) {
        std::fprintf(stderr, "%s\n", parse_error.c_str());
        usage(argv[0]);
        return 2;
    }
    if (args.help) {
        usage(argv[0]);
        return 0;
    }

    Communicator comm;
    TestContext ctx(comm);
    return runTestDroneFlow(ctx, args, true);
}
#else
namespace pure_uav::test_drone_app {

bool validateTestDroneConfigFile(const std::string& config_path, int& out_link_timeout_s, int& out_estimator_max_age_ms, std::string& resolved_path, std::string& error) {
    resolved_path = findConfigFile(config_path);
    TestDroneConfig cfg;
    if (!loadConfig(resolved_path, cfg, error)) {
        return false;
    }
    out_link_timeout_s = cfg.link_timeout_s;
    out_estimator_max_age_ms = cfg.estimator_max_age_ms;
    return true;
}

void installSignalHandlers() {
    g_interrupted = 0;
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::signal(SIGPIPE, SIG_IGN);
}

bool isInterrupted() {
    return interrupted();
}

void requestStop() {
    g_interrupted = 1;
}

int runFlightWithOpenLink(Communicator& comm, const FlightOptions& options) {
    TestContext ctx(comm);
    ctx.comm_already_started = true;
    ctx.skip_system_time_check = options.skip_system_time_check;
    Args args;
    args.config = options.config;
    args.self_takeoff = options.self_takeoff;
    args.no_pos = options.no_pos;
    args.ignore_battery = options.ignore_battery;
    args.climb_out_x = options.climb_out_x;
    args.climb_out_y = options.climb_out_y;
    return runTestDroneFlow(ctx, args, false);
}

}  // namespace pure_uav::test_drone_app
#endif
