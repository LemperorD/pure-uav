#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "comm_config.hpp"
#include "msg.hpp"
#include "serial_port.hpp"

namespace pure_uav {


// Communicator：飞控 PX4 的 MAVLink 通信模块
class Communicator {
  public:
    Communicator() = default;
    ~Communicator();

    Communicator(const Communicator&) = delete;
    Communicator& operator=(const Communicator&) = delete;

    // 下视测距（MAVLink DISTANCE_SENSOR.current_distance，绝对距离）接受上限 m。
    // 必须覆盖 test_drone 允许的最大起飞高度 3.0 m + 起飞点地面基准（传感器安装高度）+ 裕量；
    // 超过此上限的帧（如历史 7.726 m 激光冻结值）直接丢弃且不刷新新鲜度。
    static constexpr float kDownRangeMaxM = 4.0F;

    // 打开串口并启动接收线程
    bool start(const std::string& device, int baud);
    bool start(const CommConfig& cfg) {
        cfg_ = cfg;
        return start(cfg.device, cfg.baudrate);
    }  // 用配置启动

    // 停止接收线程并关闭串口
    void stop();

    // MAVLink 身份
    void setSystemId(uint8_t id) {
        sysid_ = id;
    }
    void setComponentId(uint8_t id) {
        compid_ = id;
    }

    // 上位机向飞控通讯
    bool pushVisionPose(const VisionPose& p);  // 发视觉位姿（质量/重置/协方差取 p 里的字段）
    // Session-aware variant for asynchronous producers; the original API is preserved.
    bool pushVisionPoseForSession(const VisionPose& p, uint64_t expected_session);
    bool pushGuidanceCmdForSession(const GuidanceCmd& c, uint64_t expected_session);
    // 任务使用的非阻塞请求：只发送，不等 ACK；动作完成由飞控反馈确认。
    bool requestOffboardForSession(uint64_t expected_session);
    bool requestArmForSession(uint64_t expected_session);
    bool requestLandForSession(uint64_t expected_session);
    // 搜索段原地 yaw：位置保持 hold_ned，只给 yaw_rate；不与 GuidanceCmd 共用 type_mask。
    bool sendYawRateForSession(float hold_x, float hold_y, float hold_z, float yaw_rate_rps, uint64_t expected_session);
    bool getLandedState(LandedState& out, int max_age_ms = 2000) const;
    bool pushGuidanceCmd(const GuidanceCmd& c);                                                // 发制导期望状态（Offboard）
    bool sendTakeoff(float altitude_m, int timeout_ms = 1000, uint8_t* result = nullptr);      // 起飞（NAV_TAKEOFF）  高度m
    bool sendLand(int timeout_ms = 1000, uint8_t* result = nullptr);                           // 降落（NAV_LAND）
    bool sendSetMode(uint32_t custom_mode, int timeout_ms = 1000, uint8_t* result = nullptr);  // 切换飞行模式（DO_SET_MODE），传完整 px4_mode 值
    bool sendArm(bool arm, int timeout_ms = 1000, uint8_t* result = nullptr, bool force = false);  // 解锁/加锁（COMPONENT_ARM_DISARM）
    bool requestMessageInterval(uint32_t msgid, int32_t interval_us);                          // 请求某消息频率（非阻塞，recvLoop 内调用）
    void requestDefaultStreams();                                                              // 连接后请求默认消息流

    //=======================================================================
    // 【2026-10-28 联调新增】逐帧 IMU 交付
    //
    // 原来只有 getImu()，它返回"最近一帧"的覆盖式缓存。VIO 必须按时间顺序
    // 一帧不落地吃 IMU（漏帧就等于积分少了一块），所以需要队列：
    //   · 接收线程只做"解码 + 入队"，耗时工作留在 VIO 自己的线程；
    //   · 每条带飞控 boot 时间戳 + 到达主机时的单调时钟（给 FcuClock 做映射）；
    //   · 溢出丢最旧的帧并单独计数，绝不静默丢；
    //   · IMU 不变，getImu() 保留，老模块不用改。
    //=======================================================================
    struct TimedImu {
        ImuData imu;           // timestamp_us 是飞控 boot 时间
        int64_t host_ns = 0;   // 收到该帧时的主机单调时钟（steady_clock）
        uint64_t session = 0;  // 接收时的会话代数，reconnectCount() 包含心跳超时
    };
    bool popImu(TimedImu& out);  // 取队列里最早的一帧；空队列返回 false
    size_t imuQueueSize() const;
    uint64_t droppedImu() const {
        return dropped_imu_.load();
    }  // 因队列满被丢的帧数
    uint64_t receivedImu() const {
        return count_highres_imu_.load();
    }  // 累计收到的帧数
    void setImuQueueCapacity(size_t cap);  // 0 表示不排队（只保留最新帧语义）
    size_t imuQueueCapacity() const {
        return imu_queue_capacity_.load();
    }

    // 各模块拿数据
    bool getAttitude(Attitude& out) const;  // 姿态
    bool getAttitude(Attitude& out, int max_age_ms) const;
    bool getAttitude(Attitude& out, int max_age_ms, int64_t* received_ns) const;
    bool getBattery(Battery& out) const;              // 电量
    bool getLocalPosition(LocalPosition& out) const;  // 位置和速度
    // 【2026-12-11】EKF 估计器收敛标志（ESTIMATOR_STATUS）。
    // 返回 false = 没收到或超过 max_age_ms 没更新；取出后按 msg.hpp 的 kEstimator* 位判断。
    bool getEstimatorStatus(EstimatorStatus& out, int max_age_ms) const;
    int64_t estimatorStatusAgeMs() const;
    // 【2026-12-11】全局位置（GLOBAL_POSITION_INT）。PX4 没有全局位置时根本不发这条消息，
    // 所以"收得到 + lat/lon 非零"就等于"PX4 认为有全局位置，解锁不会被 failsafe 拦"。
    bool getGlobalPosition(GlobalPosition& out, int max_age_ms) const;
    int64_t globalPositionAgeMs() const;
    bool getLocalPosition(LocalPosition& out, int max_age_ms) const;
    bool getLocalPosition(LocalPosition& out, int max_age_ms, int64_t* received_ns) const;
    // PX4 EKF2 融合的局部高度（MAVLink ALTITUDE.altitude_local，单位 m，向上为正）。
    // 返回 false = 未收到/超过 max_age_ms/报文里的高度无效（NaN）。
    // 它来自主 EKF2 的局部垂直估计，不依赖 terrain estimator 的 dist_bottom_valid；
    // 允许负值（局部原点以下），调用方用起飞点采样值作相对高度基准。
    bool getAltitudeLocal(float& out_m) const;
    bool getAltitudeLocal(float& out_m, int max_age_ms) const;
    int64_t altitudeLocalAgeMs() const;
    bool getImu(ImuData& out) const;            // IMU数据
    // 下视测距原始值（MAVLink DISTANCE_SENSOR.current_distance，cm→m）。
    // 光流模块的向下测距也走此通道；它是测距读数，不依赖 EKF terrain estimator。
    bool getDistanceDown(DistanceDown& out) const;
    bool getDistanceDown(DistanceDown& out, int max_age_ms) const;
    int64_t distanceDownAgeMs() const;
    bool getSystemTime(SystemTime& out) const;  // 时间戳
    bool getSystemTime(SystemTime& out, int max_age_ms) const;
    int64_t attitudeAgeMs() const;
    int64_t localPositionAgeMs() const;
    int64_t systemTimeAgeMs() const;
    bool isConnected() const {
        return connected_.load();
    }  // 连接是否成功
    // 【2026-10-28】飞控是否已解锁（HEARTBEAT.base_mode 的 SAFETY_ARMED 位）。
    // VIO 用它决定地面零速更新是否开启：地面开、空中必须关。
    bool isArmed() const {
        return armed_.load();
    }
    // 是否已锁定目标飞控身份（收到第一个"像飞控"的心跳后为 true）
    bool targetLocked() const {
        return locked_sysid_.load() != 0;
    }
    // 【2026-10-29】会话代数。设备重开成功或心跳超时一次 +1。
    uint64_t reconnectCount() const {
        return reconnects_.load();
    }
    // 距离最近一次心跳的毫秒数；从未收到返回 -1。判断"连接状态还新不新鲜"用。
    int64_t lastHeartbeatAgeMs() const;
    uint32_t getCustomMode() const {
        return custom_mode_.load();
    }  // 飞行模式（完整 custom_mode 值）
    const char* getFlightModeNameCn() const;  // 当前飞行模式中文名
    uint8_t getAutopilot() const {
        return autopilot_.load();
    }  // 飞控固件类型（3=ArduPilot, 12=PX4）
    const char* getAutopilotNameCn() const;  // 飞控固件中文名
    uint8_t lastAckResult() const {
        return last_ack_result_.load();
    }  // 最近一次 ACK 结果
    const char* getLastAck() const;  // 最近一次 ACK 结果中文名（未收到返回"未收到"）
    // PX4 文本消息（STATUSTEXT）。解锁被拒、failsafe、传感器告警的原因都在这条里，
    // 只拿 COMMAND_ACK 的 result 码看不出所以然。
    bool popStatusText(uint8_t& severity, std::string& text);
    // 各消息累计接收帧数（用于统计实际频率）
    uint32_t getCountAttitude() const {
        return count_attitude_.load();
    }
    uint32_t getCountLocalPosition() const {
        return count_local_position_.load();
    }
    uint32_t getCountAltitude() const {
        return count_altitude_.load();
    }
    uint32_t getCountImu() const {
        return count_highres_imu_.load();
    }
    uint32_t getCountBattery() const {
        return count_battery_.load();
    }
    uint32_t getCountSystemTime() const {
        return count_system_time_.load();
    }

  private:
    bool sendVisionPose(const VisionPose& p, std::optional<uint64_t> expected_session);
    bool sendGuidanceCmd(const GuidanceCmd& c, std::optional<uint64_t> expected_session);
    bool requestFlightCommand(uint16_t command, float p1, float p2, uint64_t expected_session);
    void recvLoop();  // 接收线程
    // 下视测距直连 UDP 接收线程（绕开 PX4 的 DISTANCE_SENSOR 转发）
    void distanceLoop();
    // 心跳是否来自目标飞控；首次匹配时锁定 sysid/compid
    bool acceptHeartbeat(uint8_t sysid, uint8_t compid, uint8_t autopilot, uint8_t type);
    // 每次连接会话开始/结束时的状态复位：清空 IMU 队列、缓存数据、解锁状态与身份锁定
    void resetSessionState();
    void invalidateTelemetry();
    // 只清 IMU 队列（串口掉线重连时用：保留解锁状态/计数，但旧时间基的帧不能留）
    void clearImuQueue();
    void sendGcsHeartbeat();  // 发一条 GCS 心跳（让飞控知道上位机在线，主动推流）
    bool sendMessage(const uint8_t* buf, uint16_t len, bool require_connected = false,
                     std::optional<uint64_t> expected_session = std::nullopt);  // 串口写
    bool waitForAck(uint16_t command, int timeout_ms, uint8_t* result);         // 等某条命令的 ACK（超时返回 false）
    const char* px4ModeNameCn(uint32_t custom_mode) const;                      // PX4 飞行模式 → 中文名
    const char* arducopterModeNameCn(uint8_t custom_mode) const;                // ArduCopter 飞行模式 → 中文名
    const char* ackResultNameCn(uint8_t result) const;                          // ACK result → 中文名

    CommConfig cfg_;  // 运行时配置（start 时保存）
    SerialPort port_;
    std::thread recv_thread_;
    // 直连测距线程与它的运行标志（与 recv_thread_ 独立生命周期）
    std::thread distance_thread_;
    std::atomic<bool> distance_running_{false};
    // 直连一旦收到过有效报文就置位，MAVLink 的 DISTANCE_SENSOR 分支随即停用。
    std::atomic<bool> distance_direct_locked_{false};
    std::atomic<bool> running_{false};
    std::atomic<bool> connected_{false};
    std::atomic<bool> streams_requested_{false};  // 是否已请求过消息流

    uint8_t sysid_ = 2;                     // 上位机 system id
    uint8_t compid_ = 1;                    // 上位机 component id
    std::atomic<uint8_t> fcu_sysid_{1};     // 飞控 system id（从心跳学习）
    std::atomic<uint8_t> fcu_compid_{1};    // 飞控 component id（从心跳学习）
    std::atomic<uint8_t> locked_sysid_{0};  // 0 = 还没锁定
    std::atomic<uint8_t> locked_compid_{0};
    std::atomic<uint64_t> reconnects_{0};  // 串口重开成功或心跳超时次数
    std::atomic<uint8_t> autopilot_{0};    // 飞控固件类型（3=ArduPilot, 12=PX4, 0=未知）
    // 各消息累计接收帧数
    std::atomic<uint32_t> count_attitude_{0};
    std::atomic<uint32_t> count_local_position_{0};
    std::atomic<uint32_t> count_highres_imu_{0};
    std::atomic<uint32_t> count_battery_{0};
    std::atomic<uint32_t> count_system_time_{0};
    std::atomic<uint32_t> count_estimator_status_{0};
    std::atomic<uint32_t> count_global_position_{0};
    std::atomic<uint32_t> count_altitude_{0};

    // 每种数据一把锁
    mutable std::mutex landed_mutex_;
    LandedState landed_;
    mutable std::mutex attitude_mutex_;
    mutable std::mutex battery_mutex_;
    mutable std::mutex local_position_mutex_;
    mutable std::mutex altitude_local_mutex_;
    mutable std::mutex imu_mutex_;
    mutable std::mutex system_time_mutex_;
    mutable std::mutex estimator_status_mutex_;
    mutable std::mutex global_position_mutex_;
    mutable std::mutex status_text_mutex_;
    std::deque<std::pair<uint8_t, std::string>> status_texts_;  // severity + 文本，最多留 32 条
    Attitude attitude_;        // roll  pitch  yaw  rad   四元数
    Battery battery_;          // V  百分比剩余电量
    LocalPosition local_pos_;  // 速度与位置 m/s   m
    float altitude_local_m_ = 0.0F;  // ALTITUDE.altitude_local，m（上正下负）；NaN 表示 EKF 当前无有效值
    ImuData imu_;              // 角速度 rad/s  加速度m/s*s  时间戳us 由数量级判断是什么时间戳
    SystemTime system_time_;   // 时间戳  UNIX时间us   飞控开机时间ms
    EstimatorStatus estimator_status_;  // EKF 收敛标志
    GlobalPosition global_pos_;         // 全局位置（是否收到 = 有没有全局位置）
    std::atomic<int64_t> last_attitude_ns_{0};
    std::atomic<int64_t> last_local_position_ns_{0};
    std::atomic<int64_t> last_altitude_local_ns_{0};
    std::atomic<int64_t> last_system_time_ns_{0};
    std::atomic<int64_t> last_estimator_status_ns_{0};
    std::atomic<int64_t> last_global_position_ns_{0};
    // 下视测距单值缓存：只有一路朝下传感器，不需要队列。
    mutable std::mutex distance_mutex_;
    DistanceDown distance_down_;
    std::atomic<int64_t> last_distance_ns_{0};
    std::atomic<uint32_t> custom_mode_{0};             // 完整 custom_mode 整数值
    std::atomic<uint16_t> last_ack_command_{0};        // 最近一次 ACK 对应的命令号
    std::atomic<uint8_t> last_ack_result_{UINT8_MAX};  // 最近一次 ACK 结果（UINT8_MAX=未收到）

    // 【2026-10-28】解锁状态 + 心跳新鲜度
    std::atomic<bool> armed_{false};
    std::atomic<int64_t> last_heartbeat_ns_{0};  // steady_clock 纳秒，0 = 从未收到

    // 【2026-10-28】逐帧 IMU 队列（接收线程写，VIO 线程 pop）
    mutable std::mutex imu_queue_mutex_;
    std::deque<TimedImu> imu_queue_;
    std::atomic<size_t> imu_queue_capacity_{2000};  // 200 Hz 下约 10 秒
    std::atomic<uint64_t> dropped_imu_{0};

    std::mutex send_mutex_;  // 串口写锁
};

}  // namespace pure_uav
