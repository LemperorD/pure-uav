# test_drone 自动起飞：真机全流程

> 代码：`src/app/test_drone.cpp`（目标 `test_drone`，产物 `bin/test_drone`）
> 配置：`config/test_drone.yaml`（流程参数）+ `config/driver.yaml`（串口链路）
> 除特别说明，命令均从**仓库根目录**执行。

`test_drone` 是一个独立的 MAVLink 串口客户端：**自检 → 地面参考 → 解锁 → 起飞 → OFFBOARD 悬停 → 降落 → 上锁**。
它不跑 VIO、不跑检测、不参与制导，只负责验证"飞控链路 + 起飞降落流程"这条最小闭环。

---

## 1 控制权三段交接

上位机对飞机的控制分三层，`test_drone` 三层都用，用在不同阶段：

| 层 | 手段 | 谁在闭环 | 用在哪 |
| --- | --- | --- | --- |
| 指令层 | `COMMAND_LONG`：arm / takeoff / land / set_mode | 无（一次性动作） | 解锁、发起飞、发降落 |
| 模式层 | `SET_MODE`：AUTO_TAKEOFF / AUTO_LAND | **PX4** | 起飞爬升、自动降落 |
| 流层 | 20 Hz setpoint（`SET_POSITION_TARGET_LOCAL_NED`） | **上位机** | 悬停、自起飞爬升 |

所以"只有 OFFBOARD 才是上位机控制"只对**流层**成立；起飞那一段上位机是"下命令"，PX4 负责把飞机稳稳拉起来。

### 1.1 为什么不在 OFFBOARD / Stabilized 里启动

**不在 OFFBOARD 启动：**

1. OFFBOARD 是"必须持续喂 setpoint"的模式。PX4 一旦发现断流超过 `COM_OF_LOSS_T` 就 failsafe，而程序从启动到真正推流之间还有 `WAIT_LINK`（≤10 s）+ `PREFLIGHT` + `GROUND_REF`（20×50 ms），这段空窗期飞机无人接管。
2. 预检的 `not_armed` + `mode_safe` 两项，本质是确认"启动瞬间没有任何一方在控制飞机"。若启动时已在 OFFBOARD，说明还有另一路在发流，两个主人会打架。
3. PX4 在 OFFBOARD 下解锁要求 setpoint 流已活跃；程序顺序是「arm（POSCTL）→ 切 AUTO_TAKEOFF → 到点 → 切 OFFBOARD」，每步都等 ACK + 等模式真正生效。
4. 失败路径要安全：预检不过会走 `safeAbort`，此时若停在 OFFBOARD 且没人发流，飞机就悬在一个随时 failsafe 的状态。

**不是 Stabilized：**

- Stabilized 不需要位置估计，松杆只保姿态，飞机照样会漂；POSCTL 松杆是定点，预检那 2~3 s 飞机被钉在原地。
- 能进 POSCTL 说明位置估计有效，等于免费做了一次 VIO→EKF 链路自检。
- 人工接管最省事：拨过去松杆就停住。

一句话：**POSCTL 人托管、AUTO_TAKEOFF 由 PX4 托管爬升、OFFBOARD 由程序托管闭环**，三段交接，任何时刻都有明确的主人。

---

## 2 链路与串口

### 2.1 串口是独占的

通信层只有串口（`serial_port.cpp` 用 `::open`），UDP 仅用于下视测距。同一个 `/dev/tty*` 不能同时被两个进程打开，所以 VIO 和 `test_drone` 必须分开：

| 用途 | 设备 | PX4 侧 |
| --- | --- | --- |
| VIO 位姿（`vio_live` 或 `main`） | `/dev/ttyS2`（TELEM2） | `MAV_1_CONFIG=TELEM2`、`MAV_1_MODE=Onboard`、`MAV_1_BAUD=1500000` |
| `test_drone` | `/dev/ttyS4`（TELEM3） | `MAV_2_CONFIG=TELEM3`、`MAV_2_MODE=Onboard`、`MAV_2_BAUD=1500000` |

### 2.2 配置查找规则

`findConfigFile()`：**先查当前工作目录，再从可执行文件往上找 6 层**。
因此给 `test_drone` 单独准备一个运行目录，比改仓库里的 `config/driver.yaml` 更干净：

```bash
mkdir -p ~/test_drone_run/config
cp ~/pure-uav/config/driver.yaml ~/test_drone_run/config/driver.yaml
sed -i 's#/dev/ttyS2#/dev/ttyS4#' ~/test_drone_run/config/driver.yaml
```

之后 `cd ~/test_drone_run` 再运行，就会用这份 `driver.yaml`；日志也会落在该目录的 `Log/`。

---

## 3 飞控前置

室内无 GPS，起飞的三件前提是：**有本地位姿、允许无 GPS 解锁、offboard 丢流有兜底**。

| 参数 | 建议值 | 说明 |
| --- | --- | --- |
| `EKF2_EV_CTRL` | 水平位置 + 垂直位置（有偏航源一并开） | 外部视觉进 EKF |
| `EKF2_HGT_REF` | `Vision`（或用下视激光则 `Range`） | 高度源 |
| `COM_ARM_WO_GPS` | `1` | 无 GPS 允许解锁 |
| `COM_OF_LOSS_T` | `1~2 s` | OFFBOARD 丢流多久 failsafe |
| `COM_OBL_RC_ACT` | `Land` | failsafe 动作 |
| `COM_RC_IN_MODE` | 按是否接遥控器设 | 无 RC 时需放行 |
| `NAV_RCL_ACT` | `Land`（或 `Hold`） | 遥控失联动作。默认 `2=Return` 需要全局位置，室内 VIO-only 没有原点时 RTL 跑不了，会退化 |
| `BAT1_N_CELLS` | 按电池 | 否则电量/电压自检不过 |
| `MPC_TKO_SPEED` | `0.4` | 见 §6，仅影响默认起飞路径 |
| `MPC_ACC_UP_MAX` | `0.4` | 同上 |

> 参数名以所用 PX4 版本为准；改完建议重启飞控再飞。

> **高度标准**：`test_drone` 当前使用光流模块下视测距上报的 MAVLink `DISTANCE_SENSOR.current_distance` 定高。该字段单位为 **cm**，`communicate` 接收时换算为 m；高度 = 当前 `current_distance` - 起飞点采样的测距基准 `ground_range_m`。垂直速度 `vz` 仍取 EKF2 的 `LOCAL_POSITION_NED.vz`，仅用于阻尼和稳定判据。它不依赖 terrain estimator 的 `dist_bottom_valid`，`bottom_clearance` 为 `NaN` 时也可用。为避免旧格式/仿真桥不兼容，接收端同时接受 PX4 v1.15 的朝下方向 `25` 和旧编码 `8`，但分别保留“MAVLink 原始测距”和“EKF 地形融合净空”的语义，不能混用。

**解锁必须发生在 POSCTL。** 室内 VIO-only 没有全局位置，而 AUTO_LOITER / AUTO_RTL / AUTO_MISSION 在 PX4 的模式要求表里都挂着 `mode_req_global_position`，`modeCheck` 会直接判解锁失败（`Arming denied: Resolve system health failures first`，且 `COM_ARM_WO_GPS` 管不到这一条）。POSCTL 对多旋翼只要求"遥控在线 + 局部位置"，配合 `COM_ARM_WO_GPS=1` 即可解锁；解锁后再切 OFFBOARD 起飞，OFFBOARD 连局部位置都不要求。

---

## 4 编译

```bash
cd ~/pure-uav
./scripts/autoBuild.sh          # 或 cmake -S . -B build-wsl -DCMAKE_BUILD_TYPE=Release && cmake --build build-wsl -j8
ls -l bin/test_drone
./bin/test_drone --help
```

`--help` 能打出来即说明二进制正常。

---

## 5 配置

`config/test_drone.yaml` 当前含义：

| 段 | 键 | 含义 |
| --- | --- | --- |
| `test_drone` | `takeoff_altitude_m` | 起飞目标高度（相对起飞点），范围 `[0.3, 3.0]` |
| | `hover_s` | OFFBOARD 悬停时长，范围 `[1, 60]` |
| `link` | `timeout_s` | 等心跳超时 |
| | `heartbeat/attitude/local_position/altitude/system_time_max_age_ms` | 各类消息新鲜度；`altitude_max_age_ms` 是定高用 `DISTANCE_SENSOR.current_distance` 的最大年龄 |
| `command` | `ack_timeout_ms` / `arm_timeout_s` / `mode_timeout_s` | 指令与模式切换超时 |
| `preflight` | `min_battery_percent` / `max_tilt_deg` / `max_vertical_speed_mps` | 自检门限 |
| `takeoff` | `timeout_s` / `height_tolerance_m` / `height_stable_s` | 爬升到位判据 |
| | **`climb_max_mps`** | **自起飞垂速上限**（默认 0.4） |
| | **`climb_accel_mps2`** | **自起飞加速度上限**（默认 0.4，程序端斜坡） |
| `offboard` | `rate_hz` / `prestream_s` / `hover_altitude_tolerance_m` | 推流频率、预推流时长、悬停高度容差 |
| `land` | `timeout_s` | 降落超时 |

校验范围：`climb_max_mps ∈ [0.1, 1.5]`、`climb_accel_mps2 ∈ [0.1, 3.0]`；未知键会直接报错退出。

---

## 6 起飞速度与加速度：两条路径，两个地方

| 路径 | 谁给速度 | 速度上限 | 加速度上限 |
| --- | --- | --- | --- |
| 默认 `NAV_TAKEOFF` | PX4 位置环 | `MPC_TKO_SPEED`（再受 `MPC_Z_VEL_MAX_UP` 约束） | `MPC_ACC_UP_MAX` |
| `--self-takeoff` | 程序以 20 Hz 发速度 setpoint | `takeoff.climb_max_mps` | `takeoff.climb_accel_mps2`（程序斜坡）+ PX4 `MPC_ACC_UP_MAX`（硬上限） |

### 6.1 自起飞（程序闭环）

`selfTakeoff()` 每个周期（`kMainLoopPeriodMs = 50 ms`）算一次目标垂速：

```text
speed_err = |target_alt - alt|
v_target  = clamp(speed_err * 0.8, 0.15, climb_max_mps)   # NED: 上升为负
v_cmd    += clamp(v_target - v_cmd, -climb_accel*0.05, +climb_accel*0.05)
```

- `0.8`：误差→速度的比例（每 1 m 误差给 0.8 m/s）
- `0.15`：最小速度，避免贴地蠕动
- `climb_max_mps = 0.4`：**最大爬升速度 0.4 m/s**
- `climb_accel_mps2 = 0.4`：每周期垂速变化 ≤ `0.4 × 0.05 = 0.02 m/s`，即 **0.4 m/s²**
- 到位后目标速度归零，同样按 0.4 m/s² 斜坡收速，不会阶跃

> 程序给的只是"请求"。PX4 侧 `MPC_Z_VEL_MAX_UP` / `MPC_ACC_UP_MAX` 仍是硬上限：程序要 0.4，但 `MPC_Z_VEL_MAX_UP=0.2` 时实际就是 0.2。

### 6.2 默认 `NAV_TAKEOFF`（PX4 闭环）

程序只发目标高度，速度曲线由 PX4 决定，必须在 QGC 里改：

```text
MPC_TKO_SPEED   = 0.4    # 起飞爬升率
MPC_ACC_UP_MAX  = 0.4    # 垂直最大加速度
MPC_TKO_RAMP_T  = 2.0    # 推力斜坡时间常数（可选，让起步更软）
MPC_Z_VEL_MAX_UP         # 保持 ≥ MPC_TKO_SPEED，否则以它为准
```

⚠ 不要开大：到位判据是 `|高度误差| ≤ 0.15 m` 且 `|vz| ≤ 0.2 m/s` 保持 1 s。爬升率上到 1 m/s 会明显过冲，PX4 回拉时又冲出去，稳定窗口反复被打破，最后 30 s 超时。

---

## 7 上电与静置

EKF 收敛不是某个模式名，而是"协方差降下来、位置不再跳"。不收敛会直接毁掉两件事：

1. `GROUND_REF` 采 20 帧 × 50 ms 的光流下视 `current_distance` 求起飞点测距基准 `ground_range_m`，标准差必须 ≤ 0.05 m，否则要么不过、要么记了个错的基准，之后所有相对高度都偏；
2. PX4 在位置无效时不允许进 OFFBOARD。

三档判据，从粗到细：

| 档 | 看哪里 | 通过标志 |
| --- | --- | --- |
| 粗 | QGC 模式栏 | 能稳定停在 Position，不自动掉回 Manual |
| 中 | QGC 本地位置 | 静止时数值不跳、高度不单向爬 |
| 细 | `listener vehicle_local_position` | `eph` / `epv` < 0.1 m，`xy_valid` / `z_valid` 为 true |

上电后**静置 10 s** 再启动 `test_drone`。

---

## 8 运行步骤

### 终端 1：起 VIO

```bash
cd ~/pure-uav
./scripts/run_vio_live.sh
```

等日志出现 `health=OK`，且 `capture_age_ms` 在几十毫秒量级，再继续。

### 终端 2：跑 test_drone

默认路径（PX4 自己控高）：

```bash
cd ~/test_drone_run
~/pure-uav/bin/test_drone --config ~/pure-uav/config/test_drone.yaml 2>&1 | tee console_$(date +%H%M%S).log
```

自起飞（OFFBOARD 速度爬升，适合机库 0.59 m 平台）：

```bash
cd ~/test_drone_run
~/pure-uav/bin/test_drone --config ~/pure-uav/config/test_drone.yaml --self-takeoff --climb-out 0.2 0
```

`--climb-out VX VY` 是爬升时叠加的水平速度（m/s），用于边爬边让开机库立柱。

### 8.1 你要做的动作

| 时刻 | 动作 |
| --- | --- |
| 启动前 | 遥控器停在 **POSCTL**，确认**未解锁**，手离摇杆 |
| `自检通过 19/19` | 什么都不做 |
| `已解锁` | 不要碰杆（杆量会让 PX4 抢回 POSCTL） |
| `模式已切换: AUTO_TAKEOFF` / `OFFBOARD` | 手放模式开关上待命 |
| `已落地` / `完成` | 可以上前收拾 |

> 遥控器**不要**切 OFFBOARD，也**不要**手动解锁：预检 `mode_safe` 会把 OFFBOARD 判为不安全，`not_armed` 会把你手动解锁判为失败。

---

## 9 状态机与判据

| 阶段 | 判据 | 超时 | 失败行为 |
| --- | --- | --- | --- |
| `CONFIG` | YAML 合法 | — | 退出码 2 |
| `WAIT_LINK` | 锁到 sysid=1/compid=1 心跳 | 10 s | 退出码 1 |
| `PREFLIGHT` | 19 项全过（见 §9.1） | — | `safeAbort`，退出码 1 |
| `GROUND_REF` | 20 帧 `current_distance`（cm→m）标准差 ≤ 0.05 m | — | 中止，不解锁 |
| `ARM` | ACK accepted 且进入 armed | 5 s | 中止 |
| `TAKEOFF_MODE` | 切 `AUTO_TAKEOFF` 生效 | 5 s | 中止 |
| `TAKEOFF_CMD` | `NAV_TAKEOFF` ACK accepted | 2 s | 中止 |
| `CLIMB` | `|alt-target| ≤ 0.15 m` 且 `|vz| ≤ 0.2 m/s` 保持 1 s | 30 s | 中止 → 降落 |
| `OFFBOARD` | 预推流 1 s，`sent>0`、`failed=0`，模式生效 | 5 s | 中止 |
| `HOVER` | 高度偏差 ≤ 0.3 m、电量 ≥ 20%、模式不丢 | 10 s | 中止 → 降落 |
| `LAND` | `NAV_LAND`（失败退 `AUTO_LAND`），`alt ≤ 0.10 m` 且 `|vz| ≤ 0.10 m/s` 保持 1 s | 30 s | 报错 |
| `DISARM` | 发 disarm 且 `!isArmed`（500 ms 重试） | — | 报错 |

硬上限写死在源码：起飞 ≤ 3.0 m、悬停 ≤ 60 s、OFFBOARD 10~50 Hz、各类超时 ≤ 120 s。

### 9.1 预检 19 项

| # | 名称 | 判据 |
| --- | --- | --- |
| 1 | `link_connected` | `isConnected=1` |
| 2 | `target_locked` | 心跳锁定 sysid=1/compid=1 |
| 3 | `autopilot_px4` | `autopilot=PX4` |
| 4 | `heartbeat_fresh` | ≤ 3000 ms |
| 5 | `attitude_fresh` | ≤ 200 ms |
| 6 | `local_position_fresh` | ≤ 200 ms |
| 7 | `system_time_fresh` | ≤ 2000 ms |
| 8 | `not_armed` | 上电时必须未解锁 |
| 9 | `mode_safe` | 不在 OFFBOARD / AUTO_TAKEOFF / AUTO_LAND / AUTO_MISSION / AUTO_RTL |
| 10 | `battery_received` | 收到电池消息 |
| 11 | `battery_voltage_valid` | 电压有限且 > 0 |
| 12 | `battery_level_ok` | 电量 ≥ 30% |
| 13 | `attitude_finite` | 无 NaN/Inf，四元数模长 ±1e-3 |
| 14 | `attitude_level` | `|roll|`、`|pitch|` ≤ 10° |
| 15 | `local_position_finite` | 位置/速度有限 |
| 16 | `vertical_speed_small` | `|vz| ≤ 0.2 m/s` |
| 17 | `reconnect_stable` | 重连计数未变 |
| 18 | `position_valid` | EKF `ESTIMATOR_STATUS.flags` 含 attitude/pos_horiz_abs/pos_vert_abs；若当前模式是 AUTO_MISSION / AUTO_LOITER / AUTO_RTL，还要求 `GLOBAL_POSITION_INT` 已收到且 lat/lon 非零 |
| 19 | `distance_down_valid` | 已收到新鲜的朝下 `DISTANCE_SENSOR.current_distance`，换算后为有限正数且在支持量程内 |

第 18 项是**位置可信度**判据，专门补一个坑：`LOCAL_POSITION_NED` 只给数值、不给你"这数可不可信"。EKF 只融合到局部位置（VIO 在跑、但没有 GPS 或原点）时，位置消息照样 20~50 Hz 更新、数值平滑、方差极小，前 17 项全能过，最后被 PX4 用一句 `Arming denied: Resolve system health failures first` 拒掉。

第 19 项是**测距高度可用性**判据：通信层 `getDistanceDown()` 只接受当前会话、足够新鲜、朝下（orientation=25 或 8）、量程内且非 0 的 `current_distance`；未收到、过期或无效时返回 false。各飞行阶段的 `readAltitude()` 和定点悬停高度误差都使用 `当前 current_distance(m) - ground_range_m`。

**全局位置为什么是"按模式要求"，而不是一律要求**（照抄 PX4 `ModeUtil/mode_requirements.cpp`，多旋翼）：

| 模式 | `mode_req_global_position` | 说明 |
| --- | --- | --- |
| AUTO_MISSION / AUTO_LOITER / AUTO_RTL | 需要 | `failsafe_flags.global_position_invalid` 为真时，`modeCheck` 直接判解锁失败 |
| POSCTL / POSITION_SLOW | 不需要（多旋翼） | 只要求遥控在线 + 局部位置；室内 VIO-only 带遥控可正常解锁 |

另外 `systemCheck` 里那条 "Global position required"（`Preflight Fail: Global position required`）可以被 `COM_ARM_WO_GPS=1` 绕过，但 `modeCheck` 那条**不受这个参数影响**。所以：

- 室内 VIO-only、有遥控、在 **POSCTL** 解锁：`COM_ARM_WO_GPS=1` 即可，本项不拦；
- 在 **AUTO_LOITER** 里解锁（仿真没有遥控时 PX4 会自动进这个模式）：必须有全局位置（GPS 融合或 `MAV_CMD_SET_GPS_GLOBAL_ORIGIN` 设原点），本项拦下并点名原因。

```text
[PREFLIGHT][ERROR] position_valid: 当前模式需要全局位置，但 GLOBAL_POSITION_INT 未收到（PX4 会拒解锁；或先用 MAV_CMD_SET_GPS_GLOBAL_ORIGIN 设原点）
[PREFLIGHT][ERROR] 自检失败，禁止解锁
```

同一个判据也在 `captureGroundReference` 入口复用一次：位置不可信时直接拒绝锁定 `ground_range_m`（起飞点下视测距基准），避免把起飞高度锁在一个假基准上。

---

## 10 日志

格式：`[时:分:秒.毫秒][阶段][级别] 内容`，同时打屏并写入**当前工作目录**的 `Log/test_drone_YYYYMMDD_HHMMSS.log`。

正常一轮：

```text
[..][CONFIG][INFO]       配置加载成功: .../config/test_drone.yaml
[..][WAIT_LINK][INFO]    ...
[..][PREFLIGHT][INFO]    自检通过 19/19
[..][GROUND_REF][INFO]   ...
[..][ARM][INFO]          已解锁: mode=POSCTL
[..][TAKEOFF_MODE][INFO] 爬升由 PX4 闭环执行: 要 0.4 m/s 需在 QGC 设 MPC_TKO_SPEED=0.4、MPC_ACC_UP_MAX=0.4
[..][TAKEOFF_MODE][INFO] 模式已切换: AUTO_TAKEOFF
[..][TAKEOFF_CMD][INFO]  起飞命令已接受: target=0.40m
[..][CLIMB][INFO]        ...
[..][OFFBOARD][INFO]     模式已切换: OFFBOARD
[..][HOVER][INFO]        alt=0.40m vz=0.01m/s mode=OFFBOARD
[..][HOVER][INFO]        OFFBOARD 悬停完成: 10s
[..][LAND][INFO]         已落地: alt=0.03m
[..][DONE][INFO]         test_drone 完成
```

自起飞时 `CLIMB` 行会多打印限幅：

```text
[..][CLIMB][INFO] 自起飞 alt=0.22m vz=-0.40m/s cmd=-0.40m/s limit=0.40m/s a=0.40m/s2
```

---

## 11 异常与人工接管

| 情形 | 程序行为 |
| --- | --- |
| 任意阶段失败 | `safeAbort`：空中先 `NAV_LAND`（不认则 `AUTO_LAND`）、停推流、等 10 s 落地；**确认落地才上锁**，否则保持解锁并打印"交给飞控/操作员处理" |
| `Ctrl-C` / `SIGTERM` | 置中断标志，当前阶段返回 false，进同一条 `safeAbort` |
| 链路断 | 停推流，交给 PX4 的 `COM_OF_LOSS_T` failsafe |
| 想纯手动接管 | 先拨 **POSCTL**，再立刻 `kill -9 $(pgrep -f bin/test_drone)`；否则程序会同时发 LAND 抢模式 |

> 接管顺序很重要：程序一检测到模式丢失就会发降落指令，所以"拨 POSCTL + 杀进程"要连着做，之后想继续飞再拨回 POSCTL。

---

## 12 首飞检查清单

1. **拆桨空跑**：确认 `自检通过 19/19` → `已解锁` → 模式切换 → OFFBOARD 预推流 → `NAV_LAND` → `降落并解除武装完成`，全程无 error；
2. 装桨后先 `takeoff_altitude_m: 0.4~0.5`、`hover_s: 5`；
3. 场地净空 ≥ 3 m，人员离桨平面 2 m 以上；
4. 盯 `CLIMB` 的高度行：`alt` 应单调靠近目标，`vz` 不超过 `climb_max_mps`；
5. 出现 `悬停高度偏差过大` 说明下视测距高度或高度闭环有问题，立即接管。

---

## 13 故障对照

| 日志 | 原因 | 处理 |
| --- | --- | --- |
| `not_armed: isArmed=1` | 手动先解锁了 | 上锁后重跑 |
| `mode_safe: mode=OFFBOARD` | 遥控器切到 OFFBOARD | 拨回 POSCTL |
| `local_position_fresh: ...` | VIO 没喂 / `EKF2_EV_CTRL` 没开 | 查 VIO 与参数 |
| `position_valid: 当前模式需要全局位置...` | EKF 只有局部位置、没有全局位置，而当前模式是 AUTO_MISSION/AUTO_LOITER/AUTO_RTL | 开 GPS 融合，或用 `MAV_CMD_SET_GPS_GLOBAL_ORIGIN` 设原点；室内 VIO-only 请带遥控在 POSCTL 下解锁 |
| `position_valid: EKF flags=... 缺 pos_horiz_abs` | EKF 水平位置未收敛（VIO 刚起 / 丢帧） | 等 VIO 收敛或检查视觉链路 |
| `distance_down_valid: DISTANCE_SENSOR.current_distance 未收到/已过期/为 0` | PX4 未发出朝下的 `DISTANCE_SENSOR`，或光流下视测距断流/为 0/超量程 | 查光流模块下视测距、PX4 `DISTANCE_SENSOR` 输出及方向 `25/8`；不要与 `bottom_clearance` 混淆 |
| `解锁被拒绝` 但预检全过 | 模式不要求全局位置，但 `COM_ARM_WO_GPS=0`，或当前模式要求遥控而仿真没有 RC | 设 `COM_ARM_WO_GPS=1`；接遥控器 |
| `battery_level_ok: remaining=0% < 30%` | 电池未校准或电量低 | QGC 校准 / 换电池 |
| `解锁被拒绝: result=... text=...` | EKF 未 ready、无 GPS 未放行、电池告警 | 看 QGC STATUSTEXT |
| `切换 AUTO_TAKEOFF 被拒绝` | 固件对 AUTO_TAKEOFF 处理不同 | 改用 `--self-takeoff` |
| `模式未生效: 期望=OFFBOARD` | 未解锁 / 位置无效 | 查 EKF |
| `OFFBOARD 预推流失败 sent=0` | 串口名/波特率错，或被占用 | `lsof /dev/ttyS4`，核对 `MAV_x_BAUD` |
| `自起飞超时` | 爬升太慢 / `current_distance` 不涨 | 查 `climb_max_mps`、`MPC_Z_VEL_MAX_UP`、光流下视测距遮挡或量程 |

---

## 14 无 VIO 台架测试（`--no-pos`）

没有 VIO、只用光流时用这个模式验证"解锁 → OFFBOARD → 爬升 → 悬停 → 降落"。它不要求绝对水平位置 `pos_horiz_abs`；只要 PX4 的 `LOCAL_POSITION_NED` 能给出光流局部 `x/y/vx/vy`，本程序会把它作为相对起飞点的水平位置反馈，自动用于爬升、悬停和降落。其中**悬停与降落（回退路径）的水平保持使用 PX4 原生位置环**（OFFBOARD 逐轴混合 setpoint：`x/y` 位置目标 + `z` 速度目标），与 POSCTL 共用同一套 `PositionControl`；高度仍由程序侧下视测距速度环控制。

### 14.1 它改了什么

| 环节 | 默认（有位置） | `--no-pos` |
| --- | --- | --- |
| WAIT_LINK | 要求 `SYSTEM_TIME` 新鲜 | 不要求（它只给 VIO 做时间同步） |
| 预检第 6 项 `system_time_fresh` | 硬条件 | 只告警 |
| 预检第 18 项 `position_valid` | 要求 attitude + pos_horiz_abs + pos_vert_abs | 只要求 attitude |
| 预检第 19 项 `distance_down_valid` | `current_distance` 新鲜、朝下且换算后为支持量程内的正数 | 同上；`--no-pos` 也必须有可用的光流下视测距，否则无法定高 |
| 预检第 8 项 `mode_safe` | 拒绝 OFFBOARD/AUTO_TAKEOFF/AUTO_LAND/AUTO_MISSION/AUTO_RTL | 同上；**不再强制 ALTCTL**，非 ALTCTL 只打告警 |
| `captureGroundReference` | 同上 | 同上放宽 |
| 起飞 | `--self-takeoff` 或 `NAV_TAKEOFF` | 自动启用 `--self-takeoff`；记录光流局部坐标 `(launch_x, launch_y)`，爬升中用 `x/y/vx/vy` PD 保持起飞点，高度仍用 `current_distance` |
| 悬停 | 位置环钉回起飞点 | `offboardHoverNoPos` 把锚点 `(launch_x, launch_y)` 作为水平位置目标交给 **PX4 原生位置环**（新增 `GuidanceMode::POSITION_XY_VELOCITY_Z`：`SET_POSITION_TARGET_LOCAL_NED` 忽略 z 位置/水平速度/加速度，只发 x/y 位置 + vz）；程序侧仍用测距做高度 P 环并下发 `vz`。若 `ESTIMATOR_STATUS.flags` 失去 `pos_horiz_rel` 或 `velocity_horiz`，报错退出并交 ALTCTL；光流局部位置不可用时才退化水平零速（会漂）。进入悬停时不再重发 `OFFBOARD` 切换（`selfTakeoff` 已切过），模式已不是 `OFFBOARD` 直接退出、让权给遥控器 |
| 降落（优先） | `NAV_LAND` / `AUTO_LAND` | 悬停完成后**单次**尝试切 `AUTO_LAND`（不再 `NAV_LAND` 被拒后再发 `DO_SET_MODE`，也不超时重发，避免与遥控器抢模式）；确认进入后停 OFFBOARD 推流，由 PX4 自动降落并上锁。尝试期间模式被遥控器切走则判定为遥控器接管，直接停流退出 |
| 降落（回退） | — | 只有自动模式被拒/不可用才回退 `descendAndHandoverNoPos`：保持 OFFBOARD，先水平对中，再边下降边用 **PX4 原生位置环**保持 `(launch_x, launch_y)`，`vz` 仍由程序测距速度环给；`ESTIMATOR_STATUS` 失去 `pos_horiz_rel`/`velocity_horiz` 立即报错交 ALTCTL。到 0.12 m 先停止下降，水平偏差/速度收敛稳定后结束下降。**不自动上锁**：单次切 `ALTCTL` 并停流退出，由遥控器确认落地后上锁 |

关键前提：**必须在 ALTCTL（高度）模式解锁**。POSCTL 要求局部位置，没有 VIO 时 PX4 会直接拒解锁。

### 14.2 运行

```bash
cd ~/projects/pure-uav
cmake --build build --target test_drone --parallel 4
# 遥控器先打到 ALTCTL，确认已解锁前姿态水平、桨叶无遮挡
./bin/test_drone --no-pos
```

看到这些行就算过：

```text
[PREFLIGHT][WARN] 无位置模式：不要求绝对水平位置/VIO、不强制飞行模式……
[PREFLIGHT][INFO] 自检通过 19/19
[ARM][INFO] 已解锁
[OFFBOARD][INFO] 起飞点已记录: (-1.10, -1.10)
[CLIMB][INFO] 自起飞到位: alt=1.00m vz=0.00m/s
[HOVER][INFO] 光流相对位置水平保持: PX4 原生位置环 x/y + 测距速度环 z, anchor=(...)
[HOVER][INFO] 光流保持悬停(PX4位置环) alt=1.03m vz=... 水平偏差=0.02m 水平速度=0.03m/s
[LAND][WARN] 光流水平保持降落: PX4 原生位置环 x/y + 测距速度环下降，贴地判据后不自动上锁、切 ALTCTL 交遥控器 target=(...)
[LAND][INFO] 水平已对中: 偏差=...m 速度=...m/s，开始下降
[LAND][INFO] 贴地判定: alt=...m 水平偏差=...m 水平速度=...m/s
[LAND][INFO] 模式已切换: ALTCTL
[LAND][INFO] 无位置模式降落完成: 已到贴地判据，不自动上锁；已切 ALTCTL，请遥控器确认落地后上锁
[DONE][INFO] test_drone 完成
```

此时飞机仍处于 **armed + ALTCTL** 状态，程序已停流退出：飞手用遥控器收油落地，确认触地后执行遥控器上锁（或 kill switch）。

若 PX4 接受自动降落，则应看到：

```text
[LAND][INFO] 优先尝试 PX4 自动降落（NAV_LAND / AUTO_LAND），不可用时回退光流水平保持
[LAND][INFO] 模式已切换: AUTO_LAND
[LAND][INFO] 已进入 PX4 自动降落 AUTO_LAND，OFFBOARD 推流停止
[LAND][INFO] 降落并解除武装完成
```

若 `NAV_LAND` / `AUTO_LAND` 被拒，则记录 `PX4 自动降落不可用，回退光流相对位置水平保持 + OFFBOARD 测距降落` 并继续上面的光流保持下降流程。

### 14.3 风险与限制

- **高度基准依赖光流下视测距**：即使没有 VIO，`--no-pos` 也必须有有效、朝下的 `DISTANCE_SENSOR.current_distance`，它不受 terrain estimator 的 `dist_bottom_valid` 影响。测距断流、为 0、方向不符或所视反射面变化时，高度读取会失败或高度读数跳变；台架旁边必须有人守 kill switch。
- **测距量程与配置起飞高度对齐（2026-12-21）**：通信层 `Communicator::kDownRangeMaxM = 4.0 m`（旧上限 2.0 m）。旧上限与配置允许的最大起飞高度 3.0 m 不一致：相对高度 = `current_distance − ground_range_m`，当 `ground_range_m ≈ 0.10–0.15 m` 时可用相对高度只有约 1.85–1.90 m，配置 1.9–3.0 m 会在爬升/悬停中测距帧被丢弃、高度反馈过期后中止。新上限覆盖 3.0 m + 地面基准 + 裕量；异常大值（如 7.726 m 冻结值）仍被 4.0 m 上限直接拒绝，另外过滤同 `time_boot_ms` 的重复冻结样本和单帧跳变（> `0.15 m + 2.0 m/s × Δt`，间隔 ≥1 s 视为重新捕获）。`captureGroundReference` 锁定 `ground_range_m` 后校验 `takeoff_altitude_m + ground_range_m + 0.10 m ≤ 4.0 m`，不满足时在 `GROUND_REF` 阶段报 `起飞高度超出下视测距可用上限` 并退出（未解锁），日志正常时打印 `起飞高度可用: target=... + 基准=... ≤ 测距上限=4.00m`。
- **光流水平保持依赖 EKF 相对位置质量**：若 `LOCAL_POSITION_NED.x/y/vx/vy` 不新鲜、为 NaN/Inf，或光流低于最小工作高度（本机模块约 0.08 m）导致速度估计失真，位置保持仍会漂；此时程序不会假装有位置，会在不可用时退化零速度并告警，或在降落位置异常时中止。悬停/降落每 50 ms 额外检查 `ESTIMATOR_STATUS.flags` 必须同时含 `velocity_horiz`(bit1) 与 `pos_horiz_rel`(bit3)（真机实测正常值 `flags=302` 含这两位）；光流丢锁/EKF 故障时该位清零，程序立即报错返回并由 `safeAbort` 切 ALTCTL 交遥控器，不会继续拿惯性外推的坐标硬压。EKF 健康问题仍需另行解决。
- **原生位置环由 PX4 约束**：水平速度/加速度/倾角由 PX4 参数（`MPC_XY_P`、`MPC_XY_VEL_MAX`、`MPC_XY_VEL_ACC_MAX` 等）限制，比旧程序侧 PD（0.3 m/s 限幅、20 Hz）更接近 POSCTL 手感；若需要更软可调 PX4 参数，程序侧不再有水平增益。锚点仍取起飞前记录的 `launch_x/y`，极端情况下 EKF 水平 reset 会改变局部坐标原点，若真机日志发现 reset 后再评估是否改为悬停入口重采锚点。
- **优先自动、失败回退**：`--no-pos` 也优先尝试 PX4 `AUTO_LAND`。只有自动模式被拒/不可用时才走 OFFBOARD 光流水平保持 + 测距垂直下降；回退路径**不自动上锁**（贴地判据触发后切 `ALTCTL`、停流退出，由遥控器确认落地后上锁）。若已经进入 `AUTO_LAND`，程序不会中途切回 OFFBOARD，未在超时内完成则由飞控/操作员接管。
- 光流相对定位没有全局原点，只适合相对起飞点的悬停/降落；不要用于全局导航或自动返航。

### 14.4 仿真复现

```bash
cd /mnt/d/Users/Desktop/RM无人机仿真
bash tools/run_test_drone_sim.sh --no-pos --alt 1.0 --hover 6 --climb-out 0 0
```

脚本会断言：自检全过、解锁、爬升到位、无位置悬停、回退降落贴地判据并交遥控器（不自动上锁）、退出码 0。

### 14.5 模式切换与中断交接（2026-12-21）

为避免程序与遥控器抢模式、并修复"中断退出后遥控器切不回 OFFBOARD 以外模式、只能强制停桨"的问题，规则如下：

- **悬停/降落阶段任何模式切换最多只尝试一次**，且只用单条 `DO_SET_MODE`（`switchMode` 单次发送，无重发；`tryEnterAutoLand` 只做一次 `AUTO_LAND` 尝试）。
- `offboardHoverNoPos` 不再在悬停入口重发 `switchMode(OFFBOARD)`（旧逻辑在 1 s 预推流后强切一次，会把飞手刚拨走的遥控器模式抢回 OFFBOARD，且 PX4 遥控器切模式只在 `mode_slot` 变化时触发，被抢回后必须拨别的档再拨回）；入口发现模式不是 `OFFBOARD` 直接退出，把控制权留给遥控器。
- `safeAbort` 入口清掉中断标志（`clearInterrupted()`）：一次 Ctrl+C/SIGTERM 触发安全退出，不再被 `interrupted()` 让 `waitUntil/waitLanded/disarm` 第一行直接返回 false；清理期间再按一次 Ctrl+C 可强制中止清理。
- 安全退出分三种情况：
  1. 链路已断：只停推流退出，交给飞控 failsafe；
  2. 飞机已不在 `OFFBOARD`（遥控器已接管）：只停推流退出，**不发**任何模式/降落/上锁命令；
  3. 仍在 `OFFBOARD` 且空中：**单次尝试**切 `ALTCTL` 后停推流退出，把控制权交回遥控器（不自动降落、不强制上锁）；`ALTCTL` 不要求 offboard 信号，停流后不会触发 offboard 失联 failsafe，遥控器可直接接管并可再切 `POSCTL` 等模式。
- 地面已解锁但未起飞时中断：停推流后执行普通 `disarm`。

### 14.6 回退降落取消自动上锁（2026-12-21）

`descendAndHandoverNoPos`（原 `descendAndDisarmNoPos`）不再发送强制上锁（旧代码 `sendArm(false, ..., force=true)` → `param2=21196`，会绕过 PX4 落地检测直接停桨）。原因：回退降落的高度只有一路相对起飞点的下视测距 `current_distance − ground_range_m`，贴地判据存在以下会把飞机停在空中就杀桨的路径：

- `kNoPosHardFloorAltM = -0.05` 是**单帧**触发，任意高度一帧异常小测距值（近距饱和/遮挡/起落架回波/反光/错误帧）就能直接 `break` 结束下降并在空中强制上锁；
- `ground_range_m` 只在解锁前采 20 帧均值，`stddev ≤ 0.05 m` 不防常数偏差；落点比起飞点高或传感器温漂时，真实离地 0.2～0.3 m 就满足 `alt ≤ 0.12 m`；
- 测距若冻结在低值仍按周期刷新时间戳，会被当作持续贴地；
- 低空判据不校验垂直速度/测距是否停止下降/EKF 落地状态。

新行为：贴地判据（低空 + 水平收敛，或硬地板/超时）满足后只 `switchMode(ALTCTL)` 一次并 `streamer.stop()` 退出，`ctx.airborne=false`，**不调用 `disarm`、不发 21196**；飞机保持 armed + ALTCTL 由飞手收油落地、遥控器上锁。若 ALTCTL 切换失败则只打告警并停流，由飞控 offboard 失联 failsafe/遥控器兜底。`AUTO_LAND` 优先路径不变（其自动上锁来自 PX4 自身的落地检测 + `COM_DISARM_LAND`，不是程序强制位）。

## 15 变更记录

| 日期 | 变更 |
| --- | --- |
| 2026-12-21 | `--no-pos` 悬停/降落水平保持改用 PX4 原生位置环：`GuidanceMode` 新增 `POSITION_XY_VELOCITY_Z`，通信层发逐轴混合 `SET_POSITION_TARGET_LOCAL_NED`（忽略 z 位置、vx/vy 与加速度，只发 x/y 位置 + vz），与 POSCTL 共用 PX4 `PositionControl`；`test_drone` 的 `offboardHoverNoPos` 与 `descendAndHandoverNoPos` 改为 `streamer.setPositionXYVelocityZ(launch_x, launch_y, vz)`，删除这两处的程序侧水平 PD 与对应斜坡/限幅常量（爬升段仍保留 PD）；新增 `kEstimatorVelocityHoriz`/`kEstimatorPosHorizRel` 位与 `horizontalRelativePositionValid()`，悬停/降落每周期检查 `ESTIMATOR_STATUS`，光流失锁或 EKF 水平相对位置失效时立即中止并走 `safeAbort` 交 ALTCTL；z 测距速度环、对中/贴地判据、不自动上锁逻辑保持不变 |
| 2026-12-21 | 修复“配置允许 3.0 m 起飞高度、通信层测距只收 2.0 m”的不一致：`Communicator::kDownRangeMaxM` 设为 4.0 m（覆盖 3.0 m + 地面基准 + 裕量），MAVLink 下视测距分支对同 `time_boot_ms` 重复样本与单帧突变做合理性过滤（不通过不刷新新鲜度），7.7 m 级冻结值仍被上限拒绝；`captureGroundReference` 锁定 `ground_range_m` 后校验 `takeoff_altitude_m + ground_range_m + 0.10 ≤ 4.0 m`，不满足在地面报错退出 |
| 2026-12-21 | 取消回退降落强制上锁，消除离地提前停桨：`descendAndDisarmNoPos` 重命名为 `descendAndHandoverNoPos`，贴地判据触发后不再发 `MAV_CMD_COMPONENT_ARM_DISARM`（旧 `param2=21196` 会绕过 PX4 落地检测，下视测距单帧野值/基准漂移/落点高差可能在空中直接停桨），改为单次切 `ALTCTL`、停流退出，由遥控器确认落地后上锁；`communicate` 的 `sendArm(force)` 保留参数但注明 `test_drone` 不再使用强制上锁 |
| 2026-12-21 | 悬停/降落模式切换压缩为单次尝试、避免与遥控器抢模式：`offboardHoverNoPos` 删除悬停入口的第二次 `switchMode(OFFBOARD)`（原在 1 s 预推流后强切，会把遥控器刚切的模式抢回 OFFBOARD），入口模式非 OFFBOARD 直接退出；`tryEnterAutoLand` 只做一次 `switchMode(AUTO_LAND)`，不再 `NAV_LAND` 被拒/超时后重试；`safeAbort` 不再发 `NAV_LAND/AUTO_LAND`，模式已非 OFFBOARD 时只停流退出 |
| 2026-12-21 | 修复中断退出后遥控器无法切模式并接管：`safeAbort` 入口新增 `clearInterrupted()`，不再被 `g_interrupted` 让 `waitUntil/waitLanded/disarm` 第一行直接返回 false（旧逻辑 Ctrl+C 后什么都没做就退出，飞机留在 armed+OFFBOARD 停流并进入 offboard 失联 failsafe）；仍在 OFFBOARD 且空中时单次切 `ALTCTL` 后停流、把控制权交回遥控器（不自动降落、不强制上锁），地面已解锁未起飞则正常 `disarm` |
| 2026-12-20 | 降落改为优先自动：新增 `tryEnterAutoLand`/`finishAutoLand`；`--no-pos` 悬停后先发 `NAV_LAND`，被拒则尝试显式 `AUTO_LAND`，确认模式进入才停 OFFBOARD 推流并等待 PX4 落地/上锁；自动模式不可用时才回退光流相对位置 PD 保持的 OFFBOARD 下降。自动接管后若超时不中途回切，交给人工 |
| 2026-12-20 | `--no-pos` 不再丢弃光流相对定位：`selfTakeoff` 在 `--no-pos` 下也记录局部 `launch_x/y`，爬升/悬停加入水平 PD（位置误差 + 速度阻尼）；`descendAndDisarmNoPos` 下降前先对中，下降全程保持光流水平位置，近地限幅，贴地前停止下降并确认水平偏差/速度收敛后才强制上锁；光流局部 x/y 不可用时保留旧零速度退化路径 |
| 2026-12-20 | `test_drone` 高度源改为光流下视测距 `DISTANCE_SENSOR.current_distance`（cm→m）：`communicate` 同时接受 PX4 v1.15 朝下方向 25 和旧方向 8，完善距离遥测断线/过期失效；`GROUND_REF` 采样 `ground_range_m`，预检第 19 项改为 `distance_down_valid`，垂速仍取 `LOCAL_POSITION_NED.vz` |
| 2026-12-20 | 实机 `bottom_clearance=NaN` 后，定高标准改为主 EKF2 融合局部高度 `ALTITUDE.altitude_local`：`communicate` 新增 `getAltitudeLocal()`，`GROUND_REF` 改为采样起飞点 `altitude_local` 基准，预检第 19 项改为 `altitude_local_valid`；允许局部高度为负，但拒绝未收到、过期或 `NaN` |
| 2026-12-20 | `test_drone` 定高改为 `ALTITUDE.bottom_clearance`（EKF2 融合离地净空）：`communicate` 订阅并解析 `ALTITUDE`，新增 `getBottomClearance()`；`GROUND_REF` 改为采样起飞点净空基准，爬升/悬停/降落高度均用相对该基准的 `bottom_clearance`，并新增预检第 19 项 `bottom_clearance_valid` 与 `link.altitude_max_age_ms` |
| 2026-12-11 | 新增 `--no-pos` 无位置模式：预检只要求 attitude、自动启用 `--self-takeoff`、悬停只闭环高度、降落改 OFFBOARD 下降 + 贴地强制上锁；`sendArm` 增加显式 `force` 参数（默认仍为 0，不影响普通解锁/上锁） |
| 2026-12-11 | 无位置降落判据只用高度（0.12 m，硬兜底 -0.05 m），不再等垂直速度归零——旧判据会把飞机一路压到 -0.66 m |
| 2026-12-11 | 新增 `takeoff.climb_max_mps`（0.4）与 `takeoff.climb_accel_mps2`（0.4）；`selfTakeoff` 改为加速度受限的速度斜坡，垂速不再阶跃；`CLIMB` 日志打印 `cmd` 与限幅 |
| 2026-12-11 | 新增预检第 18 项 `position_valid`（EKF 收敛标志 + 按模式要求的全局位置）；`captureGroundReference` 入口复用同一判据，位置不可信时拒绝锁定 `ground_z` |
