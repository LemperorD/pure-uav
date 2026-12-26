# sim_height: 高台 + 障碍物 + 斜坡 + 下视激光 PX4 SITL 闭环仿真

用于在 Gazebo Sim 7 + PX4 SITL（v1.15.0）物理闭环中验证**多高度参考解耦架构**（世界高度 $Z_w$ / 局部离地高度 $H_{\text{agl}}$ / 估计地形高度 $Z_g$ / 平台相对高度 $H_{\text{deck}}$），并与“飞控直接融合下视测距”的错误做法做实飞对照。

## 场景地形（沿 +X / 东方向）

世界文件：[worlds/height_arena.sdf](worlds/height_arena.sdf)，机型：[models/x500_lidar/model.sdf](models/x500_lidar/model.sdf)（PX4 `x500` + 下视 50 Hz 1D 激光 `lidar_down`）。

| X 区间（ENU 东向） | 地形 | 真实高度 $Z_g$ | 验证重点 |
|---|---|---|---|
| `[-1.5, +1.5] m` | 机库高台（蓝色） | `1.50 m` | 平台相对起飞 (`DECK_RELATIVE`) + 出库前平滑交接 |
| `(+1.5, +4.8) m` | 平地 | `0.00 m` | 飞出高台边缘 (`STEP_DOWN -1.50 m`)，验证不掉高 |
| `[+4.8, +7.2] m` | 障碍箱（橙色） | `0.80 m` | 表面突变识别 (`STEP_UP +0.80 m` / `STEP_DOWN -0.80 m`) |
| `(+7.2, +9.2) m` | 沟槽平地 | `0.00 m` | 地面回落绝不盲目下降 |
| `[+9.2, +13.2] m` | 连续缓坡（黄色） | `0.00 → 1.20 m` | 自适应 1D KF 斜坡跟踪 (`SLOPE`) + 最小净空保护 (`CLEARANCE_GUARD`) |
| `[+13.2, +16.2] m` | 远端高台（绿色） | `1.20 m` | 激光闭环异地高台降落 (`DECK_RELATIVE`) |

## 快速开始

> 首次拉取分支后请先编译仿真桥接工具（不提交 ELF 二进制）：
> ```bash
> ./sim_height/build_sim_tools.sh
> ```
> 已归档的三份实飞对比图位于 [results/](results/)（`comparison.svg`、`rmuc_stage4_abcd.svg`、`rmuc_strike_compare.svg`）。

### 1. 一键跑 A/B 实飞对比（推荐，自动出 SVG 曲线图）

```bash
./sim_height/start_sitl.sh --run compare
```

依次执行两轮真实 PX4 SITL 飞行，并在 `sim_height/logs/comparison.svg` 生成对比图：
1. `multi_ref`：`EKF2_RNG_CTRL=0` + 机载 `HeightEstimator` + 状态机（`DOCK_TAKEOFF -> HANDOVER_HOLD -> EXIT_DOCK -> CRUISE_COURSE(CLEARANCE_GUARD) -> LAND_REMOTE_PAD`）
2. `px4_rng_fusion`（对照组）：向 PX4 注入 `DISTANCE_SENSOR` 并设 `EKF2_RNG_CTRL=2, EKF2_HGT_REF=2`，复现飞出 1.50 m 高台时一头栽地的经典翻车现象。

### 2. 打开 Gazebo 3D 界面边看边飞

```bash
# 单终端直接带 3D 界面跑 multi_ref
./sim_height/start_sitl.sh --gui --run multi_ref

# 或者开 3D 界面跑仿地模式（TERRAIN_FOLLOW）
./sim_height/start_sitl.sh --gui --run terrain_follow

# 或者开 3D 界面亲眼看对照组飞出高台栽地
./sim_height/start_sitl.sh --gui --run px4_rng_fusion
```

### 3. 交互模式（方便接入 `pure-uav` 原生 C++ 程序）

```bash
# 终端 1：启动 Gazebo 3D + PX4 SITL + gz_lidar_bridge + 伪串口 /tmp/rm_px4_mavlink
./sim_height/start_sitl.sh --gui --pty

# 终端 2：运行 Python 实验脚本，或直接运行 pure-uav 原生 C++ 程序（复用 config/driver_sim.yaml 的 /tmp/rm_px4_mavlink 与 UDP 14542）
python3 sim_height/run_height_experiment.py --mode multi_ref
```

## 文件说明

- `gz_lidar_bridge.cpp`：订阅 Gazebo 下视激光和真值位姿，一路发 `pure-uav` 原生 8 字节小端 `RMLD` UDP 包到 `14542` 端口（兼容 `Communicator::distanceLoop()`），一路发真值 JSON 到 `14543` 端口。
- `height_estimator.py`：`HeightEstimator`（姿态补偿、自适应 1D KF 地形估计、边缘突变检测、测距冻结兜底）与 `HeightReferenceManager`（4 种高度控制模式）。
- `run_height_experiment.py`：PX4 SITL OFFBOARD 闭环任务状态机与 CSV 记录器。
- `plot_results.py`：零依赖纯 Python SVG 曲线绘图工具。

---

## RMUC2025 无 GPS + 真实 OpenVINS VIO + 光流 + 四组高度对照（阶段 1~4）

基于官方 RMUC2025 赛场 [rmuc2025_px4.sdf](worlds/rmuc2025_px4.sdf) 与统一传感器机型 [x500_rm_full/model.sdf](models/x500_rm_full/model.sdf)（640×360 双目+深度+RGB + 50 Hz 下视激光 + 50 Hz 光流），全程**彻底关闭 GPS 与磁力计**（`SENS_EN_GPSSIM=0, EKF2_GPS_CTRL=0, EKF2_MAG_TYPE=5`），运行仓库原生 `bin/main` 真实双目 OpenVINS VIO 闭环。

```bash
# 阶段 2：纯真实 OpenVINS 无 GPS 往返基线（可加 --gui 开 3D 界面）
./sim_height/start_rmuc.sh --run vio_baseline --gui

# 阶段 3：真实 OpenVINS + 50 Hz 下视光流双源并飞（可加 --blackout 22 4 测 VIO 断流 4 秒）
./sim_height/start_rmuc.sh --run of_vio_test --gui

# 阶段 4：一键跑完 A / B / C / D 四组全量实飞对照 + 自动输出四组叠加对比图
./sim_height/start_rmuc.sh --run stage4_all --vio-z-drift 0.020 --baro-downwash 0.30

# 或单跑其中某一组并开 3D 观看（例如 Group D 方案二联合偏置估计）
./sim_height/start_rmuc.sh --gui --run group_d --vio-z-drift 0.020
```

最新四组叠加对比图：`sim_height/logs_rmuc/rmuc_stage4_abcd.svg`。

---

## RMUC2025 中心塔高落差 + 实时 YOLO26n (`bin/detect_rt`) + 物理装甲板撞击往返

在官方 RMUC2025 赛场对角航线 [rmuc2025_strike.sdf](worlds/rmuc2025_strike.sdf) 上进行全链路对抗验证：
- **高落差航线**：西北停机坪 `(2.0, 13.3, Z=1.30 m)` → `0.20 m` 谷地 → 翻越 `2.98~3.45 m` 中心高塔 → 俯冲至红方前哨站 `(21.0, 5.5, 装甲板中心 Z=1.35 m)` → 撞击回退再次翻越中心塔 → 激光引导返航降落西北机库。
- **真实视觉与物理碰撞**：运行仓库原生 `bin/detect_rt`（`assets/models/yolo26n.onnx`）闭环视觉伺服对准；装甲板内置 Gazebo `armor_contact` 刚体碰撞传感器；机型 [x500_rm_full/model.sdf](models/x500_rm_full/model.sdf) 配备对称 TPU 前鼻撞击保险杠。
- **完整融合方案（`full_fusion`）**：真实 OpenVINS 双目 VIO + 50 Hz 下视光流（`EKF2_OF_CTRL=1`）+ `EKF2_RNG_CTRL=0` + `JointBiasHeightEstimator`（速度耦合斜坡判据 + 方案三高程地图平坦区先验锚点 + 打击/撞击 `1.5 s` 偏置冻结）+ 下视激光地形相对导航（TRN 中心塔东/西沿落差与西北机库沿检测）。

```bash
# 一键运行 full_fusion vs pure_vio_strike A/B 对比并生成对比图
./sim_height/start_rmuc_strike.sh --run compare --vio-z-drift 0.020

# 打开 Gazebo 3D 界面实时观看全链路翻塔 + YOLO 视觉锁定 + 物理撞击 + 返航落库
./sim_height/start_rmuc_strike.sh --gui --run full_fusion --vio-z-drift 0.020

# 单独观看纯 VIO 对照组在同等漂移下的表现
./sim_height/start_rmuc_strike.sh --gui --run pure_vio_strike --vio-z-drift 0.020
```

最新 A/B 对比图：`sim_height/logs_strike/rmuc_strike_compare.svg`。


