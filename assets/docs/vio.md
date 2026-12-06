# 单独启动 VIO

本文说明如何在**单个终端**内单独启动实时 VIO。`vio_live` 默认会自动启停同目录下的 `camera_server`，只运行相机采集、飞控 IMU 接收与 VIO 位姿估计，**不会启动目标检测、制导或任务控制**。

所有命令默认在**仓库根目录**执行。

---

## 1. 编译（如 `bin/` 下无产物）

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2 --target vio_live
```

（构建 `vio_live` 时会自动一并构建 `camera_server`。）

---

## 2. 启动前检查

运行前确认两份配置无误：

- `config/camera.yaml`：相机分辨率、帧率、深度开关、曝光/增益及 `vio_config_dir`（默认 `1920x1080@30`、开深度）。
- `config/driver.yaml`：飞控 IMU 请求间隔 `highres_imu_us`（默认 `5000` μs = 200 Hz）。

无硬件校验：

```bash
./bin/vio_live --check-config
```

---

## 3. 启动命令

### 推荐：使用一键脚本

自动启停 `camera_server`，并按时间戳把日志、轨迹和 IMU 保存到仓库根目录 `out/live_<时间戳>/`：

```bash
# 正式运行默认 640×480（等效 --fly：向飞控发送 MAVLink ODOMETRY，不开窗口）
bash scripts/run_vio_live.sh
bash scripts/run_vio_live.sh --fly

# 本地手持演示（不向飞控发送位姿，开实时窗口）
bash scripts/run_vio_live.sh --demo

# 切换到 1920×1080，使用匹配的标定
bash scripts/run_vio_live.sh -- --camera-config config/camera_1920x1080.yaml

# 调试模式：飞行模式 + 同步录制离线数据集 + 保存全量参数（out/live_<时间戳> 日志 + out/rec_<时间戳> 数据集）
bash scripts/run_vio_live.sh --debug

# 手持演示 + 调试
bash scripts/run_vio_live.sh --demo --debug
```

可按需叠加脚本选项（支持自由组合，例如 `--demo --static`）：

| 选项 | 作用 |
|---|---|
| `--static` | 改为静态初始化（先完全静止 ≥2 秒，再果断移动触发；重力方向更准），默认动态初始化 |
| `--fly` | 显式指定飞行模式（默认即开启）：向飞控发送 MAVLink `ODOMETRY` 且不开预览窗口 |
| `--demo` | 手持演示模式：不向飞控发送位姿并打开实时预览窗口 |
| `--debug` | 调试模式：自动录制离线数据集到 `out/rec_<时间戳>`，并把相机、驱动、估计器配置及 Git 状态、相关环境变量、完整命令行保存到 `<输出目录>/params/` 和数据集的 `params/`。可用 `-- --record DIR` 指定数据集位置 |
| `--duration S` | 运行 `S` 秒后自动退出，默认一直运行到手动停止 |
| `--out DIR` | 指定日志输出目录（相对仓库根目录），默认 `out/live_<时间戳>` |
| `-- <参数>` | `--` 之后的参数原样透传给 `vio_live`，如指定串口 `-- --serial /dev/ttyUSB0 --baud 921600`、录制数据集 `-- --record src/vio/datasets/run1`、复用外部相机服务 `-- --external-camera` |

### 日志磁盘预算

仓库根目录 `out/` 下按时间戳命名的 `live_` 日志和 `rec_` 数据集合计保留 **5 GB（5,000,000,000 字节）**。脚本在启动时、运行中每 15 秒和退出时检查实际磁盘占用，超限时按目录名里的时间戳从旧到新清理。同时间戳的日志和数据集一并清理。自定义命名或保存在其他目录的数据由使用者管理。

写入中的目录会保留到本次运行结束，单次长录制可能在运行中暂时超过预算。退出后继续按日期清理，单次录制本身超过 5 GB 时也会被回收。

### 或直接运行 `./bin/vio_live`

不走脚本、直接拉起程序（同样自动启停 `camera_server`，完整参数见 `./bin/vio_live --help`）：

```bash
./bin/vio_live --no-send --view   # 本地测试（不发飞控，开窗口）
./bin/vio_live                    # 正式运行（向飞控发送 ODOMETRY，不开窗口）
```

> 两者差别：`run_vio_live.sh` 是 `vio_live` 的封装脚本，默认同样向飞控发送位姿且不开窗口，但会自动按时间戳目录保存全套日志和轨迹、管理 5 GB 磁盘预算并支持 `--demo` / `--debug`；直接跑 `./bin/vio_live` 只写一份会被下次覆盖的轨迹文件。

---

## 4. 退出与结果查看

- **退出**：在终端按 `Ctrl-C`（`--demo` 预览窗口中也可按 `q` / `Esc`），`vio_live` 会自动停止并回收其启动的 `camera_server`。
- **结果分析**：脚本运行后会在 `out/<目录>/` 生成 `pose.csv`、`traj.tum`、`traj_safe.tum`、`imu.csv` 和 `console.log`（使用 `--debug` 时还会额外生成 `<输出目录>/params/` 参数快照以及配套的 `out/rec_<时间戳>/` 离线数据集），可用以下命令分析：
  ```bash
  python3 src/vio/scripts/analyze_live.py out/<目录>
  ```

---

## 5. 注意事项

1. **串口独占**：`vio_live` 与 `bin/main` 或地面站不能同时占用同一个飞控串口；设备名不是 `/dev/ttyACM0` 时请通过 `--serial` 指定。
2. **复用外部相机服务**：如果已手动启动 `camera_server`，请给 `vio_live` 传 `--external-camera`（脚本用 `-- --external-camera`），仅连接而不重复启停。
3. **相机参数位置**：在当前使用的相机配置文件中修改曝光、增益、测光和深度开关。默认文件为 `config/camera.yaml`。
4. **更多文档**：详见 [src/vio/README.md](../../src/vio/README.md) 与 [camera-ipc.md](app/camera-ipc.md)。
