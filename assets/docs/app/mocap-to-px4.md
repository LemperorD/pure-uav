# Orange Pi 动捕定位桥接

动捕服务器把 `udp_receiver.py` 使用的 UDP JSON 发到 Orange Pi。`scripts/mocap_to_px4.py` 在板上选取本机对应的刚体，经串口向 PX4 发送 MAVLink 2 `ODOMETRY`。板端可独立运行，无需 ROS。

## 在 Orange Pi 上运行

在项目根目录执行。预览只打开 UDP，Python 3.8 或更新版本即可。下面的 `5000`、`drone_0`、`flu` 都是示例，按动捕服务器的发送端口、刚体名称和实际轴向填写。

```bash
python3 scripts/mocap_to_px4.py --port 5000 --rigid-body drone_0 \
  --world-frame flu --body-frame flu --dry-run
```

把动捕发送目的 IP 配成 Orange Pi 的 IP。建议先拆桨，依次沿动捕的三个轴移动机体，核对日志中的换算值与米制尺度。`--rigid-body` 精确匹配名称。原脚本的尾号选择行为可用 `--drone-id 0` 复用，范围为 0～10。尾号有歧义时请使用完整名称。可用 `--source-ip` 限定动捕发送端的 IPv4 地址。

确认数据后，在板上装串口依赖并启动发送。

```bash
python3 -m venv .venv-mocap
.venv-mocap/bin/python -m pip install pymavlink pyserial
.venv-mocap/bin/python scripts/mocap_to_px4.py --port 5000 --rigid-body drone_0 \
  --world-frame flu --body-frame flu --serial /dev/ttyS2 --baud 1500000
```

串口和波特率默认取仓库 [driver.yaml](../../../config/driver.yaml) 当前配置。按实际接线、设备名、权限和 PX4 对应 MAVLink 端口配置核对。运行前停掉占用同一串口的 `main` 或 `vio_live`。脚本发送板端心跳，收到 PX4 飞控心跳后才发送位姿。`--fcu-sysid` 可限定飞控的 system ID。

## 本地录制

加 `--record` 将收到的动捕 UDP 包保存到 Orange Pi 项目根目录的 `out/`。转发和 `--dry-run` 预览都可以录制。下面用端口 `9999` 和刚体 `drone1` 启动，坐标轴参数按现场设置填写。

```bash
.venv-mocap/bin/python scripts/mocap_to_px4.py --port 9999 --rigid-body drone1 \
  --world-frame flu --body-frame flu --record
```

脚本自动创建 `out/`。文件名包含刚体名和 Orange Pi 本地启动时间，精确到微秒，例如 `out/mocap_drone1_20261130_143022_123456.jsonl`。每次录制创建新文件。JSONL 文件每行对应一个收到的 UDP 包，记录板端 Unix 和单调时钟的接收时间（纳秒）、发送端 IP 与端口，以及 `payload` 中的原始 UTF-8 文本。解析 `payload` 可取出原始帧号、动捕时间戳和 `rigid_bodies`。无法按 UTF-8 解码的包以 `payload_base64` 保留。录制应用 `--source-ip` 过滤，保留通过来源检查的所有包，包括其他刚体、重复帧和无效帧。运行中遇到写入故障时，脚本会报错并停止录制，桥接继续运行。

## 数据对齐

UDP `rigid_bodies[]` 内需要 `name`、`x/y/z`（毫米）、`qx/qy/qz/qw`。四元数沿用参考脚本的语义，表示刚体坐标到动捕世界坐标的旋转。至少提供 `timestamp`（毫秒）或 `frame_no` 供帧排序。脚本丢弃重复帧、乱序帧和无效坐标。目标刚体从包内消失时暂停发送。若动捕重启造成时间戳或帧号回退，确认动捕坐标原点后重启桥接脚本。

| `--world-frame` | 输入世界轴 | PX4 本地位置，米 |
|---|---|---|
| `flu` | 前、左、上 | `x/1000, -y/1000, -z/1000` |
| `frd` | 前、右、下 | `x/1000, y/1000, z/1000` |
| `enu` | 东、北、上 | `y/1000, x/1000, -z/1000` |

`--body-frame` 单独描述刚体的轴向，`flu` 为前左上，`frd` 为前右下。脚本同时换算四元数的世界系和机体系并按 `w,x,y,z` 打包。位置沿用动捕原点，输出 `frame_id=LOCAL_FRD`、`child_frame_id=BODY_FRD`。速度、角速度和协方差为未知值 `NaN`。`estimator_type=VISION` 供 PX4 发布到 `vehicle_visual_odometry`，`quality=0` 表示未知。

默认以 Orange Pi 的 UDP 接收时刻作为测量时间，飞控通过 `TIMESYNC` 对齐板端单调时钟。若确认 `timestamp` 是 Unix 毫秒且动捕服务器与 Orange Pi 已对时，可加 `--timestamp-source unix-ms` 使用采样时刻，并通过 `--max-age-ms` 控制最大包龄。默认最大包龄为 200 毫秒。此模式会丢弃过期及时间戳在未来的包，接收时刻模式无法判断 UDP 到板前的延迟。

## 飞控侧确认

在 PX4 控制台用 `listener vehicle_visual_odometry` 检查位置和姿态是否按预期更新。要让 EKF2 使用定位，按实机固件版本配置 `EKF2_EV_CTRL` 的外部水平位置融合和需要的垂直位置融合。保持外部速度融合关闭，并确认噪声配置可处理未知协方差。再核对 `vehicle_local_position`、外部视觉融合状态和延迟。已有的 [PX4 台架检查流程](uav-vio-bench-checklist.md) 提供参数与日志检查项。
