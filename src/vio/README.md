# VIO

基于仓库内的 OpenVINS，用 **AR0234 UVC 全局快门双目图像 + 帧内嵌 ICM-42688-P IMU** 估计位姿；运行不依赖 ROS。
机载 `main` 集成 VIO，`vio_bench` 用于纯相机台架测试与录制回放（不依赖飞控），`vio_live` 用于实时联调并向飞控发送位姿，`vio_offline` 用于离线数据集回放。

- `apps/`：实时（`vio_live`）、纯相机台架（`vio_bench`）、离线（`vio_offline`）入口；`src/` 和 `include/`：估计器与运行时。
- `config/`：运行参数和相机／IMU 标定链，默认使用 `ar0234_stereo/`（`960×600@30` 双目 + 301 Hz 内嵌 IMU）。
- `scripts/`、`tools/`、`tests/`：启动、分析和测试；`third_party/open_vins/` 为构建依赖。

相机内参、相机–IMU 外参、IMU 噪声和加速度标定工具已迁至 `calibration_for_vio`。
本仓库保留运行所需的标定 YAML，构建和部署不需要标定工具或额外应用补丁。

## 编译

依赖 C++17、Eigen3、OpenCV 4、Boost filesystem/date_time、Ceres；实时构建使用仓库内的 MAVLink 头文件（不再依赖 Orbbec SDK 或 librealsense2）。
从仓库根目录运行：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2 --target main camera_server vio_bench vio_live vio_offline
```

产物位于 `bin/`。只构建 VIO 时也可用 `cmake -S src/vio -B build/vio`，产物位于 `build/vio/bin/`。
独立构建可用 `-DPURE_VIO_BUILD_LIVE=OFF` 跳过实时目标；实时运行仍需要整仓构建的 `camera_server`。
若独立构建以前使用了旧源码路径，请换一个构建目录，不能复用旧 CMake 缓存。

## 运行

机载启动与相机参数见 [相机服务接入](../../assets/docs/app/camera-ipc.md)。从仓库根目录运行：

```bash
# 纯相机台架测试（不依赖飞控串口，直接吃 AR0234 双目 + 内置 IMU）
./bin/vio_bench --static-init
./bin/vio_bench --static-init --record     # 同步录制到 out/rec_<时间戳>
./bin/vio_bench --replay out/rec_<时间戳>  # 离线回放录制数据

# 实时 VIO（默认使用 AR0234 双目 + 内置 IMU，自动启停 camera_server）
bash scripts/run_vio_live.sh --cpu -- --no-send  # 纯测 VIO，不发飞控也不占串口
bash scripts/run_vio_live.sh --cpu               # 飞行模式，向飞控发送 ODOMETRY
bash scripts/run_vio_live.sh --gpu               # GPU 金字塔 + 双向光流（双目时自动回退 CPU）
bash scripts/run_vio_live.sh --debug             # 飞行模式 + 同步录制 out/rec_<时间戳> + 全量参数快照
```

实时脚本默认向飞控发送位姿且不开预览窗口（等同 `--fly`；手持演示请加 `--demo`），输出和录制路径相对仓库根目录。按时间戳命名的 `out/live_*` 和 `out/rec_*` 共享 5 GB 磁盘预算，超限按日期清理，详见[日志磁盘预算](../../assets/docs/vio.md#日志磁盘预算)。

`--cpu` 明确关闭 OpenCL 和两个 GPU 开关，覆盖继承的环境设置。`--gpu` 请求在 GPU 上构建并缓存前后帧的图像金字塔及 Scharr 梯度，执行带陀螺预测初值的正向 LK、反向 LK 和一致性筛选；只取回点坐标和有效标记。CPU 继续执行 CLAHE、FAST、RANSAC 和估计器后端。`--gpu-clahe` 在此基础上额外请求 GPU CLAHE，便于分别衡量增强和光流的收益。三个模式都可与 `--demo`、`--duration`、`--debug` 叠加，不改变已有的位姿发送规则。

GPU 光流是可选实验路径，目前支持单相机单目输入。它使用项目内的 buffer OpenCL 内核，显式传入初值，复用两个方向的金字塔；每个特征点使用 64 个 work item，local memory 为 768 B，不依赖 FP64、图像采样器或浮点原子操作。它与 CPU LK 的浮点/插值实现存在差异，不能保证轨迹逐位相同。GPU 不可用、内核编译失败或执行报错时，打印 `[VIO] OpenCL KLT fallback to CPU: ...`，并从原始预测初值重跑 CPU 光流；必要时补建 CPU 金字塔。多相机/双目输入也会明确回退 CPU。

日志出现 `[VIO] OpenCL KLT executed on ...` 才表示项目内核已经提交并完成结果回读；仅看到启动脚本的“请求使用”不能视为 GPU 已运行。`[VIO perf]` 每两秒输出最近最多 600 帧的 `feedImage` 平均、P50、P95 耗时，包含跟踪、后端与 GPU 等待/回读，不包含相机采集、队列等待和显示。首轮 GPU 包含内核编译开销；比较稳定后的窗口，并同时观察帧率、位姿年龄和健康状态。开启 GPU 不保证提速。

GPU 模式优先使用环境变量 `OPENCV_OPENCL_RUNTIME` 指定的运行库，否则查找系统 PowerVR 库和当前用户在 `/tmp/tmp.*/root/usr/lib` 解包的库；找到后自动补齐同目录的依赖库路径。没有找到 PowerVR 库时交由系统 OpenCL 运行库处理。依赖临时目录时，清理该目录或重启后需要重新提供运行库。启动时打印运行库路径，`run_meta.txt` 记录所请求的 OpenCL 设置，实际执行或回退以运行日志为准。

直接运行 `vio_offline` 时，使用 `PURE_VIO_OPENCL_KLT=1` 开启同一条 GPU 光流路径；`PURE_VIO_OPENCL_CLAHE=1` 独立控制 CLAHE。需要同时设置可用的 OpenCL 运行库和 `OPENCV_OPENCL_DEVICE=:GPU:`。实时脚本会根据参数显式设置这两个开关。

GPU 数值回归可在已配置好 PowerVR 运行库的板端执行：`cmake --build build --target test_opencl_klt -j2` 后运行 `./bin/test_opencl_klt`。该测试检查奇数尺寸的金字塔、Scharr、已知位移、较大位移的预测初值、缓存复用、遮挡和越界剔除；无 OpenCL GPU 时返回 77（CTest 标记为跳过）。

在线默认使用 `config/camera.yaml`（AR0234 UVC 双目 `960×600@30` + 内置 ICM-42688-P IMU，标定目录 `src/vio/config/ar0234_stereo`）。
在 `config/camera.yaml` 中调整设备路径、帧率或 `color_max_hz`（纯 VIO 设 `0` 省 CPU，开启目标检测时设为 `5~10`）。在 `config/driver.yaml` 中配置飞控串口。
实时入口可分别用 `--camera-config` 和 `--driver-config` 指定其他配置文件；离线回放仍按数据集选择 `--config-dir`。
分析工具的 Python 依赖见 [requirements.txt](requirements.txt)；RViz 另需 ROS 2。
使用直采曝光诊断时，将 `VIO_CALIBRATION_REPO` 指向 `calibration_for_vio` 的仓库根目录，并先停止相机服务。

## 时间戳

在线估计器输入、`VisionPose.timestamp_us`、`ODOMETRY.time_usec` 和录制数据统一使用主机 Unix 微秒。
相机和 IMU 先对齐飞控采样时基，再转换；超时和心跳仍使用单调时钟。离线回放沿用数据集的时间戳。
参见 [系统时间基](../../assets/docs/decisions/0005-time-base.md) 和 [实时调试笔记](LIVE_DEBUG_NOTES.md)。
