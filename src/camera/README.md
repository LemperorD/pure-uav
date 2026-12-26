# camera_server：AR0234 UVC 双目 + 帧内嵌 IMU 采集服务

本目录提供唯一相机采集入口 `camera_server`，通过 Linux V4L2/MMAP 采集 **AR0234 全局快门 UVC 双目相机（4000×1200@30 MJPG，含左侧 160 px 内嵌 ICM-42688-P IMU 数据条）**，并经 V3 POSIX 共享内存分发到两条独立通道：

```text
AR0234 UVC → camera_server → /pure_uav_camera_vio   → main / vio_live / vio_bench（左右目灰度 + 11 组内嵌 IMU + 曝光中点）
                           → /pure_uav_camera_color → detect_rt（可选按 color_max_hz 限频解码的 BGR 图）
```

> 本分支已移除 Orbbec 与 Intel RealSense 后端，仅保留 AR0234 UVC 后端（`camera.backend: uvc`）。

## 1. 原始帧布局

```text
4000×1200 MJPG = 左侧 160 px 数据条（曝光起止 + 11 组 IMU）+ 左目 1920×1200 + 右目 1920×1200
```

默认配置 [config/camera.yaml](../../config/camera.yaml) 开启 `decode_scale: 2`（MJPG 1/2 IDCT 直接解半分辨率），输出 `960×600@30` 双目灰度 + 内嵌 ~301 Hz IMU，与 `src/vio/config/ar0234_stereo` 标定严格匹配。

## 2. 配置校验与测试

```bash
# 查看设备路径（确认与 config/camera.yaml 中的 camera.device 一致）
ls -l /dev/v4l/by-id/
v4l2-ctl --list-devices

# 无硬件配置校验
./bin/camera_server --check-config

# UVC 帧解码与共享内存回归测试
./bin/test/test_uvc_camera
```

> 纯 VIO 测试时 `channels.color_max_hz` 保持 `0` 可省去彩色解码开销；启用 `detect_rt` 目标检测时改为 `5`~`10`。
