# AR0234 双目 + 内置 IMU 的 VIO 配置

本目录为 **ELP AR0234 双目全局快门相机（32e4:e234）+ 内置 ICM-42688-P IMU** 的 OpenVINS 标定与运行配置，参数已从 `calibration_for_vio/stereo_imu/vio_out/ar0234_stereo/` 迁入，完整标定溯源见 [`PROVENANCE.json`](./PROVENANCE.json)。

## 标定摘要

- 图像规格：双目 `1920×1200@30fps`（`pinhole-radtan`），`estimator_config.yaml` 中开启 `downsample_cameras: true`（OpenVINS 自动将图像与内参缩放到 `960×600`、`fx ≈ 297.6 px`）
- 双目基线：`62.263 mm`（`cam1.T_cn_cnm1` 闭合误差 `3.33e-16`）
- 外参约定：`kalibr_imucam_chain.yaml` 直接提供 OpenVINS 约定的 `T_imu_cam`（`cam0` 与 `cam1`），无需再取逆
- 硬件同步与时移：`timeshift_cam_imu ≈ +5.58 ms`（`cam0: 0.005579 s`、`cam1: 0.005595 s`），`calib_cam_timeoffset: false`（配合 `config/vio.yaml` 的 `online_timeoffset: false`）
- 内置 IMU：采样率 `301.06 Hz`，当前保留 Allan 实测原值（`inflation=1.0`），已将导出的 YAML 锚点展开为显式矩阵以兼容 `cv::FileStorage`

## 数据链路

相机 UVC 单流 `4000×1200@30fps MJPG`，帧布局：

```
x ∈ [0, 160)      160px 数据条：192B = 16B 帧头(曝光起止) + 11 组 16B IMU
x ∈ [160, 2080)   左目 1920×1200
x ∈ [2080, 4000)  右目 1920×1200
```

`camera_server`（`config/camera.yaml`）解出左右目灰度 + 11 组 IMU + 曝光中点，通过共享内存 V3 通道发给 VIO。VIO 端直接使用相机内置 IMU 与设备硬件时钟（`DeviceClock`），飞控 IMU 仅用于建飞控时钟映射与 ZUPT 解锁状态。

## 上机运行期待复核参数

- `kalibr_imu_chain.yaml`：当前为 Allan 原值；飞行旋翼振动由 `Propagator::estimate_vibration_noise` 自适应膨胀，若上机出现零偏温漂跟踪慢或卡方拒收，可先将 `gyroscope_random_walk` 放大 5~10×（约 `3.6e-6 ~ 7.1e-6`），必要时将白噪声密度放大 5~10×。
- `zupt_max_disparity` / `init_max_disparity` / `zupt_max_omega_deg` / `zupt_max_acc_dev`：按 ICM-42688-P 与 `960×600` 降采样尺度实测复核。
- `up_msckf_sigma_px` / `up_slam_sigma_px`：按实机重投影残差微调。
- `config/vio.yaml` 中的 `imu_to_body_rpy` 与 `config/guidance-camera.yaml` 中的 `R_body_cam`：装机后需按实际安装姿态更新。
