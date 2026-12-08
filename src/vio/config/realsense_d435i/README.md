# Intel RealSense D435i 双目红外 + 内置 IMU VIO 配置

本目录保存 **Intel RealSense D435i（SN=`244222071697`，FW=`5.14.0`，IMU=`BMI085`）** 的 OpenVINS 标定与运行配置：

- **双目红外**：Infrared 1（左目 `cam0`）+ Infrared 2（右目 `cam1`），`848×480@30` Y8 全水平视场（`89.74°`）硬件去畸变全局快门，基线 `50.034 mm`，关闭红外散斑投射器（`emitter_enabled: false`），并限制自动曝光上限（`auto_exposure_limit_us: 8500`）与增益上限（`auto_gain_limit: 160`）以兼顾暗光纹理亮度并抑制运动模糊。
- **内置 IMU**：BMI085 陀螺/加计 `400 Hz`，在 `camera_server` 内按陀螺时间戳线性插值合成为统一 `CameraImuSample` 写入 V3 共享内存通道。
- **RGB 彩色**：`848×480` BGR8（独立传感器异步采集，按 `color_max_hz` 限频发布到 `/pure_uav_camera_color`，不阻塞双目红外 VIO）。

## 参数来源与后续精标定

- `kalibr_imucam_chain.yaml` 中的内参、双目外参（`T_cn_cnm1`）与相机-IMU 外参（`T_imu_cam`）均通过 `rs-enumerate-devices -c` 从实机工厂标定直接导出。
- 因 D435i 工厂导出的 `T_imu_cam` 旋转阵为单位阵，`estimator_config.yaml` 默认开启 `calib_cam_extrinsics: true` 与 `calib_cam_timeoffset: true`，由 OpenVINS 在线估计相机-IMU 安装偏角与固定时移。
- `kalibr_imu_chain.yaml` 使用 OpenVINS 官方 D435i 参考噪声初值；正式飞行前建议完成 Allan 方差标定与 Kalibr 双目-IMU 联合精标定，并更新 `config/vio.yaml` 中的 `imu_to_body_rpy` 与 `config/guidance-camera.yaml` 中的 `R_body_cam`。
- 如临时使用 USB 2.1 线回退至 `640×480@30`，请同步把 `kalibr_imucam_chain.yaml` 的 `resolution` 改为 `[640, 480]`、`intrinsics` 改为 `[385.722106933594, 385.722106933594, 323.364929199219, 234.790344238281]`。
