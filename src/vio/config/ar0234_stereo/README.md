# AR0234 双目 + 内置 IMU 的 VIO 配置（骨架）

这个目录是给 **ELP AR0234 双目全局快门相机（32e4:e234）+ 内置 ICM-42688-P** 用的
OpenVINS 配置。代码链路已经通了，**缺的是标定数字**——本目录里所有 `TODO` 都要用
`calibration_for_vio/stereo_imu` 的结果替换。

## 数据从哪来

相机 UVC 单流 4000×1200@30fps MJPG，帧布局：

```
x ∈ [0, 160)      160px 数据条：192B = 16B 帧头(曝光起止) + 11 组 16B IMU
x ∈ [160, 2080)   左目 1920×1200
x ∈ [2080, 4000)  右目 1920×1200
```

`camera_server` 解出左右目灰度 + 11 组 IMU（300Hz）+ 曝光中点，通过共享内存 V3
通道发给 VIO。VIO 端**不再使用飞控 IMU 做估计**，飞控 IMU 只用于建立时钟映射和
ZUPT 的解锁状态。

## 填写清单（按顺序）

| 步骤 | 命令（在 calibration_for_vio 仓库） | 产出 | 填到哪个字段 |
|---|---|---|---|
| 1 | `record_ar0234_bag.py --mode imu --duration 7200` → `calib_imu.py` | `imu.yaml` | `kalibr_imu_chain.yaml` 的 4 个噪声项 |
| 2 | `record_ar0234_bag.py --mode imu`（六面法）→ `calib_imu.py --accel-bag` | `Ta/Tw/Tg` | `kalibr_imu_chain.yaml` 的 `Ta/Tw/Tg` |
| 3 | `record_ar0234_bag.py --mode stereo --yuyv` → `calib_stereo.py --lens-model auto` | `stereo-camchain.yaml` | `kalibr_imucam_chain.yaml` 的 cam0/cam1 内参、畸变、`cam1.T_cn_cnm1` |
| 4 | `record_ar0234_bag.py --mode stereo_imu`（3~5 组）→ `calib_stereo_imu.py` | `T_cam_imu` + `timeshift` | `kalibr_imucam_chain.yaml` 的 cam0 `T_imu_cam`、`timeshift_cam_imu`；cam1 用刚体链 `T_cam1_imu = T_c1_c0 @ T_cam0_imu` |
| 5 | `fuse_sessions.py --sessions ...` | 融合后的链 | 覆盖上面 3、4 的结果 |
| 6 | `export_openvins.py --template-config <本目录>` | 完整 OpenVINS 配置 | 直接生成，或手工抄进本目录 |

> 也可以让 `export_openvins.py --output` 直接生成到本目录：它支持 `use_stereo: true`、
> `max_cameras: 2`，与这里的 `estimator_config.yaml` 结构一致。

## 还没填好时会怎样

- `ShmCameraSource` 启动时会检查 cam0 内参：fx/fy 必须有限且 > 0，否则直接报错退出
  （避免拿全 0 内参跑出一个看起来"正常"的错误轨迹）。
- 所以：**没填完就别启动 VIO**，报错信息会提示哪个字段没填。

## 参数不是标定值，但需要根据新硬件重调（标定完再动）

- `zupt_max_disparity` / `init_max_disparity`：像素量，必须按 1920 宽重算
  （原 640 宽配置里的 0.7 / 10 不能直接搬）。
- `zupt_max_omega_deg` / `zupt_max_acc_dev`：按 ICM-42688-P 的实际噪声重定。
- `up_msckf_sigma_px` / `up_*_chi2_multipler`：按标定后的重投影误差定。
- `num_pts: 600`（每目 300）、`downsample_cameras: true`（2000×600 → 每目 1000×600）
  是性能基线，可调。
