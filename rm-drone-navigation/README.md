# RMUC2025地图（旧地图） 无人机仿真

[观看 Gazebo 装甲板任务实录](demo/rmuc2025-armor-contact.mp4)。录像来自同一轮 RMUC2025 仿真，展示起飞、盘旋测绘、飞向靶区、视觉锁定红色装甲板、接触、后撤和降落停桨。接触出现在约 `00:39`，以原速播放。测绘等长耗时段已标明加速。Gazebo 接触记录确认了防撞条和模拟装甲板接触，该轮无其他异常接触。

## 构建核心库

在 Ubuntu 上安装 C++ 构建工具、CMake 和 Eigen，然后在克隆后的仓库根目录运行。构建会生成 `librm_drone_navigation.a`。库包含深度投影、坐标变换、占据地图、避障、A*、重规划和轨迹处理，接口位于 `include/rm_drone/`。

```bash
sudo apt install build-essential cmake libeigen3-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
```

## 启动比赛场地

在 Ubuntu 22.04 或 24.04 上安装 Gazebo Harmonic（Gazebo Sim 8），然后在仓库根目录运行。场地 STL 与 SDF 已随仓库提供。 [Gazebo Harmonic 安装说明](https://gazebosim.org/docs/harmonic/install_ubuntu/)

```bash
./scripts/run_rmuc2025.sh
```

有桌面时，Gazebo 从场馆内的高视角打开。无桌面时使用 `./scripts/run_rmuc2025.sh --headless`，需要可用的 EGL 渲染环境。两种模式都会运行场内固定 RGB-D 相机。

## 导出比赛场地深度点云

保持场地运行，在另一个终端安装 Gazebo 开发库并构建点云工具。此处也需要上文安装的构建工具和 Eigen。工具将场景相机的深度图投影为光学坐标系下的点云 CSV。第一个参数可指定输出路径，默认写入 `rmuc2025-depth.csv`。

```bash
sudo apt install libgz-transport13-dev
cmake -S . -B build -DRM_DRONE_WITH_GAZEBO=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
./build/rmuc2025_depth_snapshot
```

## 项目进度与已知问题

原型在 Gazebo、PX4 SITL 和 OpenVINS 中完成了起飞、建图、导航、视觉搜索与对准、模拟装甲板接触、撤离和降落。失败轮次曾出现异常接触、导航中止或 Gazebo 退出故障。项目停在仿真验证阶段。可运行入口是场地和点云采集，核心库保留供外部估计器接入的 OpenVINS 位姿接口。

1. **依赖额外视觉特征。** 起飞点、场地沿途和模拟基地附近都可能缺少稳定纹理。历史实验需要加地面纹理和特征板，部分区域还需要用纹理板围出能稳定跟踪的视野。
2. **起飞后定位与测绘耗时。** 原型起飞后需要多处盘旋测绘才开始导航。最终通过的历史轮次中，这一阶段耗时约 183 秒仿真时间，之后才飞向基地并搜索目标。
3. **调试交互有限。** 原型主要靠命令行、配置和离线日志排查。在线查看定位质量、地图和任务阶段，以及暂停后分步检查，都不方便。

场地源自深北莫北极熊 RMUC2025 仿真模型
