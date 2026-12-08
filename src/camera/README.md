# camera_server：Orbbec、UVC 与 Intel RealSense 相机采集

本目录提供统一的相机采集入口 `camera_server`，把一次采集拆成两条 POSIX 共享内存通道：

```text
相机 → camera_server → /pure_uav_camera_vio   → main / vio_live / vio_bench
                    → /pure_uav_camera_color → detect_rt
```

Orbbec、UVC 与 Intel RealSense 共用同一套 `CameraFrames` 和 V3 共享内存协议，区别只在设备初始化、彩色编码、双目/IMU 和深度能力。

## 1. 三种相机后端

| 项目 | Intel RealSense D435i（`intel` 分支默认） | Global Shutter UVC (AR0234) | Orbbec Gemini Max |
|---|---|---|---|
| 配置中的后端 | `camera.backend: realsense` | `camera.backend: uvc` | `camera.backend: orbbec`，未填写时默认值 |
| 配置文件 | `config/camera.yaml` | `config/camera-ar0234.yaml` | — |
| 设备管理 | `librealsense2`（支持 `serial_number` 指定） | `camera.device`（`/dev/videoN` 或 `by-id`） | Orbbec SDK 管理 |
| 典型采集模式 | 双目红外 `848×480@30` Y8（全视场 + 8.5ms AE 上限）+ RGB `848×480` BGR8 + 400Hz IMU | `4000×1200@30` MJPG（半分辨率 `960×600` 双目） | `1920×1080@30` |
| 灰度输出 | `ir_stereo`（IR1+IR2 全局快门）/ `ir_left` / `color` 转灰度 | `CV_8UC1`，与所选视图同尺寸 | `CV_8UC1`，与彩色原图同尺寸 |
| 彩色通道编码 | 独立 RGB 传感器 `BGR8`（按 `color_max_hz` 限频；设为 `0` 时关闭 RGB 省带宽） | 左目/右目：连续 BGR；拼接图：原始 MJPG | SDK 原始字节：MJPG、RGB 或 YUYV |
| 深度输出 | 可选原生深度 `CV_16UC1`（mm），带工厂内参/外参 | 无深度；`use_depth` 必须为 `false` | 可选原生深度，`CV_16UC1`，单位毫米 |
| 内置 IMU | BMI055/BMI085（Gyro+Accel 线性插值写入 V3 通道） | 左侧 160 px 数据条内嵌 ICM-42688-P | 无 |
| VIO 标定 | `src/vio/config/realsense_d435i` | `src/vio/config/ar0234_stereo` | 标定文件 |

RealSense 权限与依赖：

```bash
# Ubuntu 22.04 安装 librealsense2（或使用系统 librealsense2-dev / 源码编译）
sudo apt update && sudo apt install -y ros-humble-librealsense2
# 安装 USB + IIO(IMU) udev 规则
sudo ./scripts/install_realsense_udev.sh
```

RealSense 实机自检与共享内存探针：

```bash
./bin/camera_server --config config/camera.yaml --check-config
./bin/test/test_realsense_camera --live build/rs-probe/check
./bin/test/test_realsense_camera --server build/rs-probe/shm
```

UVC 设备的实际帧布局为：

```text
4000×1200 MJPG = 160 像素元数据 + 左目 1920×1200 + 右目 1920×1200
```

因此 UVC 配置可以输出三种视图：

| `camera.output` | 输出尺寸 | 彩色通道内容 |
|---|---:|---|
| `left` | 1920×1200 | `left_crop` 对应的 BGR 图 |
| `right` | 1920×1200 | `right_crop` 对应的 BGR 图 |
| `stitched` | 4000×1200 | 不裁剪的原始 MJPG |

左目和右目的裁剪区域分别由以下字段配置：

```yaml
left_crop: [160, 0, 1920, 1200]
right_crop: [2080, 0, 1920, 1200]
```

## 2. 输出格式

### 2.1 驱动回调

两个驱动都通过 `startWithFrames()` 交付 `pure_uav::CameraFrames`：

```cpp
struct CameraFrames {
    cv::Mat gray;           // CV_8UC1
    cv::Mat depth_mm;       // CV_16UC1，单位 mm；没有深度时为空
    cv::Mat color_encoded;  // 原始编码字节，或连续的 CV_8UC3 BGR
    ColorEncoding encoding;
    int width, height;
    uint64_t seq;           // 从 1 开始递增
    int64_t host_ns;        // CLOCK_MONOTONIC
    int64_t device_us;      // Orbbec SDK 或 V4L2 buffer 时间，只能作相对量
    int64_t sys_us;         // Orbbec SDK 系统时间；UVC 为 0
    int64_t depth_device_us;
    bool has_depth;
};
```

`color_encoded` 的具体含义由 `encoding` 决定：

| `ColorEncoding` | 字节类型 | 字节数/说明 |
|---|---|---|
| `jpeg` | `CV_8UC1` | 原始 MJPG/JPEG 字节流 |
| `rgb` | `CV_8UC1` | `width × height × 3`，RGB 排列 |
| `yuyv` | `CV_8UC1` | `width × height × 2`，YUYV 4:2:2 |
| `bgr` | `CV_8UC3` | UVC 左目/右目使用的连续 BGR 图 |

**生命周期**：`CameraFrames` 中的 `cv::Mat` 只在采集回调期间有效。需要跨回调保存时必须
`clone()`；`FramePublisher::publish()` 会在回调内同步复制到共享内存，不会保留 Mat 指针。

### 2.2 共享内存通道

| 通道 | 默认名称 | 负载布局 |
|---|---|---|
| VIO | `/pure_uav_camera_vio` | `gray` 字节，后接可选的 `depth` 字节 |
| 彩色 | `/pure_uav_camera_color` | 可选的 `depth` 字节，后接彩色编码字节 |

每帧的长度、尺寸和标志读取 `FrameMeta`：

- `gray_bytes`、`depth_bytes`、`color_bytes`：各段字节数；
- `width`、`height`：**输出视图**尺寸，不是 UVC 原始 4000×1200 尺寸；
- `seq`：从 1 开始递增，两条通道使用同一帧编号；
- `host_ns`：`CLOCK_MONOTONIC`，跨进程可比；
- `flags & kFrameHasDepth`：本帧是否带深度；
- `color_encoding`：以逐帧值为准，取值为 `jpeg`、`rgb`、`yuyv` 或 `bgr` 对应的枚举值。

Orbbec 的 `device_us`、`sys_us`、`depth_device_us` 来自 SDK；UVC 的 `device_us` 是 V4L2
buffer 时间戳，`sys_us` 和 `depth_device_us` 固定为 0。后续 VIO 接入 UVC 时只能使用
`host_ns` 时基。

## 3. 调用方式

以下命令均从仓库根目录执行。

### 3.1 编译

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target camera_server test_uvc_camera --parallel 4
```

### 3.2 Orbbec 相机

旧配置保持不变：

```bash
./bin/camera_server --config config/camera.yaml --check-config
./bin/camera_server --config config/camera.yaml
```

也可以省略 `--config`，默认使用 `config/camera.yaml`。该模式输出 1920×1080@30 灰度图，
并按 `use_depth` 决定是否携带原生深度；彩色通道保留 SDK 选中的 MJPG/RGB/YUYV 原始字节。

### 3.3 UVC 相机

```bash
./bin/camera_server --config config/camera-uvc.yaml --check-config
./bin/camera_server --config config/camera-uvc.yaml
```

默认配置使用 `/dev/video4`、4000×1200@60 MJPG，并输出左目。修改配置即可切换：

```yaml
camera:
  backend: uvc
  device: /dev/video4       # 改成实际采集节点
  pixel_format: mjpg        # 或 yuyv
  output: left              # left / right / stitched
```

设备被其他进程占用时会启动失败；同一时间只能运行一个 `camera_server`。采集节点通常是
`v4l2-ctl --list-devices` 中标有 `Global Shutter Camera` 的 `/dev/videoN`，不要选同设备的
metadata 节点。

UVC 当前不接 VIO 标定，`use_depth: true` 会被拒绝。完成新相机内参、畸变和相机—IMU 外参
前，不要用 UVC 配置启动 `main` 或 `vio_live`。

### 3.4 读取共享内存输出

现有 `main`、`vio_live` 和 `detect_rt` 已通过 `ShmChannelReader` 消费这两个通道。自定义
消费者可参考：

```cpp
#include <opencv2/core.hpp>
#include <vector>

#include "camera_shm.hpp"

pure_uav::camera::ShmChannelReader reader;
std::string error;
pure_uav::camera::FrameMeta meta;
std::vector<uint8_t> payload;
uint64_t session = 0, generation = 0;

if (reader.open("/pure_uav_camera_vio",
                pure_uav::camera::ChannelType::vio, 5000, &error) &&
    reader.readLatest(meta, payload, session, generation)) {
    // VIO 通道前 gray_bytes 字节就是灰度图；depth 从 gray_bytes 之后开始。
    cv::Mat gray(static_cast<int>(meta.height),
                 static_cast<int>(meta.width), CV_8UC1, payload.data());
    // 只在本作用域使用；需要保留时 clone()。
}
```

UVC 可以使用测试程序直接检查 `camera_server` 的两路输出：

```bash
mkdir -p build/uvc-probe
./bin/test/test_uvc_camera --server build/uvc-probe/check
```

该命令会读取并解码默认共享内存通道，成功时保存
`build/uvc-probe/check_gray.png` 和 `build/uvc-probe/check_color.jpg`。如果修改了
`channels.vio_name` 或 `channels.color_name`，需要同步修改测试程序中的默认通道名。

## 4. 相关文件

- `camera_server_main.cpp`：配置解析、后端选择和服务主循环；
- `frame_publisher.{hpp,cpp}`：把 `CameraFrames` 同步发布到两条共享内存通道；
- `realsense_camera.{hpp,cpp}`：Intel RealSense `librealsense2` 驱动（双目红外、RGB、深度、内置 IMU 同步）；
- `uvc_camera.{hpp,cpp}`：V4L2/MMAP UVC 驱动；
- `../vio/src/orbbec_camera.{hpp,cpp}`：Orbbec SDK 驱动；
- `../common/color_frame.hpp`：后端无关的 `CameraFrames` 和 `ColorEncoding`；
- `../common/camera_frame.hpp`、`../common/camera_shm.hpp`：共享内存协议和读写接口；
- `../../config/camera.yaml`、`../../config/camera-ar0234.yaml`：RealSense D435i 与 AR0234 配置；
- `../../assets/docs/app/camera-ipc.md`：VIO 接入和共享内存协议细节。
