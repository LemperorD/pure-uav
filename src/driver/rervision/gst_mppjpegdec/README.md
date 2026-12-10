# `mppjpegdec` GStreamer 替代插件（用于 Orange Pi / 非 RK3588 平台运行 RK35 `libscam.so`）

## 背景

锐尔威视 `RK35-单路SDK/build/libscam.so` 只链接通用 `aarch64` 库（`GLIBC_2.17`、`libNori_Xvision_Std.so`、`libgstreamer-1.0.so.0`、`libgstapp-1.0.so.0`），内部通过 `gst_parse_launch` 构造如下解码管线：

```text
appsrc name=mysrc ! jpegparse ! mppjpegdec format=23 ! queue max-size-buffers=8 max-size-bytes=0 max-size-time=0 ! appsink name=mysink
```

其中 `format=23` 对应 `NV12`，`format=15` 对应 `RGB`。本插件用标准 `libjpeg-turbo`（`<jpeglib.h>`）在 CPU 上直接解出紧致 `NV12` / `RGB` / `BGR` 帧，使全志 A733（Orange Pi Zero 3W）无需 Rockchip MPP 硬件即可直接调用 `libscam.so` 解析右侧双目画面和左侧 160 px 硬件同步时间戳 + 内置 IMU 数据。

## Orange Pi Zero 3W 安装依赖与编译

```bash
sudo apt update && sudo apt install -y \
  build-essential pkg-config \
  libgstreamer1.0-dev gstreamer1.0-plugins-good gstreamer1.0-tools \
  libjpeg-dev
```

在当前目录一键编译并验证插件：

```bash
bash build.sh
GST_PLUGIN_PATH="$PWD/build" "$PWD/build/test_mppjpegdec"
```

（若已用整仓 CMake 构建，插件输出在仓库根目录 `lib/gstreamer-1.0/libgstmppjpegdec.so`。）

## 在 Orange Pi 上直接运行 RK35 `libscam.so` 示例验证

把锐尔威视资料包里的 `Ubuntu-RK3588/RK35-单路SDK/` 拷到香橙派（如 `~/RK35-单路SDK`）：

```bash
cd ~/RK35-单路SDK
g++ main.cpp -o test -I./ -L./build -lscam -lpthread

export GST_PLUGIN_PATH=/path/to/pure-uav/src/driver/rervision/gst_mppjpegdec/build
export LD_LIBRARY_PATH=$PWD/build
./test
```

> 提示：示例默认选格式下标 `0`（`4000×1200 @ 60fps`）。若要在板端测试 `30fps`（300 Hz 无缝内置 IMU），把 `main.cpp` 里的 `int fmtIdx = 0;` 改为 `int fmtIdx = 1;` 重新编译即可。

## 可选环境变量（性能调优）

- `PURE_MPP_GRAY_ONLY=1`：输出 `NV12` 时只解 Y 灰度平面、UV 平面直接填 `128`，可省掉 UV 采样与交错搬运开销（只用 Y 平面做灰度 VIO 时推荐，注意此时左 160 px 依然完整、彩色通道变灰）。
- `PURE_MPP_FAST_DCT=1`：使用 `JDCT_IFAST` 加速 IDCT 解码。
