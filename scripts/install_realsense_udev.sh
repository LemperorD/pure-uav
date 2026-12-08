#!/usr/bin/env bash
set -euo pipefail

if [[ "${EUID}" -ne 0 ]]; then
  echo "请使用 sudo 运行此脚本：sudo $0" >&2
  exit 1
fi

RULES_FILE="/etc/udev/rules.d/99-realsense-libusb.rules"

cat > "${RULES_FILE}" <<'EOF'
# Intel RealSense D400/L500/T200 USB & HID/IIO IMU permissions
SUBSYSTEMS=="usb", ATTRS{idVendor}=="8086", MODE:="0666", GROUP:="plugdev"
KERNEL=="hidraw*", ATTRS{idVendor}=="8086", MODE:="0666", GROUP:="plugdev"
SUBSYSTEM=="iio", KERNEL=="iio:device*", DRIVERS=="hid-sensor-accel-3d|hid-sensor-gyro-3d", MODE:="0666", GROUP:="plugdev"
ACTION=="add", SUBSYSTEM=="iio", KERNEL=="iio:device*", DRIVERS=="hid-sensor-accel-3d|hid-sensor-gyro-3d", RUN+="/bin/sh -c 'chmod -R a+rw /sys%p/buffer /sys%p/scan_elements /sys%p/trigger /sys%p/in_* 2>/dev/null || true'"
EOF

udevadm control --reload-rules
udevadm trigger

# 对当前已接入的 IIO 节点立即赋权，免去必须重插一次才能生效的步骤。
for dev in /sys/bus/iio/devices/iio:device*; do
  [[ -e "${dev}" ]] || continue
  chmod -R a+rw "${dev}/buffer" "${dev}/scan_elements" "${dev}/trigger" "${dev}"/in_* 2>/dev/null || true
done
chmod 0666 /dev/iio:device* 2>/dev/null || true

echo "已安装 ${RULES_FILE} 并重载 udev 规则（如 IMU 仍提示无权限，请重新插拔 RealSense 相机）。"
