#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${1:-$DIR/build}"
mkdir -p "$OUT_DIR"

if ! pkg-config --exists gstreamer-1.0; then
  echo "[ERROR] 缺少 gstreamer-1.0 开发包，请先安装：" >&2
  echo "  sudo apt update && sudo apt install -y libgstreamer1.0-dev gstreamer1.0-plugins-good gstreamer1.0-tools libjpeg-dev" >&2
  exit 1
fi

GST_CFLAGS="$(pkg-config --cflags gstreamer-1.0)"
GST_LIBS="$(pkg-config --libs gstreamer-1.0)"

echo "[build] 编译 libgstmppjpegdec.so -> $OUT_DIR/libgstmppjpegdec.so"
# shellcheck disable=SC2086
gcc -std=c11 -O3 -shared -fPIC -Wall -Wextra -Werror \
  "$DIR/gst_mppjpegdec.c" \
  $GST_CFLAGS $GST_LIBS -ljpeg \
  -o "$OUT_DIR/libgstmppjpegdec.so"

if pkg-config --exists gstreamer-app-1.0; then
  GST_APP_CFLAGS="$(pkg-config --cflags gstreamer-1.0 gstreamer-app-1.0)"
  GST_APP_LIBS="$(pkg-config --libs gstreamer-1.0 gstreamer-app-1.0)"
  echo "[build] 编译 test_mppjpegdec -> $OUT_DIR/test_mppjpegdec"
  # shellcheck disable=SC2086
  gcc -std=c11 -O2 -Wall -Wextra -Werror \
    "$DIR/test_mppjpegdec.c" \
    $GST_APP_CFLAGS $GST_APP_LIBS -ljpeg \
    -o "$OUT_DIR/test_mppjpegdec"
fi

if command -v gst-inspect-1.0 >/dev/null 2>&1; then
  echo "[check] gst-inspect-1.0 验证插件注册："
  GST_PLUGIN_PATH="$OUT_DIR" gst-inspect-1.0 mppjpegdec | grep -E "Factory Details:|Long-name|format\s+:"
fi

echo "[ok] 构建完成。在运行 RK35 libscam.so 程序前设置："
echo "  export GST_PLUGIN_PATH=\"$OUT_DIR\""
