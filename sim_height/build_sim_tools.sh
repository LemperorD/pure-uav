#!/usr/bin/env bash
# Build sim_height helper binaries (gz_lidar_bridge & sim_camera_server) against system Gazebo Transport.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

if pkg-config --exists gz-transport13 gz-msgs10; then
  GZ_PKGS="gz-transport13 gz-msgs10"
elif pkg-config --exists gz-transport12 gz-msgs9; then
  GZ_PKGS="gz-transport12 gz-msgs9"
else
  echo "[ERROR] Missing pkg-config packages: need gz-transport12/gz-msgs9 or gz-transport13/gz-msgs10" >&2
  exit 1
fi

echo "[BUILD] Using ${GZ_PKGS}"
GZ_CFLAGS="$(pkg-config --cflags ${GZ_PKGS})"
GZ_LIBS="$(pkg-config --libs ${GZ_PKGS})"

echo "[BUILD] Compiling sim_height/gz_lidar_bridge ..."
g++ -O2 -std=c++17 \
  "${SCRIPT_DIR}/gz_lidar_bridge.cpp" \
  ${GZ_CFLAGS} ${GZ_LIBS} \
  -o "${SCRIPT_DIR}/gz_lidar_bridge"

if [[ ! -f "${REPO_ROOT}/lib/libpure_camera_ipc.a" ]]; then
  echo "[BUILD] Building libpure_camera_ipc.a via CMake ..."
  cmake -S "${REPO_ROOT}" -B "${REPO_ROOT}/build"
  cmake --build "${REPO_ROOT}/build" --target pure_camera_ipc -j"$(nproc)"
fi

echo "[BUILD] Compiling sim_height/sim_camera_server ..."
g++ -O2 -std=c++17 \
  -I"${REPO_ROOT}/src/common" \
  "${REPO_ROOT}/src/camera/sim_camera_server.cpp" \
  "${REPO_ROOT}/lib/libpure_camera_ipc.a" \
  ${GZ_CFLAGS} ${GZ_LIBS} -lrt -pthread \
  -o "${SCRIPT_DIR}/sim_camera_server"

echo "[BUILD] Done: ${SCRIPT_DIR}/gz_lidar_bridge, ${SCRIPT_DIR}/sim_camera_server"
