#!/usr/bin/env bash
# RMUC2025 High-Relief Diagonal (3.45 m Center Tower) + Live YOLO26n + Physical Armor Strike
#
# Usage:
#   ./sim_height/start_rmuc_strike.sh --run full_fusion     [--vio-z-drift 0.020] [--gui]
#   ./sim_height/start_rmuc_strike.sh --run pure_vio_strike [--vio-z-drift 0.020] [--gui]
#   ./sim_height/start_rmuc_strike.sh --run compare         [--vio-z-drift 0.020]

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
PX4_DIR="${PX4_DIR:-/home/kxy/PX4-Autopilot}"
PX4_BIN="${PX4_DIR}/build/px4_sitl_default/bin/px4"
PX4_ETC="${PX4_DIR}/build/px4_sitl_default/etc"
WORLD_SDF="${SCRIPT_DIR}/worlds/rmuc2025_strike.sdf"
BRIDGE_BIN="${SCRIPT_DIR}/gz_lidar_bridge"
SIM_CAM_BIN="${SCRIPT_DIR}/sim_camera_server"
MAIN_BIN="${REPO_ROOT}/bin/main"
LOG_DIR="${SCRIPT_DIR}/logs_strike"
CONTACT_TOPIC="/world/rmuc2025_strike/model/red_outpost_armor/link/plate_link/sensor/armor_contact/contact"

GUI=0
RUN_MODE="full_fusion"
VIO_Z_DRIFT="0.020"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --gui) GUI=1; shift ;;
    --headless) GUI=0; shift ;;
    --run) RUN_MODE="$2"; shift 2 ;;
    --vio-z-drift) VIO_Z_DRIFT="$2"; shift 2 ;;
    -h|--help) sed -n '2,8p' "$0"; exit 0 ;;
    *) echo "Unknown arg: $1" >&2; exit 1 ;;
  esac
done

mkdir -p "${LOG_DIR}"
export GZ_SIM_RESOURCE_PATH="${SCRIPT_DIR}/models:${REPO_ROOT}/rm-drone-navigation/sim/rmuc2025/models:${PX4_DIR}/Tools/simulation/gz/models${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"

PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do
    pkill -TERM -P "$p" 2>/dev/null || true
    kill -TERM "$p" 2>/dev/null || true
  done
  sleep 0.5
  for p in "${PIDS[@]:-}"; do
    pkill -KILL -P "$p" 2>/dev/null || true
    kill -KILL "$p" 2>/dev/null || true
  done
  for p in "${PIDS[@]:-}"; do
    wait "$p" 2>/dev/null || true
  done
  PIDS=()
  rm -f /tmp/rm_px4_mavlink
}
trap cleanup EXIT INT TERM

write_px4_params() {
  local mode="$1"
  local outfile="$2"
  cat > "${outfile}" <<EOF
#!/bin/sh
echo "INFO  [sim_height] Applying RMUC2025 STRIKE NO-GPS params for mode=${mode}"
param set SENS_EN_GPSSIM 0
param set EKF2_GPS_CTRL 0
param set EKF2_MAG_TYPE 5
param set COM_RCL_EXCEPT 4
param set COM_ARM_WO_GPS 1
param set NAV_RCL_ACT 0
param set NAV_DLL_ACT 0
param set EKF2_EV_CTRL 15
param set EKF2_HGT_REF 3
param set EKF2_BARO_CTRL 0
param set EKF2_RNG_CTRL 0
param set EKF2_EV_DELAY 10
param set EKF2_EV_POS_X 0.0
param set EKF2_EV_POS_Y 0.0
param set EKF2_EV_POS_Z 0.0
param set MPC_XY_VEL_MAX 2.6
param set MPC_Z_VEL_MAX_UP 1.4
param set MPC_Z_VEL_MAX_DN 1.0
EOF
  if [[ "${mode}" == "full_fusion" ]]; then
    cat >> "${outfile}" <<'EOF'
# Full stack: VIO + 50 Hz Optical Flow horizontal fusion (EKF2_RNG_CTRL=0 kept!)
param set EKF2_OF_CTRL 1
param set EKF2_OF_QMIN 50
param set EKF2_OF_GATE 5.0
param set EKF2_MIN_RNG 0.197
EOF
  else
    cat >> "${outfile}" <<'EOF'
param set EKF2_OF_CTRL 0
EOF
  fi
  chmod +x "${outfile}"
}

run_one() {
  local mode="$1"
  local workdir="/tmp/px4_strike_${mode}"
  rm -rf "${workdir}" && mkdir -p "${workdir}/bin"
  write_px4_params "${mode}" "${workdir}/bin/px4-rc.params"
  export GZ_PARTITION="rmuc_strike_${mode}_$$"

  echo "========================================================================"
  echo "[STRIKE] mode=${mode} | GUI=${GUI} | vio_z_drift=${VIO_Z_DRIFT} m/s | GZ_PARTITION=${GZ_PARTITION}"
  echo "========================================================================"

  if [[ "${GUI}" -eq 1 ]]; then
    gz sim -r "${WORLD_SDF}" >"${workdir}/gz.log" 2>&1 &
  else
    gz sim -r -s --headless-rendering "${WORLD_SDF}" >"${workdir}/gz.log" 2>&1 &
  fi
  PIDS+=($!)
  sleep 3.0

  "${BRIDGE_BIN}" --world rmuc2025_strike --contact-topic "${CONTACT_TOPIC}" --quiet >"${workdir}/bridge.log" 2>&1 &
  PIDS+=($!)

  "${SIM_CAM_BIN}" >"${workdir}/cam.log" 2>&1 &
  PIDS+=($!)
  sleep 1.0

  (
    cd "${workdir}"
    export PATH="${workdir}/bin:${PATH}"
    exec env \
      PX4_SYS_AUTOSTART=4001 \
      PX4_GZ_STANDALONE=1 \
      PX4_GZ_WORLD=rmuc2025_strike \
      PX4_GZ_MODEL_NAME=x500_0 \
      "${PX4_BIN}" -d "${PX4_ETC}"
  ) >"${workdir}/px4.log" 2>&1 &
  PIDS+=($!)

  for _ in $(seq 1 40); do
    if grep -q "Startup script returned successfully" "${workdir}/px4.log" 2>/dev/null; then
      break
    fi
    sleep 0.5
  done

  python3 "${SCRIPT_DIR}/odometry_fault_proxy.py" \
    --z-drift-mps "${VIO_Z_DRIFT}" \
    --log-csv "${LOG_DIR}/odo_${mode}.csv" >"${workdir}/proxy.log" 2>&1 &
  PIDS+=($!)
  sleep 0.5

  rm -f /tmp/rm_px4_mavlink
  socat PTY,raw,echo=0,link=/tmp/rm_px4_mavlink UDP:127.0.0.1:14640 >"${workdir}/socat.log" 2>&1 &
  PIDS+=($!)
  sleep 0.8

  (
    cd "${REPO_ROOT}"
    exec "${MAIN_BIN}" --external-camera --no-detection \
      --driver-config sim_height/driver_rm_vio.yaml \
      --camera-config sim_height/camera_rmuc.yaml \
      --vio-config sim_height/vio_sim.yaml
  ) >"${workdir}/main_vio.log" 2>&1 &
  PIDS+=($!)
  sleep 3.0

  python3 "${SCRIPT_DIR}/run_rmuc_strike.py" \
    --mode "${mode}" \
    --repo-root "${REPO_ROOT}" \
    --log-dir "${LOG_DIR}"

  cleanup
  sleep 1.2
}

if [[ "${RUN_MODE}" == "compare" ]]; then
  run_one "full_fusion"
  run_one "pure_vio_strike"
  CSV_FULL="$(ls -t "${LOG_DIR}"/strike_full_fusion_*.csv | head -n 1)"
  CSV_PURE="$(ls -t "${LOG_DIR}"/strike_pure_vio_strike_*.csv | head -n 1)"
  python3 "${SCRIPT_DIR}/plot_strike_results.py" "${CSV_FULL}" --compare "${CSV_PURE}" \
    -o "${LOG_DIR}/rmuc_strike_compare.svg"
else
  run_one "${RUN_MODE}"
  CSV_ONE="$(ls -t "${LOG_DIR}"/strike_"${RUN_MODE}"_*.csv | head -n 1)"
  python3 "${SCRIPT_DIR}/plot_strike_results.py" "${CSV_ONE}" \
    -o "${LOG_DIR}/rmuc_strike_${RUN_MODE}.svg"
fi
