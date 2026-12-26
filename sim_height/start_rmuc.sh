#!/usr/bin/env bash
# RMUC2025 NO-GPS + Real OpenVINS VIO + Optical Flow + Lidar experiment launcher
#
# Usage:
#   ./sim_height/start_rmuc.sh --run vio_baseline [--gui]
#   ./sim_height/start_rmuc.sh --run of_vio_test  [--gui]
#   ./sim_height/start_rmuc.sh --run group_a      [--vio-z-drift -0.025] [--gui]
#   ./sim_height/start_rmuc.sh --run group_b      [--vio-z-drift -0.025] [--gui]
#   ./sim_height/start_rmuc.sh --run group_c      [--vio-z-drift -0.025] [--baro-downwash 0.30] [--gui]
#   ./sim_height/start_rmuc.sh --run group_d      [--vio-z-drift -0.025] [--gui]
#   ./sim_height/start_rmuc.sh --run stage4_all   [--vio-z-drift -0.025] [--baro-downwash 0.30]

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
PX4_DIR="${PX4_DIR:-/home/kxy/PX4-Autopilot}"
PX4_BIN="${PX4_DIR}/build/px4_sitl_default/bin/px4"
PX4_ETC="${PX4_DIR}/build/px4_sitl_default/etc"
WORLD_SDF="${SCRIPT_DIR}/worlds/rmuc2025_px4.sdf"
BRIDGE_BIN="${SCRIPT_DIR}/gz_lidar_bridge"
SIM_CAM_BIN="${SCRIPT_DIR}/sim_camera_server"
MAIN_BIN="${REPO_ROOT}/bin/main"
LOG_DIR="${SCRIPT_DIR}/logs_rmuc"

GUI=0
RUN_MODE="vio_baseline"
VIO_Z_DRIFT="0.0"
BARO_DOWNWASH="0.0"
BLACKOUT_AFTER="-1.0"
BLACKOUT_DUR="0.0"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --gui) GUI=1; shift ;;
    --headless) GUI=0; shift ;;
    --run) RUN_MODE="$2"; shift 2 ;;
    --vio-z-drift) VIO_Z_DRIFT="$2"; shift 2 ;;
    --baro-downwash) BARO_DOWNWASH="$2"; shift 2 ;;
    --blackout) BLACKOUT_AFTER="$2"; BLACKOUT_DUR="$3"; shift 3 ;;
    -h|--help)
      sed -n '2,12p' "$0"
      exit 0
      ;;
    *) echo "Unknown arg: $1" >&2; exit 1 ;;
  esac
done

mkdir -p "${LOG_DIR}"

if [[ ! -x "${BRIDGE_BIN}" || "${SCRIPT_DIR}/gz_lidar_bridge.cpp" -nt "${BRIDGE_BIN}" ]]; then
  g++ -O2 "${SCRIPT_DIR}/gz_lidar_bridge.cpp" -o "${BRIDGE_BIN}" $(pkg-config --cflags --libs gz-transport12 gz-msgs9)
fi

if [[ ! -x "${SIM_CAM_BIN}" ]]; then
  g++ -O2 -std=c++17 "${REPO_ROOT}/src/camera/sim_camera_server.cpp" "${REPO_ROOT}/lib/libpure_camera_ipc.a" \
    -I"${REPO_ROOT}/src/common" -I"${REPO_ROOT}/src/detection-rt/include" -I"${REPO_ROOT}/src/camera" \
    $(pkg-config --cflags --libs gz-transport12 gz-msgs9) -lrt -lpthread -o "${SIM_CAM_BIN}"
fi

export GZ_SIM_RESOURCE_PATH="${SCRIPT_DIR}/models:${REPO_ROOT}/rm-drone-navigation/sim/rmuc2025/models:${PX4_DIR}/Tools/simulation/gz/models${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"

PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do
    kill "$p" 2>/dev/null || true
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
echo "INFO  [sim_height] Applying RMUC2025 NO-GPS params for mode=${mode}"
# Always disable GPS and magnetometer completely (indoor RMUC2025 VIO arena)
param set SENS_EN_GPSSIM 0
param set EKF2_GPS_CTRL 0
param set EKF2_MAG_TYPE 5
param set COM_RCL_EXCEPT 4
param set COM_ARM_WO_GPS 1
param set NAV_RCL_ACT 0
param set NAV_DLL_ACT 0
param set EKF2_EV_DELAY 10
param set EKF2_EV_POS_X 0.0
param set EKF2_EV_POS_Y 0.0
param set EKF2_EV_POS_Z 0.0
param set MPC_XY_VEL_MAX 1.8
param set MPC_Z_VEL_MAX_UP 1.1
param set MPC_Z_VEL_MAX_DN 0.7
EOF

  case "${mode}" in
    vio_baseline|group_a|group_d)
      # Pure VIO height reference (no GPS, no Baro, no Rangefinder in EKF2)
      cat >> "${outfile}" <<'EOF'
param set EKF2_EV_CTRL 15
param set EKF2_HGT_REF 3
param set EKF2_BARO_CTRL 0
param set EKF2_RNG_CTRL 0
param set EKF2_OF_CTRL 0
EOF
      ;;
    of_vio_test)
      # Stage 3: Both VIO + Optical Flow + Rangefinder terrain estimator enabled in EKF2
      cat >> "${outfile}" <<'EOF'
param set EKF2_EV_CTRL 15
param set EKF2_HGT_REF 3
param set EKF2_BARO_CTRL 0
param set EKF2_RNG_CTRL 0
param set EKF2_OF_CTRL 1
param set EKF2_OF_QMIN 50
param set EKF2_OF_GATE 5.0
param set EKF2_MIN_RNG 0.197
EOF
      ;;
    group_b)
      # Group B (anti-pattern): PX4 EKF2 unconditionally uses Rangefinder as primary height + Optical Flow
      cat >> "${outfile}" <<'EOF'
param set EKF2_EV_CTRL 9
param set EKF2_HGT_REF 2
param set EKF2_BARO_CTRL 0
param set EKF2_RNG_CTRL 2
param set EKF2_RNG_A_HMAX 10.0
param set EKF2_RNG_GATE 20.0
param set EKF2_RNG_NOISE 0.05
param set EKF2_MIN_RNG 0.197
param set EKF2_OF_CTRL 1
param set EKF2_OF_QMIN 50
EOF
      ;;
    group_c)
      # Group C (Recommended engineering baseline): VIO horizontal pos+yaw (bit 0+3 = 9),
      # Baro primary world height (EKF2_HGT_REF=0, EKF2_BARO_CTRL=1), EKF2_RNG_CTRL=0.
      # Downward laser handled cleanly onboard by HeightEstimator!
      cat >> "${outfile}" <<'EOF'
param set EKF2_EV_CTRL 9
param set EKF2_HGT_REF 0
param set EKF2_BARO_CTRL 1
param set EKF2_RNG_CTRL 0
param set EKF2_OF_CTRL 0
EOF
      ;;
    *)
      echo "Unknown mode: ${mode}" >&2
      exit 1
      ;;
  esac
  chmod +x "${outfile}"
}

run_single_mode() {
  local mode="$1"
  local tag="$2"
  local workdir="/tmp/px4_rmuc_${tag}"
  rm -rf "${workdir}" && mkdir -p "${workdir}/bin"
  write_px4_params "${mode}" "${workdir}/bin/px4-rc.params"

  echo "========================================================================"
  echo "[RMUC] Launching mode=${mode} tag=${tag} (GUI=${GUI}, vio_z_drift=${VIO_Z_DRIFT} m/s, baro_downwash=${BARO_DOWNWASH} m)"
  echo "========================================================================"

  if [[ "${GUI}" -eq 1 ]]; then
    gz sim -r "${WORLD_SDF}" >"${workdir}/gz.log" 2>&1 &
  else
    gz sim -r -s --headless-rendering "${WORLD_SDF}" >"${workdir}/gz.log" 2>&1 &
  fi
  PIDS+=($!)
  sleep 3.0

  "${BRIDGE_BIN}" --world rmuc2025_px4 --quiet >"${workdir}/bridge.log" 2>&1 &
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
      PX4_GZ_WORLD=rmuc2025_px4 \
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

  # Transparent MAVLink ODOMETRY proxy (14540<->14580 PX4, 14640<->socat/bin/main)
  python3 "${SCRIPT_DIR}/odometry_fault_proxy.py" \
    --z-drift-mps "${VIO_Z_DRIFT}" \
    --blackout-after-s "${BLACKOUT_AFTER}" \
    --blackout-dur-s "${BLACKOUT_DUR}" \
    --log-csv "${LOG_DIR}/odo_${tag}.csv" >"${workdir}/proxy.log" 2>&1 &
  PIDS+=($!)
  sleep 0.5

  rm -f /tmp/rm_px4_mavlink
  socat PTY,raw,echo=0,link=/tmp/rm_px4_mavlink UDP:127.0.0.1:14640 >"${workdir}/socat.log" 2>&1 &
  PIDS+=($!)
  sleep 0.8

  # Launch REAL pure-uav bin/main (live OpenVINS stereo VIO -> PX4 ODOMETRY)
  (
    cd "${REPO_ROOT}"
    exec "${MAIN_BIN}" --external-camera --no-detection \
      --driver-config sim_height/driver_rm_vio.yaml \
      --camera-config sim_height/camera_rmuc.yaml \
      --vio-config sim_height/vio_sim.yaml
  ) >"${workdir}/main_vio.log" 2>&1 &
  PIDS+=($!)
  sleep 3.0

  # Run RMUC2025 closed-loop flight experiment
  python3 "${SCRIPT_DIR}/run_rmuc_experiment.py" \
    --mode "${mode}" \
    --tag "${tag}" \
    --baro-downwash-m "${BARO_DOWNWASH}" \
    --log-dir "${LOG_DIR}"

  cleanup
  sleep 1.2
}

if [[ "${RUN_MODE}" == "stage4_all" ]]; then
  run_single_mode "group_a" "group_a"
  run_single_mode "group_b" "group_b"
  run_single_mode "group_c" "group_c"
  run_single_mode "group_d" "group_d"

  CSV_A="$(ls -t "${LOG_DIR}"/rmuc_group_a_*.csv | head -n 1)"
  CSV_B="$(ls -t "${LOG_DIR}"/rmuc_group_b_*.csv | head -n 1)"
  CSV_C="$(ls -t "${LOG_DIR}"/rmuc_group_c_*.csv | head -n 1)"
  CSV_D="$(ls -t "${LOG_DIR}"/rmuc_group_d_*.csv | head -n 1)"
  python3 "${SCRIPT_DIR}/plot_rmuc_results.py" \
    --a "${CSV_A}" --b "${CSV_B}" --c "${CSV_C}" --d "${CSV_D}" \
    -o "${LOG_DIR}/rmuc_stage4_abcd.svg"
else
  run_single_mode "${RUN_MODE}" "${RUN_MODE}"
  CSV_LATEST="$(ls -t "${LOG_DIR}"/rmuc_"${RUN_MODE}"_*.csv | head -n 1)"
  python3 "${SCRIPT_DIR}/plot_rmuc_results.py" --single "${CSV_LATEST}" -o "${LOG_DIR}/rmuc_${RUN_MODE}.svg"
fi
