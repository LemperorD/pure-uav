#!/usr/bin/env bash
# Launch Gazebo height_arena + PX4 SITL + gz_lidar_bridge (and optionally run an experiment).
#
# Usage:
#   ./sim_height/start_sitl.sh --gui                  # Interactive 3D Gazebo + PX4 SITL + bridge
#   ./sim_height/start_sitl.sh --run multi_ref        # Headless closed-loop multi-ref flight
#   ./sim_height/start_sitl.sh --gui --run multi_ref  # Same flight with 3D Gazebo GUI open
#   ./sim_height/start_sitl.sh --run px4_rng_fusion   # Negative control: PX4 naive range fusion
#   ./sim_height/start_sitl.sh --run compare          # Run both multi_ref & px4_rng_fusion + SVG plot

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
PX4_DIR="${PX4_DIR:-/home/kxy/PX4-Autopilot}"
PX4_BIN="${PX4_DIR}/build/px4_sitl_default/bin/px4"
PX4_ETC="${PX4_DIR}/build/px4_sitl_default/etc"
WORLD_SDF="${SCRIPT_DIR}/worlds/height_arena.sdf"
BRIDGE_BIN="${SCRIPT_DIR}/gz_lidar_bridge"

GUI=0
RUN_MODE=""
CREATE_PTY=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --gui) GUI=1; shift ;;
    --headless) GUI=0; shift ;;
    --run) RUN_MODE="${2:-multi_ref}"; shift 2 ;;
    --pty) CREATE_PTY=1; shift ;;
    -h|--help)
      sed -n '2,10p' "$0"
      exit 0
      ;;
    *) echo "Unknown arg: $1" >&2; exit 1 ;;
  esac
done

if [[ ! -x "${PX4_BIN}" ]]; then
  echo "[ERR] PX4 SITL binary not found: ${PX4_BIN}" >&2
  exit 1
fi

if [[ ! -x "${BRIDGE_BIN}" || "${SCRIPT_DIR}/gz_lidar_bridge.cpp" -nt "${BRIDGE_BIN}" ]]; then
  echo "[BUILD] Compiling gz_lidar_bridge..."
  g++ -O2 "${SCRIPT_DIR}/gz_lidar_bridge.cpp" -o "${BRIDGE_BIN}" $(pkg-config --cflags --libs gz-transport12 gz-msgs9)
fi

export GZ_SIM_RESOURCE_PATH="${SCRIPT_DIR}/models:${PX4_DIR}/Tools/simulation/gz/models${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"

PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do
    kill "$p" 2>/dev/null || true
  done
  # Ensure child gz/px4 processes spawned from this run stop cleanly.
  for p in "${PIDS[@]:-}"; do
    wait "$p" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

start_stack() {
  local run_tag="$1"
  local workdir="/tmp/px4_sim_height_${run_tag}"
  rm -rf "${workdir}" && mkdir -p "${workdir}"

  echo "[SIM] Launching Gazebo height_arena (GUI=${GUI})..."
  if [[ "${GUI}" -eq 1 ]]; then
    gz sim -r "${WORLD_SDF}" >"${workdir}/gz.log" 2>&1 &
  else
    gz sim -r -s --headless-rendering "${WORLD_SDF}" >"${workdir}/gz.log" 2>&1 &
  fi
  PIDS+=($!)
  sleep 2.5

  echo "[SIM] Launching gz_lidar_bridge (UDP 14542 RMLD + UDP 14543 GT)..."
  "${BRIDGE_BIN}" --quiet >"${workdir}/bridge.log" 2>&1 &
  PIDS+=($!)

  echo "[SIM] Launching PX4 SITL (attaching to x500_0 in height_arena)..."
  (
    cd "${workdir}"
    exec env \
      PX4_SYS_AUTOSTART=4001 \
      PX4_GZ_STANDALONE=1 \
      PX4_GZ_WORLD=height_arena \
      PX4_GZ_MODEL_NAME=x500_0 \
      "${PX4_BIN}" -d "${PX4_ETC}"
  ) >"${workdir}/px4.log" 2>&1 &
  PIDS+=($!)

  if [[ "${CREATE_PTY}" -eq 1 ]]; then
    echo "[SIM] Creating pseudo-serial /tmp/rm_px4_mavlink <-> PX4 UDP 14540/14580..."
    rm -f /tmp/rm_px4_mavlink
    socat -d -d PTY,raw,echo=0,link=/tmp/rm_px4_mavlink UDP:127.0.0.1:14580,bind=0.0.0.0:14540 >"${workdir}/socat.log" 2>&1 &
    PIDS+=($!)
  fi

  # Wait until PX4 startup completes
  for _ in $(seq 1 40); do
    if grep -q "Startup script returned successfully" "${workdir}/px4.log" 2>/dev/null; then
      echo "[SIM] PX4 SITL ready! (logs in ${workdir})"
      return 0
    fi
    sleep 0.5
  done
  echo "[ERR] PX4 SITL failed to start; tail of ${workdir}/px4.log:" >&2
  tail -30 "${workdir}/px4.log" >&2 || true
  return 1
}

stop_stack() {
  cleanup
  PIDS=()
  sleep 1.0
}

if [[ -z "${RUN_MODE}" ]]; then
  start_stack "interactive"
  echo ""
  echo "===================================================================="
  echo " SITL stack is running!"
  echo "   - MAVLink Onboard UDP: 14540"
  echo "   - Lidar RMLD UDP:      14542 (pure-uav Communicator format)"
  echo "   - Ground-Truth JSON:   14543"
  if [[ "${CREATE_PTY}" -eq 1 ]]; then
    echo "   - Pseudo-serial:       /tmp/rm_px4_mavlink (matches config/driver_sim.yaml)"
  fi
  echo ""
  echo " In another terminal, run:"
  echo "   python3 sim_height/run_height_experiment.py --mode multi_ref"
  echo " Press Ctrl-C here to shut down Gazebo + PX4."
  echo "===================================================================="
  wait
  exit 0
fi

if [[ "${RUN_MODE}" == "compare" ]]; then
  echo ">>> [1/2] Running recommended multi_ref architecture..."
  start_stack "multi_ref"
  python3 "${SCRIPT_DIR}/run_height_experiment.py" --mode multi_ref --log-dir "${SCRIPT_DIR}/logs"
  CSV_MULTI="$(ls -t "${SCRIPT_DIR}"/logs/multi_ref_*.csv | head -n 1)"
  stop_stack

  echo ">>> [2/2] Running negative-control px4_rng_fusion baseline..."
  start_stack "px4_rng_fusion"
  python3 "${SCRIPT_DIR}/run_height_experiment.py" --mode px4_rng_fusion --log-dir "${SCRIPT_DIR}/logs"
  CSV_RNG="$(ls -t "${SCRIPT_DIR}"/logs/px4_rng_fusion_*.csv | head -n 1)"
  stop_stack

  python3 "${SCRIPT_DIR}/plot_results.py" "${CSV_MULTI}" --compare "${CSV_RNG}" -o "${SCRIPT_DIR}/logs/comparison.svg"
  exit 0
fi

start_stack "${RUN_MODE}"
python3 "${SCRIPT_DIR}/run_height_experiment.py" --mode "${RUN_MODE}" --log-dir "${SCRIPT_DIR}/logs"
CSV_LATEST="$(ls -t "${SCRIPT_DIR}"/logs/"${RUN_MODE}"_*.csv | head -n 1)"
python3 "${SCRIPT_DIR}/plot_results.py" "${CSV_LATEST}" -o "${SCRIPT_DIR}/logs/${RUN_MODE}_report.svg"
