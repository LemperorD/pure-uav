#!/usr/bin/env bash
# 单进程真机启动脚本：AR0234 双目 VIO + YOLO 检测 + 方案 B+A（双目 ROI 视差 + 框宽校验）+ 装甲板安全靠近悬停。
#
# 常用示例：
#   ./scripts/run_test_guidance.sh --check-config                 # 无硬件配置自检
#   ./scripts/run_test_guidance.sh --no-send                      # 拆桨台架联调：YOLO + 方案 B+A 测距核对（不发控制）
#   ./scripts/run_test_guidance.sh --no-send --aprilgrid --stream # 用 6x6 AprilGrid 标定板替代 YOLO 联调 + 实时带框推流
#   ./scripts/run_test_guidance.sh --aprilgrid                    # 用 AprilGrid 标定板实飞测试安全靠近（无需 NPU）
#   ./scripts/run_test_guidance.sh --aruco                        # 用单个 ArUco(4x4, 18cm) 替代 YOLO 实飞测试
#   ./scripts/run_test_guidance.sh                                # 实飞（YOLO，默认忽略电量百分比、仍校验电压）
#   ./scripts/run_test_guidance.sh --check-battery                # 实飞并开启电量百分比检查
#   ./scripts/run_test_guidance.sh --no-pin                       # 关闭自动 CPU 分簇绑核
#
# 除 --cpu / --gpu / --no-pin / --no-log / --aprilgrid / --aruco / --stream 外，其余参数全部原样传给 ./bin/test_guidance。
set -euo pipefail

SCRIPT_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/$(basename "${BASH_SOURCE[0]}")"
REPO_ROOT="$(cd "$(dirname "$SCRIPT_PATH")/.." && pwd)"
cd "$REPO_ROOT"

BIN="$REPO_ROOT/bin/test_guidance"
if [[ ! -x "$BIN" ]]; then
  cat >&2 <<EOF
找不到 $BIN —— 先在仓库根目录编译：
  cd "$REPO_ROOT"
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
  cmake --build build -j4 --target test_guidance_flight camera_server detect_rt
EOF
  exit 1
fi

GPU=0
PIN_CPUS=1
SAVE_LOG=1
CHECK_ONLY=0
PASS_ARGS=()
for ((i=1; i<=$#; i++)); do
  arg="${!i}"
  case "$arg" in
    --cpu) GPU=0 ;;
    --gpu) GPU=1 ;;
    --no-pin) PIN_CPUS=0 ;;
    --no-log) SAVE_LOG=0 ;;
    --aprilgrid)
      PASS_ARGS+=(--detect-arg --aprilgrid)
      ;;
    --aruco)
      PASS_ARGS+=(--detect-arg --aruco)
      ;;
    --stream)
      PASS_ARGS+=(--detect-arg --stream-dir --detect-arg /dev/shm/pure-uav-detect --detect-arg --stream-fps --detect-arg 10)
      ;;
    --check-config|-h|--help)
      CHECK_ONLY=1
      PASS_ARGS+=("$arg")
      ;;
    *)
      PASS_ARGS+=("$arg")
      ;;
  esac
done

export PURE_VIO_OPENCL_KLT="$GPU"
export PURE_VIO_OPENCL_CLAHE=0
if [[ "$GPU" == "1" ]]; then
  export OPENCV_OPENCL_DEVICE=':GPU:'
  if [[ "${OPENCV_OPENCL_RUNTIME:-}" == "disabled" ]]; then
    unset OPENCV_OPENCL_RUNTIME
  fi
else
  export OPENCV_OPENCL_RUNTIME=disabled
fi

if [[ "$CHECK_ONLY" == "1" ]]; then
  exec "$BIN" "${PASS_ARGS[@]}"
fi

BIN_MTIME="$(stat -c %Y "$BIN" 2>/dev/null || echo 0)"
if [[ "$BIN_MTIME" =~ ^[0-9]+$ ]] && (( BIN_MTIME > 0 )); then
  echo "[run] 二进制: $BIN  ($(date -d @"$BIN_MTIME" '+%m-%d %H:%M:%S'))"
fi

# 自动分簇绑核与 performance 定频提示（与 run_test_drone_vio.sh 一致）
if [[ "$PIN_CPUS" == "1" && "$(uname -s)" == "Linux" ]]; then
  gov_files=(/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_governor)
  if [[ -e "${gov_files[0]}" ]]; then
    need_perf=0
    for gf in "${gov_files[@]}"; do
      [[ "$(cat "$gf" 2>/dev/null || true)" != "performance" ]] && need_perf=1 && break
    done
    if [[ "$need_perf" == "1" ]]; then
      if [[ -w "${gov_files[0]}" ]]; then
        for gf in "${gov_files[@]}"; do echo performance > "$gf" 2>/dev/null || true; done
        echo "[run] CPU 调频: 已锁定 performance 定频模式"
      elif command -v sudo >/dev/null 2>&1 && sudo -n true 2>/dev/null; then
        for gf in "${gov_files[@]}"; do echo performance | sudo -n tee "$gf" >/dev/null 2>&1 || true; done
        echo "[run] CPU 调频: 已通过免密 sudo 锁定 performance 定频模式"
      else
        echo "[run] 提示: 当前 CPU 未锁定 performance（板端可执行: echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor）"
      fi
    fi
  fi

  if [[ -z "${PURE_VIO_CPUS:-}" && -z "${PURE_CAM_CPUS:-}" ]]; then
    readarray -t cpu_dirs < <(printf '%s\n' /sys/devices/system/cpu/cpu[0-9]* | sort -V)
    online_cpus=()
    max_freq=0
    min_freq=0
    for cd_dir in "${cpu_dirs[@]}"; do
      [[ -d "$cd_dir" ]] || continue
      cid="${cd_dir##*cpu}"
      if [[ -f "$cd_dir/online" && "$(cat "$cd_dir/online" 2>/dev/null || echo 1)" != "1" ]]; then
        continue
      fi
      online_cpus+=("$cid")
      if [[ -f "$cd_dir/cpufreq/cpuinfo_max_freq" ]]; then
        f="$(cat "$cd_dir/cpufreq/cpuinfo_max_freq" 2>/dev/null || echo 0)"
        if [[ "$f" =~ ^[0-9]+$ ]] && (( f > 0 )); then
          (( f > max_freq )) && max_freq=$f
          (( min_freq == 0 || f < min_freq )) && min_freq=$f
        fi
      fi
    done

    n_online=${#online_cpus[@]}
    if (( n_online >= 4 )); then
      vio_list=()
      cam_list=()
      if (( max_freq > 0 && min_freq > 0 && min_freq * 100 < max_freq * 90 )); then
        thresh=$(( max_freq * 90 / 100 ))
        for cid in "${online_cpus[@]}"; do
          f="$(cat "/sys/devices/system/cpu/cpu${cid}/cpufreq/cpuinfo_max_freq" 2>/dev/null || echo 0)"
          if [[ "$f" =~ ^[0-9]+$ ]] && (( f >= thresh )); then
            vio_list+=("$cid")
          else
            cam_list+=("$cid")
          fi
        done
      elif [[ "$(uname -m)" =~ ^(aarch64|arm64|armv.*)$ ]] && (( n_online >= 6 )); then
        split=$(( n_online == 8 ? 4 : 2 ))
        cam_list=("${online_cpus[@]:0:split}")
        vio_list=("${online_cpus[@]:split}")
      fi

      if (( ${#vio_list[@]} >= 2 && ${#cam_list[@]} >= 1 )); then
        export PURE_VIO_CPUS
        export PURE_CAM_CPUS
        PURE_VIO_CPUS="$(IFS=,; echo "${vio_list[*]}")"
        PURE_CAM_CPUS="$(IFS=,; echo "${cam_list[*]}")"
        echo "[run] 自动分簇绑核: VIO=${PURE_VIO_CPUS}  camera_server=${PURE_CAM_CPUS}（关闭请加 --no-pin）"
      fi
    fi
  fi
fi

echo "[run] 命令: $BIN ${PASS_ARGS[*]}"
if [[ "$SAVE_LOG" == "1" ]]; then
  OUTDIR="out/guidance_test_$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$OUTDIR"
  echo "[run] 日志目录: $OUTDIR/console.log"
  set +e
  "$BIN" "${PASS_ARGS[@]}" 2>&1 | tee -i "$OUTDIR/console.log"
  rc=${PIPESTATUS[0]}
  set -e
  exit "$rc"
else
  exec "$BIN" "${PASS_ARGS[@]}"
fi
