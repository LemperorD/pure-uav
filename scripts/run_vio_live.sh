#!/usr/bin/env bash
# 实时 VIO 一键启动。参数细节记不住没关系，用这个脚本。
#
#   ./scripts/run_vio_live.sh                  默认飞行模式（等效 --fly）：动态初始化 + 不开窗口 + 向飞控发送位姿（自动启停 camera_server）
#   ./scripts/run_vio_live.sh --fly            显式指定飞行模式（与默认相同）：向飞控发送位姿，不开预览窗口
#   ./scripts/run_vio_live.sh --cpu            纯 CPU（默认），覆盖环境里遗留的 GPU 开关
#   ./scripts/run_vio_live.sh --gpu            GPU 金字塔 + 双向光流，CLAHE 保持 CPU；不可用时回退
#   ./scripts/run_vio_live.sh --gpu-clahe      GPU 光流并额外尝试 GPU CLAHE，供单独对比
#   ./scripts/run_vio_live.sh --demo           手持演示：动态初始化 + 开预览窗口 + 不向飞控发送位姿
#   ./scripts/run_vio_live.sh --static         改为静态初始化（先静止 ≥2 秒，再动一下触发）
#   ./scripts/run_vio_live.sh --duration 60    60 秒后自动退出（默认一直跑到手动退出）
#   ./scripts/run_vio_live.sh --out DIR        指定输出目录（默认 out/live_<时间戳>；相对路径以仓库根目录为基准）
#   ./scripts/run_vio_live.sh --debug          调试：同步录制数据集 out/rec_<时间戳> + 保存全量参数/配置快照（可与 --demo 等叠加）
#   ./scripts/run_vio_live.sh --no-pin         关闭自动分簇绑核与 CPU 定频
#   默认相机配置为 640x480；1920x1080 用 -- --camera-config config/camera_1920x1080.yaml
#   ./scripts/run_vio_live.sh -- --no-send     "--" 之后的参数原样传给 vio_live
#
# 每次都会记录：pose.csv（位姿+零偏）、traj.tum（全部估计位姿）、
#               traj_safe.tum（只含健康门限通过的 = 实际发出去的，给 RViz 看这个）、imu.csv。
# 仓库根目录 out/ 下按时间戳命名的日志与录制共享 5 GB 磁盘预算，超限按日期清理。
# 跑完用：python3 src/vio/scripts/analyze_live.py <输出目录>
#
# 终端按 Ctrl-C 退出；--demo 窗口里也可按 q 或 Esc 退出。
set -euo pipefail
SCRIPT_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/$(basename "${BASH_SOURCE[0]}")"
REPO_ROOT="$(cd "$(dirname "$SCRIPT_PATH")/.." && pwd)"
VIO_ROOT="$REPO_ROOT/src/vio"
cd "$REPO_ROOT"

MODE=fly
DURATION=0
STATIC=0
DEBUG=0
GPU=0
GPU_CLAHE=0
OUTDIR=""
PIN_CPUS=1
EXTRA=()
TS="$(date +%Y%m%d_%H%M%S)"

usage() { sed -n '2,/^set -/{ /^set -/d; p; }' "$SCRIPT_PATH" | sed 's/^# \{0,1\}//'; exit 0; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    --static)   STATIC=1; shift ;;
    --fly)      MODE=fly; shift ;;
    --demo)     MODE=demo; shift ;;
    --debug)    DEBUG=1; shift ;;
    --cpu)      GPU=0; GPU_CLAHE=0; shift ;;
    --gpu)      GPU=1; GPU_CLAHE=0; shift ;;
    --gpu-clahe) GPU=1; GPU_CLAHE=1; shift ;;
    --no-pin)   PIN_CPUS=0; shift ;;
    --duration) DURATION="${2:?--duration 需要一个秒数}"; shift 2 ;;
    --out)      OUTDIR="${2:?--out 需要一个目录}"; shift 2 ;;
    -h|--help)  usage ;;
    --)         shift; EXTRA=("$@"); break ;;
    *)          echo "未知参数: $1（要透传给 vio_live 的参数请放在 -- 之后）" >&2; exit 2 ;;
  esac
done

# 在整仓构建和独立构建的产物中选最新的二进制。
BIN=""
BIN_MTIME=0
for cand in "$REPO_ROOT/bin/vio_live" "$REPO_ROOT/build/vio/bin/vio_live" "$VIO_ROOT/build/bin/vio_live"; do
  [[ -x "$cand" ]] || continue
  mt=$(stat -c %Y "$cand" 2>/dev/null || echo 0)
  if (( mt > BIN_MTIME )); then BIN_MTIME=$mt; BIN="$cand"; fi
done
if [[ -z "$BIN" ]]; then
  cat >&2 <<EOF
找不到 vio_live —— 先在仓库根目录编译：
  cd "$REPO_ROOT"
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
  cmake --build build -j\$(nproc) --target vio_live
EOF
  exit 1
fi
echo "[run] 二进制: $BIN  ($(date -d @"$BIN_MTIME" '+%m-%d %H:%M'))"

export PURE_VIO_OPENCL_KLT="$GPU"
export PURE_VIO_OPENCL_CLAHE="$GPU_CLAHE"
if [[ "$GPU" == "1" ]]; then
  export OPENCV_OPENCL_DEVICE=':GPU:'
  # 显式 --gpu 覆盖先前 CPU 测试留下的禁用设置。
  if [[ "${OPENCV_OPENCL_RUNTIME:-}" == "disabled" ]]; then
    unset OPENCV_OPENCL_RUNTIME
  fi
  if [[ -z "${OPENCV_OPENCL_RUNTIME:-}" ]]; then
    # 优先使用系统 PowerVR 库，再尝试当前用户解包到 /tmp 的官方驱动。
    opencl_libdirs=( /usr/local/lib /usr/local/lib/aarch64-linux-gnu /usr/lib/aarch64-linux-gnu /usr/lib )
    for opencl_tmpdir in /tmp/tmp.*; do
      [[ -d "$opencl_tmpdir" && -O "$opencl_tmpdir" && ! -L "$opencl_tmpdir" ]] || continue
      opencl_libdirs+=( "$opencl_tmpdir/root/usr/lib" )
    done
    for opencl_libdir in "${opencl_libdirs[@]}"; do
      for opencl_runtime in "$opencl_libdir"/libPVROCL.so*; do
        [[ -f "$opencl_runtime" ]] || continue
        export OPENCV_OPENCL_RUNTIME="$opencl_runtime"
        break 2
      done
    done
  fi
  if [[ -n "${OPENCV_OPENCL_RUNTIME:-}" && -f "$OPENCV_OPENCL_RUNTIME" ]]; then
    # libPVROCL 的 libsrv_um / libusc 等依赖也在同一目录。
    opencl_libdir="$(dirname "$(realpath -e -- "$OPENCV_OPENCL_RUNTIME")")"
    export LD_LIBRARY_PATH="$opencl_libdir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  fi
  echo "[run] KLT=请求使用 OpenCL GPU（金字塔 + 双向光流；不可用时回退 CPU）"
  echo "[run] CLAHE=$([[ "$GPU_CLAHE" == 1 ]] && echo GPU请求 || echo CPU)"
  echo "[run] OpenCL 运行库: ${OPENCV_OPENCL_RUNTIME:-系统默认}"
else
  export OPENCV_OPENCL_RUNTIME=disabled
  echo "[run] KLT=CPU，CLAHE=CPU（OpenCL 已禁用）"
fi

CONFIG_YAML="config/camera.yaml"
DRIVER_YAML="config/driver.yaml"
REC_DIR=""
RECORD_EXPLICIT=0
for ((i=0; i<${#EXTRA[@]}; i++)); do
  case "${EXTRA[i]}" in
    --camera-config|--driver-config|--record)
      flag="${EXTRA[i]}"
      i=$((i + 1))
      if (( i == ${#EXTRA[@]} )); then
        echo "[run] $flag 需要一个路径" >&2
        exit 2
      fi
      case "$flag" in
        --camera-config) CONFIG_YAML="${EXTRA[i]}" ;;
        --driver-config) DRIVER_YAML="${EXTRA[i]}" ;;
        --record) REC_DIR="${EXTRA[i]}"; RECORD_EXPLICIT=1 ;;
      esac
      ;;
  esac
done

# 与 vio_live 一样，先在工作目录查找，再从实际二进制位置向上查找。
BIN_DIR="$(dirname "$(realpath -e -- "$BIN")")"
locate_config() {
  local path="$1" dir="$BIN_DIR"
  if [[ -n "$path" && "$path" != /* && ! -e "$path" ]]; then
    while [[ "$dir" != / ]]; do
      if [[ -e "$dir/$path" ]]; then
        path="$dir/$path"
        break
      fi
      dir="$(dirname "$dir")"
    done
  fi
  printf '%s\n' "$path"
}
CONFIG_YAML="$(locate_config "$CONFIG_YAML")"
DRIVER_YAML="$(locate_config "$DRIVER_YAML")"

VIO_CFG_DIR=""
if [[ -f "$CONFIG_YAML" ]]; then
  VIO_CFG_RAW="$(sed -nE '/^[[:space:]]*vio_config_dir[[:space:]]*:/ { s/^[^:]*:[[:space:]]*//; p; q; }' "$CONFIG_YAML")"
  # 保留引号内的空格和 #，去掉普通标量末尾的注释和空白。
  case "$VIO_CFG_RAW" in
    \"*) VIO_CFG_RAW="${VIO_CFG_RAW:1}"; VIO_CFG_RAW="${VIO_CFG_RAW%%\"*}" ;;
    \'*) VIO_CFG_RAW="${VIO_CFG_RAW:1}"; VIO_CFG_RAW="${VIO_CFG_RAW%%\'*}" ;;
    *) VIO_CFG_RAW="${VIO_CFG_RAW%%#*}"; VIO_CFG_RAW="${VIO_CFG_RAW%"${VIO_CFG_RAW##*[![:space:]]}"}" ;;
  esac
  VIO_CFG_DIR="$(locate_config "$VIO_CFG_RAW")"
fi
VIO_CFG_DIR_DISP="src/vio/config/gemini_640x480"
if [[ -d "$VIO_CFG_DIR" ]]; then
  VIO_CFG_DIR="$(realpath -e -- "$VIO_CFG_DIR")"
  VIO_CFG_DIR_DISP="${VIO_CFG_DIR#"$REPO_ROOT/"}"
fi

# 只管理仓库根目录 out/ 下标准命名的一级目录（含旧版本产生的日志）。
LOG_LIMIT_BYTES=5000000000
LOG_NAME_RE='^(live|rec)_([0-9]{8}_[0-9]{6}(_[0-9]{3,})?)$'
mkdir -p "$REPO_ROOT/out"
LOG_ROOT="$(realpath -e -- "$REPO_ROOT/out")"
declare -A OUTPUT_LOCKS=()

lock_managed_output() {
  local path name fd
  path="$(realpath -m -- "$1")"
  [[ "$path" == "$LOG_ROOT/"* ]] || return 0
  name="${path#"$LOG_ROOT/"}"
  name="${name%%/*}"
  [[ "$name" =~ $LOG_NAME_RE ]] || return 0
  [[ -z "${OUTPUT_LOCKS[$name]:-}" ]] || return 0
  exec {fd}< "$LOG_ROOT/$name"
  if ! flock -nx "$fd"; then
    echo "[run] 输出目录正在使用：$LOG_ROOT/$name" >&2
    exit 1
  fi
  OUTPUT_LOCKS[$name]=$fd
}

prune_logs() (
  cd "$LOG_ROOT" || return 1
  exec 9< . || return 1
  flock -x 9 || return 1
  shopt -s nullglob
  local dir tag size sizes total=0 removed
  local -a dirs=() group=()
  local -A run_sizes=()
  for dir in live_* rec_*; do
    if [[ "$dir" =~ $LOG_NAME_RE && -d "$dir" && ! -L "$dir" ]]; then
      dirs+=( "$dir" )
    fi
  done
  (( ${#dirs[@]} > 0 )) || return 0

  # 统计实际分配的磁盘块。同一时间戳的 live/rec 一起回收，保持回放配套文件完整。
  sizes="$(nice -n 10 du -x -s -B1 --count-links -- "${dirs[@]}")" || return 1
  while IFS=$'\t' read -r size dir; do
    tag="${dir#*_}"
    run_sizes[$tag]=$(( ${run_sizes[$tag]:-0} + size ))
    total=$(( total + size ))
  done <<< "$sizes"
  (( total > LOG_LIMIT_BYTES )) || return 0

  while IFS= read -r tag; do
    group=()
    for dir in "live_$tag" "rec_$tag"; do
      [[ -d "$dir" && ! -L "$dir" ]] && group+=( "$dir" )
    done
    if (
      for dir in "${group[@]}"; do
        # 不跨挂载点，也不碰仍被其他 vio_live 启动脚本持有的目录。
        if mountpoint -q -- "$dir"; then exit 1; fi
        exec {fd}< "$dir" || exit 1
        flock -nx "$fd" || exit 1
      done
      rm -rf --one-file-system -- "${group[@]}"
    ); then
      removed="${group[*]}"
      echo "[run] 超过 5 GB，已清理旧记录：$removed"
      total=$(( total - run_sizes[$tag] ))
      (( total > LOG_LIMIT_BYTES )) || return 0
    fi
  done < <(printf '%s\n' "${!run_sizes[@]}" | LC_ALL=C sort -V)
  return 2
)

check_log_budget() {
  local result=0
  prune_logs || result=$?
  case "$result" in
    1) echo "[run] 无法检查 VIO 日志磁盘用量：$LOG_ROOT" >&2 ;;
    2) echo "[run] 日志超过 5 GB，剩余目录正在写入或无法清理，稍后重查" >&2 ;;
  esac
}

# 分配名字及持有输出目录锁要和清理互斥。目录锁会随写入进程退出而释放。
exec {budget_fd}< "$LOG_ROOT"
flock -x "$budget_fd"
base_ts="$TS"
seq=0
while [[ -e "$LOG_ROOT/live_$TS" || -L "$LOG_ROOT/live_$TS" ||
         -e "$LOG_ROOT/rec_$TS" || -L "$LOG_ROOT/rec_$TS" ]]; do
  seq=$(( seq + 1 ))
  printf -v TS '%s_%03d' "$base_ts" "$seq"
done
[[ -n "$OUTDIR" ]] || OUTDIR="out/live_$TS"
AUTO_RECORD=0
if [[ "$DEBUG" == "1" && "$RECORD_EXPLICIT" == "0" ]]; then
  REC_DIR="out/rec_$TS"
  AUTO_RECORD=1
fi
if [[ -n "$REC_DIR" && "$(realpath -m -- "$OUTDIR")" == "$(realpath -m -- "$REC_DIR")" ]]; then
  echo "[run] --out 和 --record 需要使用不同的目录，两种 IMU 日志的格式不同" >&2
  exit 2
fi
mkdir -p -- "$OUTDIR"
lock_managed_output "$OUTDIR"
if [[ -n "$REC_DIR" ]]; then
  mkdir -p -- "$REC_DIR"
  lock_managed_output "$REC_DIR"
fi
exec {budget_fd}<&-

release_output_locks() {
  local fd
  for fd in "${OUTPUT_LOCKS[@]}"; do
    exec {fd}<&-
  done
  OUTPUT_LOCKS=()
}

BUDGET_PID=''
finish_log_budget() {
  if [[ -n "$BUDGET_PID" ]]; then
    kill "$BUDGET_PID" 2>/dev/null || true
    wait "$BUDGET_PID" 2>/dev/null || true
    BUDGET_PID=''
  fi
  release_output_locks
  check_log_budget
}
trap finish_log_budget EXIT
check_log_budget

OUTDIR_DISP="$OUTDIR"

ARGS=(
  --imu-log      "$OUTDIR/imu.csv"
  --csv-out      "$OUTDIR/pose.csv"
  --tum-out      "$OUTDIR/traj.tum"
  --safe-tum-out "$OUTDIR/traj_safe.tum"
  --view-shot-prefix "$OUTDIR/shot"
)

if [[ "$MODE" == "fly" ]]; then
  # 曝光和测光统一由 camera_server 配置；消费者只控制位姿发送。
  # 失效保护默认开，LOST 期间不发位姿。
  echo "[run] 模式=飞行（会真的往飞控发 ODOMETRY）"
else
  # 手持演示：只读相机服务并显示，不发送位姿。
  ARGS+=( --view --no-send )
  echo "[run] 模式=手持演示（不发飞控）"
fi

if [[ "$STATIC" == "1" ]]; then
  ARGS+=( --static-init )
  echo "[run] 初始化=静态：先静止 ≥2 秒，然后动一下触发"
else
  echo "[run] 初始化=动态"
fi

[[ "$DURATION" != "0" ]] && ARGS+=( --duration "$DURATION" )

[[ "$AUTO_RECORD" == "0" ]] || ARGS+=( --record "$REC_DIR" )
REC_DIR_DISP="$REC_DIR"
if [[ "$DEBUG" == "1" ]]; then
  echo "[run] 调试模式：全量参数快照见 $OUTDIR_DISP/params/"
  [[ -z "$REC_DIR" ]] || echo "[run] 录制数据集到 $REC_DIR_DISP"
fi

echo "[run] 默认自动启停 camera_server（复用外部服务请加 -- --external-camera）；曝光、增益、测光和深度流由 config/camera.yaml 管理"
echo "[run] 输出目录: $OUTDIR_DISP"

# -----------------------------------------------------------------------------
# 多核分簇绑核与定频（尤其针对 Orange Pi 等 8 核 ARM 大小簇/双簇板卡）：
#   1) 非阻塞尝试把 scaling_governor 切到 performance（无免密权限则仅提示，绝不阻塞启动）；
#   2) 自动按 cpuinfo_max_freq 识别高频簇给 PURE_VIO_CPUS、其余簇给 PURE_CAM_CPUS；
#      对称多核 ARM（>=6 核）则将前 1/3~1/2 核给 camera_server，后半簇给 vio_live。
#      外部显式传入 PURE_VIO_CPUS / PURE_CAM_CPUS 或加 --no-pin 时尊重外部设置。
# -----------------------------------------------------------------------------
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
    for cd in "${cpu_dirs[@]}"; do
      [[ -d "$cd" ]] || continue
      cid="${cd##*cpu}"
      if [[ -f "$cd/online" && "$(cat "$cd/online" 2>/dev/null || echo 1)" != "1" ]]; then
        continue
      fi
      online_cpus+=("$cid")
      if [[ -f "$cd/cpufreq/cpuinfo_max_freq" ]]; then
        f="$(cat "$cd/cpufreq/cpuinfo_max_freq" 2>/dev/null || echo 0)"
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
        # 异构大小核/高低频双簇：>=90% 最高频的核心划给 VIO，低频簇划给 camera_server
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
        # 对称多核 ARM（例如双 4 核簇同频）：前半核簇给相机解码与系统中断，后半核簇专供 VIO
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
  else
    echo "[run] 使用外部指定绑核: PURE_VIO_CPUS=${PURE_VIO_CPUS:-未设}  PURE_CAM_CPUS=${PURE_CAM_CPUS:-未设}"
  fi
fi

CMD=( "$BIN" "${ARGS[@]}" "${EXTRA[@]}" )
printf -v CMD_DISPLAY '%q ' "${CMD[@]}"
CMD_DISPLAY="${CMD_DISPLAY% }"
echo "[run] 命令: $CMD_DISPLAY"
echo

snapshot_params() {
  local dest="$1"
  mkdir -p "$dest"

  [[ ! -f "$CONFIG_YAML" ]] || cp -- "$CONFIG_YAML" "$dest/camera.yaml"
  [[ ! -f "$DRIVER_YAML" ]] || cp -- "$DRIVER_YAML" "$dest/driver.yaml"

  if [[ -n "$VIO_CFG_DIR" && -d "$VIO_CFG_DIR" ]]; then
    mkdir -p "$dest/vio_config"
    cp -rL -- "$VIO_CFG_DIR/." "$dest/vio_config/"
  else
    echo "[run] 未找到估计器配置目录，检查 $CONFIG_YAML 中的 vio_config_dir" >&2
  fi

  {
    echo "# git rev-parse HEAD"
    git -C "$REPO_ROOT" rev-parse HEAD 2>/dev/null || echo "unknown"
    echo "# git status --short"
    git -C "$REPO_ROOT" status --short 2>/dev/null || true
    echo "# git diff HEAD"
    git -C "$REPO_ROOT" diff --no-ext-diff HEAD 2>/dev/null || true
  } > "$dest/git_state.txt" || true

  {
    echo "# uname -a"
    uname -a || true
    echo "# nproc"
    nproc 2>/dev/null || true
    echo "# scaling_governor"
    if compgen -G '/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_governor' >/dev/null; then
      cat /sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_governor 2>/dev/null | sort | uniq -c || true
    fi
    echo "# env (PURE_ / OMP_ / OPENCV_)"
    (env | grep -E '^(PURE_|OMP_|OPENCV_)' || true) | sort || true
  } > "$dest/env.txt" || true

  "$BIN" --help > "$dest/vio_live_help.txt" 2>&1 || true

  printf '%s\n' "$CMD_DISPLAY" > "$dest/cmdline.txt"
}

#=============================================================================
# 【2026-10-23】运行条件留痕。教训：ver1 与 ver2 只差"走得多快"，但 ver2 当时
# 没 tee 控制台，事后要花时间从 SDK 日志里挖当时的曝光/增益。
# 现在把参数、二进制时间戳、配置指纹一起写进 run_meta.txt，
# 并**强制** tee 到 $OUTDIR/console.log —— 不再依赖手打重定向。
#=============================================================================
REC_PROTECTED=0
[[ -z "$REC_DIR" || ! -e "$REC_DIR/images.csv" ]] || REC_PROTECTED=1

if [[ "$DEBUG" == "1" ]]; then
  snapshot_params "$OUTDIR/params"
  if [[ -n "$REC_DIR" && "$REC_PROTECTED" == "0" ]]; then
    mkdir -p -- "$REC_DIR/params"
    cp -r -- "$OUTDIR/params/." "$REC_DIR/params/"
  fi
fi

META="$OUTDIR/run_meta.txt"
{
  echo "started: $(date -Is)"
  echo "argv: $CMD_DISPLAY"
  echo "mode: $MODE"
  echo "debug: $DEBUG"
  echo "opencl_klt: ${PURE_VIO_OPENCL_KLT:-0}"
  echo "opencl_clahe: ${PURE_VIO_OPENCL_CLAHE:-0}"
  echo "opencl_runtime: ${OPENCV_OPENCL_RUNTIME:-default}"
  echo "opencl_device: ${OPENCV_OPENCL_DEVICE:-default}"
  echo "binary: $BIN"
  echo "binary_mtime: $(date -d @"$BIN_MTIME" -Is)"
  echo "binary_md5: $(md5sum "$BIN" | awk '{print $1}')"
  echo "config: $CONFIG_YAML"
  if [[ -f "$CONFIG_YAML" ]]; then
    echo "config_md5: $(md5sum "$CONFIG_YAML" | awk '{print $1}')"
    echo "config_mtime: $(date -r "$CONFIG_YAML" -Is)"
  fi
  echo "driver_config: $DRIVER_YAML"
  if [[ -f "$DRIVER_YAML" ]]; then
    echo "driver_config_md5: $(md5sum "$DRIVER_YAML" | awk '{print $1}')"
    echo "driver_config_mtime: $(date -r "$DRIVER_YAML" -Is)"
  fi
  echo "record_dir: ${REC_DIR:--}"
  echo "host: $(hostname)  user: ${USER:-unknown}"
} > "$META"
if [[ -n "$REC_DIR" && "$REC_PROTECTED" == "0" ]]; then
  cp "$META" "$REC_DIR/run_meta.txt" 2>/dev/null || true
fi

# 录制长时间运行时也回收旧记录，退出时再按最终占用检查一次。
run_pid=$BASHPID
(
  trap - EXIT
  trap 'kill "${sleep_pid:-}" 2>/dev/null || true; exit 0' TERM
  release_output_locks
  while true; do
    sleep 15 >/dev/null 2>&1 &
    sleep_pid=$!
    wait "$sleep_pid" || exit 0
    kill -0 "$run_pid" 2>/dev/null || exit 0
    check_log_budget
  done
) &
BUDGET_PID=$!

set +e
"${CMD[@]}" 2>&1 | tee "$OUTDIR/console.log" \
  | grep -vE '^\[[0-9]{2}/[0-9]{2} [0-9:.]+\]'
RC=${PIPESTATUS[0]}
set -e
# 记录退出状态；相机实际曝光/增益请查 camera_server 日志。
{
  echo "ended: $(date -Is)"
  echo "rc: $RC"
  grep -aoE '锁定：曝光 [0-9.]+ ms 增益 [0-9]+ → 灰度 [0-9.]+' "$OUTDIR/console.log" | tail -1 || true
  grep -aoE '运动上限 [0-9.]+°/s' "$OUTDIR/console.log" | tail -1 || true
  grep -aoE '平移上限 ≈ [0-9.]+×Z m/s' "$OUTDIR/console.log" | tail -1 || true
  echo "deperr_collapse_hits: $(grep -ac '深度一致性崩塌' "$OUTDIR/console.log" || true)"
} >> "$META"
if [[ -n "$REC_DIR" && "$REC_PROTECTED" == "0" ]]; then
  cp "$META" "$REC_DIR/run_meta.txt" 2>/dev/null || true
fi

trap - EXIT
finish_log_budget

echo
if [[ ! -d "$OUTDIR" ]]; then
  echo "[run] 本次日志已按 5 GB 磁盘预算清理"
elif [[ -s "$OUTDIR/pose.csv" ]]; then
  echo "[run] 完事。分析这次的数据："
  echo "      python3 src/vio/scripts/analyze_live.py $OUTDIR_DISP"
else
  echo "[run] 没生成位姿文件（没初始化成功？）检查上面的 [CAM]/[VIO] 日志和 camera_server 状态" >&2
fi
if [[ -n "$REC_DIR" && "$REC_PROTECTED" == "0" && -s "$REC_DIR/images.csv" ]]; then
  if [[ -d "$REC_DIR/params/vio_config" ]]; then
    REPLAY_CFG_DISP="$REC_DIR_DISP/params/vio_config"
  else
    REPLAY_CFG_DISP="$VIO_CFG_DIR_DISP"
  fi
  echo "[run] 离线回放录制数据集："
  printf '      ./bin/vio_offline --dataset %q --config-dir %q --init-threads 1 --tum-out %q\n' \
    "$REC_DIR_DISP" "$REPLAY_CFG_DISP" "$OUTDIR_DISP/replay.tum"
fi
exit "$RC"
