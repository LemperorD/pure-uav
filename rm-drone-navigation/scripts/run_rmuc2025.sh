#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
arena="$root/sim/rmuc2025"
export GZ_SIM_RESOURCE_PATH="$arena/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

if ! command -v gz >/dev/null || ! gz sim --versions >/dev/null 2>&1; then
    echo "Gazebo Sim is required. Install Gazebo Harmonic (gz-sim 8)." >&2
    exit 1
fi

case "${1:-}" in
    --headless)
        shift
        exec gz sim -r -s --headless-rendering "$@" "$arena/arena.sdf"
        ;;
    --help|-h)
        printf 'Usage: %s [--headless] [gz sim options]\n' "$0"
        ;;
    *)
        exec gz sim -r "$@" "$arena/arena.sdf"
        ;;
esac
