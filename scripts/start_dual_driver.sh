#!/usr/bin/env bash
# Launch two isolated AgileX PiPER series ROS 2 drivers (left_arm + right_arm).
# Usage:
#   ./scripts/start_dual_driver.sh [--arm-type piper_x] \
#       [--left-arm-type piper_x] [--right-arm-type piper_x] \
#       [--left-can can_left] [--right-can can_right] \
#       [--left-ns left_arm] [--right-ns right_arm] [--no-home] [--check]
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
left_arm="${PIPER_LEFT_ARM_TYPE:-${PIPER_ARM_TYPE:-piper_x}}"
right_arm="${PIPER_RIGHT_ARM_TYPE:-${PIPER_ARM_TYPE:-piper_x}}"
left_can="${PIPER_LEFT_CAN:-can_left}"
right_can="${PIPER_RIGHT_CAN:-can_right}"
left_ns="${PIPER_LEFT_NS:-left_arm}"
right_ns="${PIPER_RIGHT_NS:-right_arm}"
effector="${PIPER_EFFECTOR_TYPE:-agx_gripper}"
speed="${PIPER_SPEED_PERCENT:-10}"
extra_flags=()
check_only=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        --arm-type)
            left_arm="${2:?--arm-type requires a model}"
            right_arm="$2"
            shift 2
            ;;
        --left-arm-type) left_arm="${2:?missing value}"; shift 2 ;;
        --right-arm-type) right_arm="${2:?missing value}"; shift 2 ;;
        --left-can) left_can="${2:?missing value}"; shift 2 ;;
        --right-can) right_can="${2:?missing value}"; shift 2 ;;
        --left-ns) left_ns="${2:?missing value}"; shift 2 ;;
        --right-ns) right_ns="${2:?missing value}"; shift 2 ;;
        --effector) effector="${2:?missing value}"; shift 2 ;;
        --speed) speed="${2:?missing value}"; shift 2 ;;
        --check) check_only=1; extra_flags+=(--check); shift ;;
        --no-home|--home) extra_flags+=("$1"); shift ;;
        -h|--help)
            sed -n '2,8p' "${BASH_SOURCE[0]}"
            exit 0
            ;;
        *)
            echo "未知参数：$1" >&2
            exit 2
            ;;
    esac
done

if [[ "$left_can" == "$right_can" ]]; then
    echo "错误：左臂与右臂不能共用同一个 CAN 接口（当前均为 $left_can）。" >&2
    exit 1
fi
if [[ "${left_ns#/}" == "${right_ns#/}" ]]; then
    echo "错误：左臂与右臂不能共用同一个 ROS 命名空间（当前均为 $left_ns）。" >&2
    exit 1
fi

if (( check_only )); then
    bash "$script_dir/start_driver.sh" --arm-type "$left_arm" --can-port "$left_can" \
        --namespace "$left_ns" --effector "$effector" --speed "$speed" "${extra_flags[@]}"
    bash "$script_dir/start_driver.sh" --arm-type "$right_arm" --can-port "$right_can" \
        --namespace "$right_ns" --effector "$effector" --speed "$speed" "${extra_flags[@]}"
    exit 0
fi

pids=()
cleanup() {
    for pid in "${pids[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill -INT "$pid" 2>/dev/null || true
        fi
    done
    wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

echo "==> 启动左臂驱动 (model=$left_arm, can=$left_can, ns=/$left_ns)"
bash "$script_dir/start_driver.sh" --arm-type "$left_arm" --can-port "$left_can" \
    --namespace "$left_ns" --effector "$effector" --speed "$speed" "${extra_flags[@]}" &
pids+=($!)

sleep 0.4

echo "==> 启动右臂驱动 (model=$right_arm, can=$right_can, ns=/$right_ns)"
bash "$script_dir/start_driver.sh" --arm-type "$right_arm" --can-port "$right_can" \
    --namespace "$right_ns" --effector "$effector" --speed "$speed" "${extra_flags[@]}" &
pids+=($!)

wait -n "${pids[@]}" || true
cleanup
