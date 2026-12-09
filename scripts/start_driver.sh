#!/usr/bin/env bash
# Start one official AgileX PiPER series ROS 2 driver and optionally auto-home.
# Usage:
#   ./scripts/start_driver.sh [--arm-type piper|piper_h|piper_l|piper_x] \
#       [--can-port can_piper] [--namespace ''] [--effector agx_gripper] \
#       [--multi-arm] [--no-home] [--check] [ros2 launch args...]
set -eo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ros_distro="${ROS_DISTRO:-jazzy}"
ros_setup="/opt/ros/${ros_distro}/setup.bash"

if [[ ! -f "$ros_setup" ]]; then
    echo "未找到 ROS 2 环境：$ros_setup。" >&2
    exit 1
fi
source "$ros_setup"

ws_setup="${PIPERX_ROS_SETUP:-}"
if [[ -z "$ws_setup" ]]; then
    for candidate in \
        "$repo_dir/ros2_ws/install/setup.bash" \
        "$repo_dir/../../common/ros2_ws/install/setup.bash"; do
        if [[ -f "$candidate" ]]; then
            ws_setup="$candidate"
            break
        fi
    done
fi
if [[ -z "$ws_setup" || ! -f "$ws_setup" ]]; then
    echo "未找到已编译的 agx_arm_ros 工作空间；请先运行 scripts/install_driver.sh 或设置 PIPERX_ROS_SETUP。" >&2
    exit 1
fi
source "$ws_setup"

arm_type="${PIPER_ARM_TYPE:-piper_x}"
can_port="${PIPER_CAN_PORT:-can_piper}"
namespace="${PIPER_NAMESPACE:-}"
effector_type="${PIPER_EFFECTOR_TYPE:-agx_gripper}"
speed_percent="${PIPER_SPEED_PERCENT:-10}"
auto_home=1
multi_arm=0
startup_options=()
launch_args=()

while [[ $# -gt 0 ]]; do
    case "$1" in
        --check)
            startup_options+=(--check)
            auto_home=0
            shift
            ;;
        --no-home)
            auto_home=0
            shift
            ;;
        --home)
            auto_home=1
            shift
            ;;
        --multi-arm)
            multi_arm=1
            shift
            ;;
        --arm-type)
            arm_type="${2:?--arm-type requires piper|piper_h|piper_l|piper_x}"
            shift 2
            ;;
        --can-port|--can-channel)
            can_port="${2:?--can-port requires a SocketCAN interface name}"
            shift 2
            ;;
        --namespace)
            namespace="${2:?--namespace requires a ROS namespace}"
            shift 2
            ;;
        --effector)
            effector_type="${2:?--effector requires an effector type}"
            shift 2
            ;;
        --speed)
            speed_percent="${2:?--speed requires 1-20}"
            shift 2
            ;;
        -h|--help)
            sed -n '2,6p' "${BASH_SOURCE[0]}"
            exit 0
            ;;
        *)
            launch_args+=("$1")
            shift
            ;;
    esac
done

for arg in "${launch_args[@]}"; do
    case "$arg" in
        can_port:=*) can_port="${arg#can_port:=}" ;;
        arm_type:=*) arm_type="${arg#arm_type:=}" ;;
        namespace:=*) namespace="${arg#namespace:=}" ;;
    esac
done

namespace="${namespace#/}"
namespace="${namespace%/}"

startup_options+=(--can-channel "$can_port" --arm-type "$arm_type")
if [[ -n "$namespace" ]]; then
    startup_options+=(--namespace "$namespace" --multi-arm)
elif (( multi_arm )); then
    startup_options+=(--multi-arm)
fi
if (( auto_home )); then
    startup_options+=(--auto-home)
fi

exec /usr/bin/python3 "$repo_dir/console/piperx_startup.py" "${startup_options[@]}" -- \
    ros2 launch agx_arm_ctrl start_single_agx_arm.launch.py \
    "can_port:=$can_port" "namespace:=$namespace" "arm_type:=$arm_type" \
    "effector_type:=$effector_type" auto_enable:=false control_enabled:=false \
    fast_mode:=false "speed_percent:=$speed_percent" "${launch_args[@]}"
