#!/usr/bin/env bash
# Launch the standalone AgileX PiPER series Dual-Arm Qt console.
# Passing --demo runs completely offline without ROS 2 or CAN hardware.
set -eo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ros_distro="${ROS_DISTRO:-jazzy}"
ros_setup="/opt/ros/${ros_distro}/setup.bash"

if [[ " ${*} " != *" --demo "* ]]; then
    if [[ ! -f "$ros_setup" ]]; then
        echo "未找到 ROS 2 ${ros_distro}；可用 --demo 运行双臂离线演示界面。" >&2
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
fi

exec /usr/bin/python3 "$repo_dir/console/piper_dual_panel.py" "$@"
