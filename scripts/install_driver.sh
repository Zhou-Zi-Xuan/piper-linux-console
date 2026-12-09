#!/usr/bin/env bash
# One-click installation of the patched AgileX ROS 2 driver (agx_arm_ros) and pyAgxArm SDK.
set -eo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ros_distro="${ROS_DISTRO:-jazzy}"
ros_setup="/opt/ros/${ros_distro}/setup.bash"
agx_base_commit="5051114"

if [[ ! -f "$ros_setup" ]]; then
    echo "未找到 ROS 2 环境：$ros_setup。请先安装 ROS 2 ${ros_distro}，或通过 ROS_DISTRO 指定发行版。" >&2
    exit 1
fi

echo "==> 1/4 创建 SDK 虚拟环境并安装 pyAgxArm"
if [[ ! -d "$repo_dir/.venv" ]]; then
    /usr/bin/python3 -m venv --system-site-packages "$repo_dir/.venv"
fi
"$repo_dir/.venv/bin/pip" install --upgrade pip
"$repo_dir/.venv/bin/pip" install --upgrade "git+https://github.com/agilexrobotics/pyAgxArm.git" numpy scipy

echo "==> 2/4 拉取上游 agilexrobotics/agx_arm_ros (${agx_base_commit})"
mkdir -p "$repo_dir/ros2_ws/src"
agx_dir="$repo_dir/ros2_ws/src/agx_arm_ros"
if [[ ! -d "$agx_dir/.git" ]]; then
    git clone -b ros2 https://github.com/agilexrobotics/agx_arm_ros.git "$agx_dir"
fi
git -C "$agx_dir" fetch origin ros2
git -C "$agx_dir" checkout --force "$agx_base_commit"

echo "==> 3/4 应用 PiPER 上位机增强补丁（重力补偿 / 安全门控 / 诊断时间戳）"
git -C "$agx_dir" apply "$repo_dir/patches/agx_arm_ros_piper_console.patch"

echo "==> 4/4 编译 ROS 2 驱动工作空间"
source "$ros_setup"
cd "$repo_dir/ros2_ws"
colcon build --symlink-install --packages-select agx_arm_msgs agx_arm_description agx_arm_ctrl

echo ""
echo "安装完成！接下来可以："
echo "  1. 配置 CAN：  bash $repo_dir/scripts/setup_can.sh can_piper 1000000"
echo "  2. 启动驱动：  bash $repo_dir/scripts/start_driver.sh --arm-type piper_x"
echo "  3. 打开上位机：bash $repo_dir/scripts/run_panel.sh"
