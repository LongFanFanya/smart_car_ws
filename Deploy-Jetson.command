#!/bin/bash
# 单 SSH 会话，严格校验已有主机记录。只传软件，不启动实车驱动。
set -eo pipefail
cd "$(dirname "$0")"
./car test
dest="${CAR_SSH:-}"
if [[ -z "$dest" && -f .jetson-ssh ]]; then
  dest=$(cat .jetson-ssh)
fi
if [[ -z "$dest" ]]; then
  read -r -p "Jetson SSH 目标（用户名@主机地址，不含密码） " dest
fi
if [[ ! "$dest" =~ ^[a-zA-Z0-9_][a-zA-Z0-9_.-]*@[a-zA-Z0-9][a-zA-Z0-9.-]*$ ]]; then
  echo "请使用 用户名@主机名 或 用户名@IPv4地址"
  exit 2
fi
mkdir -p log
log="log/jetson-$(date +%Y%m%d-%H%M%S).log"
echo "目标 $dest，输出保存到 $log。若出现密码提示，请在此终端输入。"
remote='set -eo pipefail
umask 077
test "$(uname -m)" = aarch64 || { echo "不是预期的 ARM64 主机"; exit 1; }
test -f /opt/ros/humble/setup.bash || { echo "缺少 ROS Humble"; exit 1; }
hostname
mkdir -p "$HOME/smart-car-releases"
work=$(mktemp -d "$HOME/smart-car-releases/car-XXXXXXXX")
echo "本次独立目录 $work"
cd "$work"
tar -xzf -
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION
./car build
./car ros-test
link="$HOME/smart-car-current"
if [ -e "$link" ] && [ ! -L "$link" ]; then echo "已有同名真实目录，未覆盖。使用 $work"; exit 1; fi
if [ -L "$link" ]; then
  case "$(readlink "$link")" in
    "$HOME"/smart-car-releases/car-*) echo "旧版保留于 $(readlink "$link")" ;;
    *) echo "同名链接不是本工具创建，未修改。使用 $work"; exit 1 ;;
  esac
fi
ln -s "$work" "$work/.current"
mv -Tf "$work/.current" "$link"
echo "编译和 ROS 合成联调通过。设备和模型状态见上方输出。"
echo "在 Jetson 桌面终端运行 ~/smart-car-current/car inspect"'
export COPYFILE_DISABLE=1
tar -czf - --exclude=.DS_Store --exclude=__pycache__ --exclude='*.pyc' --exclude='*.egg-info' \
    src tools car README.md docs/mission-check.md docs/sweep.html | ssh -T -o ConnectTimeout=8 -o StrictHostKeyChecking=yes "$dest" \
    "bash -c '$remote'" 2>&1 | tee "$log"
