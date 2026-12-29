#!/bin/bash
# 真机键盘遥控脚本
#
# 用法（在工控机上）：
#   bash ~/dock_arm_wheel_robot/dock_robot_ws/scripts/keyboard_teleop.sh
#
# 行为：
#   1) 如果底盘串口驱动 (wheeltec_robot_node) 没在跑，脚本会在后台启动
#      turn_on_wheeltec_robot/base_serial.launch.py；
#   2) 如果已经在跑（例如建图/导航已经启动了底盘），则直接启动键盘遥控；
#   3) 键盘遥控退出（Ctrl+C）时，如果底盘是本脚本启动的，会一并停掉。
#
# 键盘（wheeltec_keyboard）：
#   u i o
#   j k l
#   m , .
#   q/z 加减最大速度，w/x 只调线速度，e/c 只调角速度，空格或 k 停车，Ctrl+C 退出

cd "$(dirname "$0")/.." || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash

BASE_PID=""
BASE_LOG="/tmp/keyboard_base.log"

if pgrep -f 'wheeltec_robot_node' >/dev/null 2>&1; then
    echo "[keyboard_teleop] 检测到底盘驱动已在运行，直接启动键盘遥控"
else
    echo "[keyboard_teleop] 启动底盘串口驱动 (base_serial.launch.py)..."
    setsid ros2 launch turn_on_wheeltec_robot base_serial.launch.py > "$BASE_LOG" 2>&1 &
    BASE_PID=$!

    # 等 /odom 出现，最多 10 秒
    for i in $(seq 1 20); do
        if timeout 2 ros2 topic list 2>/dev/null | grep -qx '/odom'; then
            break
        fi
        sleep 0.5
    done

    if ! pgrep -f 'wheeltec_robot_node' >/dev/null 2>&1; then
        echo "[keyboard_teleop] 底盘驱动启动失败，日志：$BASE_LOG"
        tail -5 "$BASE_LOG"
        exit 1
    fi
    echo "[keyboard_teleop] 底盘串口已打开，/odom 已发布"
fi

cleanup() {
    trap - EXIT INT TERM HUP
    if [ -n "$BASE_PID" ]; then
        echo
        echo "[keyboard_teleop] 停止底盘驱动"
        # 底盘 launch 用 setsid 起了独立进程组，整组发 SIGINT
        kill -INT -- "-$BASE_PID" 2>/dev/null || kill -INT "$BASE_PID" 2>/dev/null
        sleep 2
        if kill -0 "$BASE_PID" 2>/dev/null; then
            kill -TERM -- "-$BASE_PID" 2>/dev/null || kill "$BASE_PID" 2>/dev/null
        fi
    fi
}
trap cleanup EXIT INT TERM HUP

echo "[keyboard_teleop] 键盘遥控已启动（Ctrl+C 退出）"
ros2 run wheeltec_robot_keyboard wheeltec_keyboard
