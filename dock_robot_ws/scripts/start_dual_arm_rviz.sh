#!/bin/bash
# 真机一键启动：左右双臂 + MoveIt + RViz
#
# 用法：
#   bash scripts/start_dual_arm_rviz.sh
#
# 实际执行：
#   ros2 launch dock_robot_bringup dock_robot_moveit.launch.py
#   - ros2_control（ArmHardwareInterface，CAN1=左臂、CAN2=右臂）
#   - joint_state_broadcaster + left_arm_controller + right_arm_controller
#   - move_group + RViz（moveit.rviz）
#
# 前提 / 注意：
#   - 先打开双臂电机电源，插好 ZLG USBCAN-II，并确认没有别的程序占用 CAN
#   - 电机无抱闸，启动前清空机械臂周围，确认急停/断电方式
#   - 本脚本会激活 ros2_control，控制器会向电机下发当前位置保持指令
#   - 本脚本只负责启动；位置换算和零点必须先确认好，不要在未确认时发送运动目标
#
# 退出：在本终端按 Ctrl+C，会停掉 ros2 launch 启动的整个进程组（双臂、MoveIt、RViz）
# 日志：/tmp/start_dual_arm_rviz.log

cd "$(dirname "$0")/.." || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash

usage() {
    cat <<'EOF'
用法: bash scripts/start_dual_arm_rviz.sh [-h|--help]

启动内容:
  ros2 launch dock_robot_bringup dock_robot_moveit.launch.py
  左右双臂硬件接口 + ros2_control + 左右臂控制器 + MoveIt + RViz

退出:
  在本终端按 Ctrl+C，会清理整个 launch 进程组。
  日志: /tmp/start_dual_arm_rviz.log
EOF
}

for a in "$@"; do
    case "$a" in
        -h|--help) usage; exit 0 ;;
        *) echo "未知参数: $a"; usage; exit 1 ;;
    esac
done

# 依赖包检查
for pkg in dock_robot_bringup dock_robot_moveit_config dock_robot_hardware; do
    if ! ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
        echo "[start_dual_arm_rviz] 找不到 ROS 包 $pkg，请先编译并 source install/setup.bash。"
        exit 1
    fi
done

# 防止重复启动 / CAN 被占用
if pgrep -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch dock_robot_bringup dock_robot_moveit.launch.py' >/dev/null 2>&1; then
    echo "[start_dual_arm_rviz] 双臂 + RViz 已经在运行，不重复启动。"
    exit 0
fi
if pgrep -x ros2_control_node >/dev/null 2>&1; then
    echo "[start_dual_arm_rviz] 已有 ros2_control_node 在运行，请先按 Ctrl+C 停掉原程序，再启动双臂。"
    exit 1
fi
if pgrep -x can_probe >/dev/null 2>&1; then
    echo "[start_dual_arm_rviz] can_probe 正在占用 USBCAN，请先停掉它再启动双臂。"
    exit 1
fi

# 没有桌面环境时，尝试用 Jetson 的 :0 显示（RViz 由 launch 自动启动）
if [ -z "$DISPLAY" ] && [ -S /tmp/.X11-unix/X0 ]; then
    export DISPLAY=:0
    export XAUTHORITY=${XAUTHORITY:-/run/user/1000/gdm/Xauthority}
fi
if [ -z "$DISPLAY" ]; then
    echo "[start_dual_arm_rviz] 没有检测到 DISPLAY，RViz 无法打开。"
    echo "                     请在工控机桌面终端运行，或设置 DISPLAY / XAUTHORITY 后重试。"
    exit 1
fi

LOG=/tmp/start_dual_arm_rviz.log
LAUNCH_PID=""

cleanup() {
    trap - EXIT INT TERM HUP
    echo
    echo "[start_dual_arm_rviz] 正在停止双臂、MoveIt 和 RViz..."
    if [ -n "$LAUNCH_PID" ]; then
        # 先给本进程组里的 RViz 发 SIGTERM，尽量避免 Ogre 收到 SIGINT 时段错误
        RVIZ_PIDS=$(pgrep -g "$LAUNCH_PID" -x rviz2 2>/dev/null)
        if [ -n "$RVIZ_PIDS" ]; then
            kill -TERM $RVIZ_PIDS 2>/dev/null
        fi
        # ros2 launch 及其子进程在同一个独立进程组（setsid），先整组 SIGINT
        kill -INT -- "-$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null
        for i in $(seq 1 10); do
            kill -0 "$LAUNCH_PID" 2>/dev/null || break
            sleep 0.3
        done
        if kill -0 "$LAUNCH_PID" 2>/dev/null; then
            kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || kill -TERM "$LAUNCH_PID" 2>/dev/null
            sleep 1
        fi
        if kill -0 "$LAUNCH_PID" 2>/dev/null; then
            kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || kill -KILL "$LAUNCH_PID" 2>/dev/null
        fi
    fi
    echo "[start_dual_arm_rviz] 已停止"
}
trap cleanup EXIT INT TERM HUP

echo "[start_dual_arm_rviz] 启动双臂 + MoveIt + RViz ..."
echo "[start_dual_arm_rviz] 日志：$LOG"
setsid ros2 launch dock_robot_bringup dock_robot_moveit.launch.py > "$LOG" 2>&1 &
LAUNCH_PID=$!

# 等硬件接口初始化（最多约 30 秒）
INIT_OK=0
INIT_FAIL=0
for i in $(seq 1 60); do
    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo "[start_dual_arm_rviz] launch 已退出，启动失败，日志末尾："
        tail -25 "$LOG"
        exit 1
    fi
    if grep -q '全部电机初始位置读取成功' "$LOG"; then
        INIT_OK=1
        break
    fi
    if grep -qE '有 [0-9]+ 个电机初始位置读取失败' "$LOG"; then
        INIT_FAIL=1
        break
    fi
    sleep 0.5
done

if [ "$INIT_OK" = "1" ]; then
    echo "[start_dual_arm_rviz] 双臂硬件已就绪：左右臂 10 个关节的初始位置已读取。"
elif [ "$INIT_FAIL" = "1" ]; then
    echo "[start_dual_arm_rviz] 警告：有电机初始位置读取失败，机械臂可能不会正常动。"
    echo "                     请检查电机电源、CAN 接线/通道，日志：$LOG"
else
    echo "[start_dual_arm_rviz] 尚未看到硬件初始化结果，启动可能还在进行，请查看日志：$LOG"
fi

echo "[start_dual_arm_rviz] MoveIt 和 RViz 由 launch 自动启动；如果几秒后屏幕上没有 RViz，请看日志。"
echo "[start_dual_arm_rviz] 运行中：按 Ctrl+C 结束双臂、MoveIt 和 RViz。"
echo "------------------------------------------------------------"

wait "$LAUNCH_PID"
