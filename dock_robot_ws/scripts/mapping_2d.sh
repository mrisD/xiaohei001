#!/bin/bash
# 真机 2D 建图一键脚本（wheeltec_slam_toolbox / slam_toolbox online async）
#
# 用法：
#   bash scripts/mapping_2d.sh             # 启动 2D 建图 + RViz
#   bash scripts/mapping_2d.sh --no-rviz   # 只启动建图，不启动 RViz
#
# 会启动 wheeltec_slam_toolbox/online_async_launch.py：
#   turn_on_wheeltec_robot（底盘串口 + EKF + TF）
#   wheeltec_lidar（2D 激光 -> /scan）
#   slam_toolbox（async，-> /map）
#
# 建图时在另一个终端运行：bash scripts/keyboard_teleop.sh
# 保存地图：bash scripts/save_map.sh my_map
# 结束建图：在本终端按 Ctrl+C（会停掉整个建图栈和 RViz）

cd "$(dirname "$0")/.." || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash

NO_RVIZ=0
for a in "$@"; do
    case "$a" in
        --no-rviz) NO_RVIZ=1 ;;
        -h|--help)
            sed -n '2,16p' "$0"
            exit 0
            ;;
        *)
            echo "未知参数: $a"
            exit 1
            ;;
    esac
done

if pgrep -f 'online_async_launch.py' >/dev/null 2>&1; then
    echo "[mapping_2d] 建图已经在运行，不重复启动。"
    exit 0
fi
if pgrep -f 'wheeltec_robot_node' >/dev/null 2>&1; then
    echo "[mapping_2d] 检测到已有底盘驱动在运行（键盘遥控 / 导航等），请先停掉再建图。"
    exit 1
fi

LOG=/tmp/mapping_2d.log
RVIZ_LOG=/tmp/mapping_2d_rviz.log

echo "[mapping_2d] 启动在线建图 (wheeltec_slam_toolbox/online_async_launch.py) ..."
# setsid：让 launch 和它启动的所有节点在同一个独立进程组里，退出时能整组清理
setsid ros2 launch wheeltec_slam_toolbox online_async_launch.py > "$LOG" 2>&1 &
MAP_PID=$!

# 等 /map 出现（最多约 40 秒）
MAP_OK=0
for i in $(seq 1 40); do
    if ! kill -0 "$MAP_PID" 2>/dev/null; then
        echo "[mapping_2d] 启动失败，日志：$LOG"
        tail -15 "$LOG"
        exit 1
    fi
    if timeout 2 ros2 topic list 2>/dev/null | grep -qx '/map'; then
        MAP_OK=1
        break
    fi
    sleep 1
done
if [ "$MAP_OK" != "1" ]; then
    echo "[mapping_2d] 等 /map 超时，日志：$LOG"
    tail -15 "$LOG"
    exit 1
fi
echo "[mapping_2d] 建图已就绪：/map 在线（日志 $LOG）"

RVIZ_PID=""
cleanup() {
    trap - EXIT INT TERM HUP
    echo
    echo "[mapping_2d] 正在停止建图..."
    # RViz 用 SIGTERM（有 Ogre 的版本收到 SIGINT 偶发段错误）
    if [ -n "$RVIZ_PID" ]; then
        kill -TERM -- "-$RVIZ_PID" 2>/dev/null || kill -TERM "$RVIZ_PID" 2>/dev/null
    fi
    # ros2 launch + 全部节点是一个进程组：整组 SIGINT（等价于终端 Ctrl+C）
    kill -INT -- "-$MAP_PID" 2>/dev/null || kill -INT "$MAP_PID" 2>/dev/null
    sleep 3
    # 还活着的就 SIGTERM 整组
    for p in "$RVIZ_PID" "$MAP_PID"; do
        if [ -n "$p" ] && kill -0 "$p" 2>/dev/null; then
            kill -TERM -- "-$p" 2>/dev/null || kill "$p" 2>/dev/null
        fi
    done
    sleep 2
    # 仍不退就 SIGKILL 整组
    for p in "$RVIZ_PID" "$MAP_PID"; do
        if [ -n "$p" ] && kill -0 "$p" 2>/dev/null; then
            kill -KILL -- "-$p" 2>/dev/null || kill -KILL "$p" 2>/dev/null
        fi
    done
    echo "[mapping_2d] 已停止"
}
trap cleanup EXIT INT TERM HUP

# 不在桌面终端里时，尝试用 Jetson 的 :0 显示
if [ -z "$DISPLAY" ] && [ -S /tmp/.X11-unix/X0 ]; then
    export DISPLAY=:0
    export XAUTHORITY=${XAUTHORITY:-/run/user/1000/gdm/Xauthority}
fi

if [ "$NO_RVIZ" = "0" ]; then
    RV_CFG="$PWD/install/wheeltec_nav2/share/wheeltec_nav2/rviz/wheeltec.rviz"
    if [ -n "$DISPLAY" ] && [ -f "$RV_CFG" ]; then
        setsid env LC_NUMERIC=C QT_QPA_PLATFORM=xcb RVIZ_DISABLE_LIBINPUT=1 \
            rviz2 -d "$RV_CFG" > "$RVIZ_LOG" 2>&1 &
        RVIZ_PID=$!
        echo "[mapping_2d] RViz 已启动（Fixed Frame: map，显示 /map 与 /scan）"
    else
        echo "[mapping_2d] 没有可用显示器或 rviz 配置，跳过 RViz"
    fi
fi

echo "------------------------------------------------------------"
echo " 2D 建图运行中："
echo "   - 键盘遥控（另开一个终端）: bash scripts/keyboard_teleop.sh"
echo "   - 保存地图:                  bash scripts/save_map.sh my_map"
echo "   - 结束建图:                  在本终端按 Ctrl+C"
echo "------------------------------------------------------------"

wait "$MAP_PID"
