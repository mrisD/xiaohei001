#!/bin/bash
# 真机 3D 建图一键脚本（Mid-360L + FAST-LIO2，只建图不导航）
#
# 用法：
#   bash scripts/mapping_3d.sh             # 启动 3D 建图 + RViz
#   bash scripts/mapping_3d.sh --no-rviz   # 只启动建图，不启动 RViz
#
# 启动内容：
#   Livox ROS Driver 2（CustomMsg 模式，发布 /livox/lidar、/livox/imu）
#   FAST-LIO2（fast_lio/fastlio_mapping -> /Odometry、/cloud_registered、/Laser_map、/map_save）
#
# 不启动导航，也不启动 2D 雷达。建图时另开终端键盘遥控：
#   bash scripts/keyboard_teleop.sh
# 保存 3D 点云地图（PCD）：
#   bash scripts/save_3d_map.sh my_map
# 结束建图：在本终端按 Ctrl+C（会停掉本脚本启动的 FAST-LIO、Livox 驱动和 RViz）
#
# 说明：FAST-LIO 只支持 Livox CustomMsg 模式；如果已有 Livox 驱动在跑，
#       脚本会检查 /livox/lidar 类型，PointCloud2 模式需要先手动停掉。
#
# 注意：3D 建图只输出点云地图和 FAST-LIO 自己的轨迹（camera_init->body），
#       不生成导航用的 2D 栅格地图，也不发布 Nav2 所需的速度控制。

cd "$(dirname "$0")/.." || exit 1
# 先 source Livox 工作空间（fast_lio、livox_ros_driver2 在 ~/livox_ws），再 source 本仓库
source /opt/ros/humble/setup.bash
source "$HOME/livox_ws/install/setup.bash" 2>/dev/null
source install/setup.bash

LIVOX_LAUNCH="$HOME/livox_ws/install/livox_ros_driver2/share/livox_ros_driver2/launch_ROS2/msg_MID360l_launch.py"
FASTLIO_CFG="$PWD/scripts/fastlio_mid360.yaml"
RVIZ_CFG="$HOME/livox_ws/install/fast_lio/share/fast_lio/rviz/fastlio.rviz"
MAPS_DIR="$PWD/maps_3d"
MAP_PCD="$MAPS_DIR/fastlio_latest.pcd"
LOG=/tmp/mapping_3d_fastlio.log
LIVOX_LOG=/tmp/mapping_3d_livox.log
RVIZ_LOG=/tmp/mapping_3d_rviz.log

NO_RVIZ=0
for a in "$@"; do
    case "$a" in
        --no-rviz) NO_RVIZ=1 ;;
        -h|--help)
            sed -n '2,22p' "$0"
            exit 0
            ;;
        *)
            echo "未知参数: $a"
            exit 1
            ;;
    esac
done

# 依赖 / 文件检查
if ! ros2 pkg prefix fast_lio >/dev/null 2>&1; then
    echo "[mapping_3d] 没找到 fast_lio 包。请先在 ~/livox_ws 编译 FAST-LIO2（见 README 5.5）。"
    exit 1
fi
if [ ! -f "$FASTLIO_CFG" ]; then
    echo "[mapping_3d] 缺少配置文件：$FASTLIO_CFG"
    exit 1
fi

# 防止重复启动；2D 建图 / 导航在跑时先停掉，避免底盘和传感器互相抢
# 用 -x 精确匹配进程名，避免 pgrep -f 匹配到命令行里带关键词的测试/编辑进程
if pgrep -x fastlio_mapping >/dev/null 2>&1; then
    echo "[mapping_3d] 3D 建图已经在运行，不重复启动。"
    exit 0
fi
if pgrep -f '[w]heeltec_nav2.launch.py|[o]nline_async_launch.py|[a]sync_slam_toolbox_node|[a]mcl' >/dev/null 2>&1; then
    echo "[mapping_3d] 检测到 2D 建图或导航正在运行，请先按 Ctrl+C 停掉，再做 3D 建图。"
    exit 1
fi

LIVOX_PID=""
FASTLIO_PID=""
RVIZ_PID=""

cleanup() {
    trap - EXIT INT TERM HUP
    # 启动前就被守卫拦截（例如已有 PointCloud2 驱动）时，没有东西需要停止
    if [ -z "$RVIZ_PID" ] && [ -z "$FASTLIO_PID" ] && [ -z "$LIVOX_PID" ]; then
        return
    fi
    echo
    echo "[mapping_3d] 正在停止 3D 建图..."
    # RViz 用 SIGTERM（有 Ogre 的版本收到 SIGINT 偶发段错误）
    if [ -n "$RVIZ_PID" ]; then
        kill -TERM -- "-$RVIZ_PID" 2>/dev/null || kill -TERM "$RVIZ_PID" 2>/dev/null
    fi
    # FAST-LIO：整组 SIGINT，让它自己退出
    if [ -n "$FASTLIO_PID" ]; then
        kill -INT -- "-$FASTLIO_PID" 2>/dev/null || kill -INT "$FASTLIO_PID" 2>/dev/null
        for i in $(seq 1 10); do
            kill -0 "$FASTLIO_PID" 2>/dev/null || break
            sleep 0.3
        done
        if kill -0 "$FASTLIO_PID" 2>/dev/null; then
            kill -TERM -- "-$FASTLIO_PID" 2>/dev/null || kill -TERM "$FASTLIO_PID" 2>/dev/null
            sleep 1
        fi
        if kill -0 "$FASTLIO_PID" 2>/dev/null; then
            kill -KILL -- "-$FASTLIO_PID" 2>/dev/null || kill -KILL "$FASTLIO_PID" 2>/dev/null
        fi
    fi
    # Livox 驱动只在由本脚本启动时（LIVOX_PID 非空）停止；复用的已有驱动保持运行
    if [ -n "$LIVOX_PID" ]; then
        kill -INT -- "-$LIVOX_PID" 2>/dev/null || kill -INT "$LIVOX_PID" 2>/dev/null
        sleep 2
        if kill -0 "$LIVOX_PID" 2>/dev/null; then
            kill -TERM -- "-$LIVOX_PID" 2>/dev/null || kill -TERM "$LIVOX_PID" 2>/dev/null
            sleep 1
        fi
        if kill -0 "$LIVOX_PID" 2>/dev/null; then
            kill -KILL -- "-$LIVOX_PID" 2>/dev/null || kill -KILL "$LIVOX_PID" 2>/dev/null
        fi
    fi
    echo "[mapping_3d] 已停止"
}
trap cleanup EXIT INT TERM HUP

topic_type() {
    timeout 3 ros2 topic type "$1" 2>/dev/null | head -n 1 | tr -d '\r'
}

# 1) Mid-360L 驱动：复用已运行的 CustomMsg 驱动，否则启动 msg_MID360l_launch.py
if pgrep -f '/livox_ros_driver2/livox_ros_driver2_node( |$)' >/dev/null 2>&1; then
    echo "[mapping_3d] 检测到已有 Livox 驱动在运行，检查 /livox/lidar 类型..."
    LIDAR_TYPE=""
    for i in $(seq 1 10); do
        LIDAR_TYPE=$(topic_type /livox/lidar)
        [ -n "$LIDAR_TYPE" ] && break
        sleep 0.5
    done
    if [ "$LIDAR_TYPE" != "livox_ros_driver2/msg/CustomMsg" ]; then
        echo "[mapping_3d] 现有 Livox 驱动的 /livox/lidar 类型是 '${LIDAR_TYPE:-未知}'，"
        echo "             FAST-LIO 需要 livox_ros_driver2/msg/CustomMsg。"
        echo "             现有驱动可能是 PointCloud2 模式（pc2/rviz launch）。请先停掉它，"
        echo "             再重新运行本脚本（会自动用 msg_MID360l_launch.py 启动 CustomMsg 模式）。"
        exit 1
    fi
    echo "[mapping_3d] 复用已运行的 Livox 驱动（CustomMsg 模式）"
else
    if [ ! -f "$LIVOX_LAUNCH" ]; then
        echo "[mapping_3d] 找不到 Livox 启动文件：$LIVOX_LAUNCH"
        exit 1
    fi
    echo "[mapping_3d] 启动 Mid-360L 驱动（CustomMsg 模式）..."
    setsid ros2 launch "$LIVOX_LAUNCH" > "$LIVOX_LOG" 2>&1 &
    LIVOX_PID=$!

    LIVOX_OK=0
    for i in $(seq 1 30); do
        if ! kill -0 "$LIVOX_PID" 2>/dev/null; then
            echo "[mapping_3d] Livox 驱动异常退出，日志：$LIVOX_LOG"
            tail -15 "$LIVOX_LOG"
            exit 1
        fi
        if [ "$(topic_type /livox/lidar)" = "livox_ros_driver2/msg/CustomMsg" ] && \
           [ "$(topic_type /livox/imu)" = "sensor_msgs/msg/Imu" ]; then
            LIVOX_OK=1
            break
        fi
        sleep 0.5
    done
    if [ "$LIVOX_OK" != "1" ]; then
        echo "[mapping_3d] 等 Livox 话题 /livox/lidar (CustomMsg)、/livox/imu 超时，日志：$LIVOX_LOG"
        tail -15 "$LIVOX_LOG"
        exit 1
    fi
    echo "[mapping_3d] Livox 驱动已就绪：/livox/lidar (CustomMsg)、/livox/imu"
fi

# 2) FAST-LIO2：只启动建图节点，不启动任何导航节点
mkdir -p "$MAPS_DIR"
echo "[mapping_3d] 启动 FAST-LIO2（只建图，不导航）..."
setsid ros2 run fast_lio fastlio_mapping --ros-args \
    --params-file "$FASTLIO_CFG" \
    -p map_file_path:="$MAP_PCD" \
    > "$LOG" 2>&1 &
FASTLIO_PID=$!

# 等 FAST-LIO 真正处理出第一帧里程计（/Odometry 收到消息）
FASTLIO_OK=0
for i in $(seq 1 20); do
    if ! kill -0 "$FASTLIO_PID" 2>/dev/null; then
        echo "[mapping_3d] FAST-LIO 异常退出，日志：$LOG"
        tail -20 "$LOG"
        exit 1
    fi
    if timeout 4 ros2 topic echo /Odometry --once >/dev/null 2>&1; then
        FASTLIO_OK=1
        break
    fi
done
if [ "$FASTLIO_OK" != "1" ]; then
    echo "[mapping_3d] 等 FAST-LIO 输出 /Odometry 超时（雷达没有数据或 FAST-LIO 未收敛）。"
    echo "             检查 Mid-360L 网线/供电：本机网口 enP8p1s0 应为 192.168.1.50/24，雷达 192.168.1.138。"
    echo "             Livox 驱动日志 $LIVOX_LOG："
    tail -8 "$LIVOX_LOG" 2>/dev/null
    echo "             FAST-LIO 日志 $LOG："
    tail -15 "$LOG"
    exit 1
fi

if ! timeout 5 ros2 service list 2>/dev/null | grep -qx '/map_save'; then
    echo "[mapping_3d] FAST-LIO 已输出里程计，但 /map_save 服务不可用，无法保存点云地图。日志：$LOG"
    tail -15 "$LOG"
    exit 1
fi
echo "[mapping_3d] FAST-LIO 已就绪：/Odometry、/cloud_registered、/Laser_map、/map_save"
echo "[mapping_3d] 点云地图输出路径：$MAP_PCD"

# 3) RViz（可选）
# 不在桌面终端里时，尝试用 Jetson 的 :0 显示
if [ -z "$DISPLAY" ] && [ -S /tmp/.X11-unix/X0 ]; then
    export DISPLAY=:0
    export XAUTHORITY=${XAUTHORITY:-/run/user/1000/gdm/Xauthority}
fi

if [ "$NO_RVIZ" = "0" ]; then
    if [ -n "$DISPLAY" ] && [ -f "$RVIZ_CFG" ]; then
        setsid env LC_NUMERIC=C QT_QPA_PLATFORM=xcb RVIZ_DISABLE_LIBINPUT=1 \
            rviz2 -d "$RVIZ_CFG" > "$RVIZ_LOG" 2>&1 &
        RVIZ_PID=$!
        echo "[mapping_3d] RViz 已启动（Fast-LIO 自带配置，Fixed Frame: camera_init）"
    else
        echo "[mapping_3d] 没有可用显示器或 rviz 配置，跳过 RViz"
    fi
fi

echo "------------------------------------------------------------"
echo " 3D 建图运行中（FAST-LIO2，仅建图，不启动导航）："
echo "   - 键盘遥控（另开一个终端）: bash scripts/keyboard_teleop.sh"
echo "   - 保存点云地图:              bash scripts/save_3d_map.sh my_map"
echo "   - 结束建图:                  在本终端按 Ctrl+C"
echo "------------------------------------------------------------"

wait "$FASTLIO_PID"
