#!/bin/bash
# Orbbec Gemini 335L(G) 相机 + 深度伪彩色 + web_video_server 网页预览一键启动
#
# 用法：
#   bash scripts/start_orbbec_web.sh              # 前台启动，Ctrl+C 同时停止相机/深度/网页
#   bash scripts/start_orbbec_web.sh --daemon     # 后台启动后返回，服务保持运行
#   bash scripts/start_orbbec_web.sh --stop       # 停止相机、深度伪彩色和网页服务
#   bash scripts/start_orbbec_web.sh --status     # 查看运行状态
#   bash scripts/start_orbbec_web.sh --with-point-cloud  # 网页预览同时发布点云（默认关闭）
#   bash scripts/start_orbbec_web.sh --color-width 640 --color-height 480 --color-fps 30
#
# 网页（默认端口 8080）：
#   http://<工控机IP>:8080/stream_viewer?topic=/camera/color/image_raw&type=ros_compressed
#   http://<工控机IP>:8080/stream_viewer?topic=/camera/depth/colorized&type=mjpeg&width=640&height=360&quality=60
#   http://<工控机IP>:8080/
#
# 说明：
#   - 相机节点由 orbbec_camera 的 gemini_330_series.launch.py 启动（335L / 335Lg 都使用它）
#   - 原始深度是 16UC1，web_video_server 的 JPEG/MJPEG 不能直接转换；
#     depth_colorizer.py 将它转成 bgr8 伪彩色发布到 /camera/depth/colorized，供网页显示
#   - 原始深度 /camera/depth/image_raw、点云 /camera/depth/points 保持不变
#   - 彩色网页用 type=ros_compressed 直接转发相机自带 JPEG，避免网页服务二次编码
#   - 网页预览默认关闭点云（当前没有订阅者），--with-point-cloud 可开启
#   - 深度伪彩色默认限制为 10fps，以降低 CPU 占用和链路延迟
#   - 默认彩色 640x480@30（当前 WiFi 实测约 1.6MB/s，720p@30 压缩流约 2.8MB/s 会排队卡顿）
#     网络更好时可加 --color-width 1280 --color-height 720 --color-fps 10 恢复高分辨率
#   - 日志：/tmp/orbbec_camera.log、/tmp/depth_colorizer.log、/tmp/web_video_server.log

cd "$(dirname "$0")/.." || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null

CAM_LAUNCH_PATTERN='^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch orbbec_camera gemini_330_series.launch.py( |$)'
WEB_RUN_PATTERN='^/usr/bin/python3 /opt/ros/humble/bin/ros2 run web_video_server web_video_server( |$)'
CAM_NODE_PATTERN='^/opt/ros/humble/lib/rclcpp_components/component_container( |$).*__ns:=/camera'
WEB_NODE_PATTERN='^/opt/ros/humble/lib/web_video_server/web_video_server( |$)'
DEPTH_PATTERN='^[^ ]*python3 .*/scripts/depth_colorizer\.py( |$)'

PORT=8080
CAM_LOG=/tmp/orbbec_camera.log
WEB_LOG=/tmp/web_video_server.log
DEPTH_LOG=/tmp/depth_colorizer.log
CAM_PIDFILE=/tmp/orbbec_camera.pid
WEB_PIDFILE=/tmp/web_video_server.pid
DEPTH_PIDFILE=/tmp/depth_colorizer.pid
DEPTH_COLORIZER="$PWD/scripts/depth_colorizer.py"
DEPTH_TOPIC=/camera/depth/colorized
DEPTH_MAX_FPS=10.0
COLOR_TYPE_QUERY='&type=ros_compressed'
DEPTH_TYPE_QUERY='&type=mjpeg&width=640&height=360&quality=60'
COLOR_WIDTH=640
COLOR_HEIGHT=480
COLOR_FPS=30
CAM_PID=""
WEB_PID=""
DEPTH_PID=""
DAEMON=0
WITH_POINT_CLOUD=0

usage() {
    cat <<'EOF'
用法: bash scripts/start_orbbec_web.sh [选项]

选项:
  (无)         前台启动相机 + 深度伪彩色 + 网页服务，Ctrl+C 同时停止全部
  --daemon     后台启动并返回，服务继续运行；用 --stop 停止
  --with-point-cloud  同时发布点云 /camera/depth/points（默认关闭，降低负载）
  --color-width N     彩色流宽度（默认 640，低延迟；720p 需要更高带宽）
  --color-height N    彩色流高度（默认 480）
  --color-fps N       彩色流帧率（默认 30）
  --stop       停止相机、深度伪彩色和网页服务
  --status     查看相机/深度伪彩色/网页服务/8080 端口的运行状态
  -h, --help   显示本帮助

网页（默认端口 8080，替换 <IP> 为工控机 IP）:
  http://<IP>:8080/stream_viewer?topic=/camera/color/image_raw&type=ros_compressed
  http://<IP>:8080/stream_viewer?topic=/camera/depth/colorized&type=mjpeg&width=640&height=360&quality=60
  http://<IP>:8080/

说明:
  - 相机：Orbbec Gemini 335L/335Lg，使用 orbbec_camera 的 gemini_330_series.launch.py
  - 彩色：/camera/color/image_raw（网页直接转发相机自带压缩流，避免二次编码）
  - 深度原始图：/camera/depth/image_raw（16UC1，单位 1mm）
  - 深度网页伪彩色：/camera/depth/colorized（depth_colorizer.py 发布，默认 10fps）
  - 点云：/camera/depth/points（默认关闭，加 --with-point-cloud 开启）
  - 当前 WiFi 实测吞吐约 1.6MB/s；彩色默认用低延迟 640x480@30，需要 1280x720 时用
    --color-width 1280 --color-height 720 --color-fps 10（或改用有线/更好的 WiFi）
  - 日志：/tmp/orbbec_camera.log、/tmp/depth_colorizer.log、/tmp/web_video_server.log
EOF
}

# 给匹配到的进程发送信号：如果该进程是独立进程组组长（setsid 启动），整组发送，
# 否则只发给该进程，避免误伤当前终端所在的进程组。
signal_matching() {
    local sig="$1"
    local pattern="$2"
    local pids pid pgid
    pids=$(pgrep -f "$pattern" 2>/dev/null || true)
    [ -z "$pids" ] && return 0
    for pid in $pids; do
        pgid=$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ')
        if [ -n "$pgid" ] && [ "$pgid" = "$pid" ]; then
            kill -"$sig" -- "-$pgid" 2>/dev/null || true
        else
            kill -"$sig" "$pid" 2>/dev/null || true
        fi
    done
}

# 等待匹配进程全部退出；$2 为最多等待次数（每次 0.5 秒）
wait_matching_gone() {
    local pattern="$1"
    local tries="$2"
    local i
    for i in $(seq 1 "$tries"); do
        pgrep -f "$pattern" >/dev/null 2>&1 || return 0
        sleep 0.5
    done
    return 1
}

stop_camera() {
    local pids
    pids=$(pgrep -f "$CAM_LAUNCH_PATTERN" 2>/dev/null || true)
    if [ -z "$pids" ]; then
        pids=$(pgrep -f "$CAM_NODE_PATTERN" 2>/dev/null || true)
    fi
    if [ -n "$pids" ]; then
        signal_matching INT "$CAM_LAUNCH_PATTERN"
        signal_matching INT "$CAM_NODE_PATTERN"
        wait_matching_gone "$CAM_LAUNCH_PATTERN" 4 || true
        wait_matching_gone "$CAM_NODE_PATTERN" 2 || true
        if pgrep -f "$CAM_LAUNCH_PATTERN" >/dev/null 2>&1 || pgrep -f "$CAM_NODE_PATTERN" >/dev/null 2>&1; then
            signal_matching TERM "$CAM_LAUNCH_PATTERN"
            signal_matching TERM "$CAM_NODE_PATTERN"
            sleep 1
        fi
        if pgrep -f "$CAM_LAUNCH_PATTERN" >/dev/null 2>&1 || pgrep -f "$CAM_NODE_PATTERN" >/dev/null 2>&1; then
            signal_matching KILL "$CAM_LAUNCH_PATTERN"
            signal_matching KILL "$CAM_NODE_PATTERN"
        fi
        echo "[start_orbbec_web] 相机服务已停止"
    else
        echo "[start_orbbec_web] 相机服务未运行"
    fi
    rm -f "$CAM_PIDFILE"
}

stop_web() {
    local pids
    pids=$(pgrep -f "$WEB_RUN_PATTERN" 2>/dev/null || true)
    if [ -z "$pids" ]; then
        pids=$(pgrep -f "$WEB_NODE_PATTERN" 2>/dev/null || true)
    fi
    if [ -n "$pids" ]; then
        signal_matching INT "$WEB_RUN_PATTERN"
        signal_matching INT "$WEB_NODE_PATTERN"
        wait_matching_gone "$WEB_RUN_PATTERN" 4 || true
        wait_matching_gone "$WEB_NODE_PATTERN" 2 || true
        if pgrep -f "$WEB_RUN_PATTERN" >/dev/null 2>&1 || pgrep -f "$WEB_NODE_PATTERN" >/dev/null 2>&1; then
            signal_matching TERM "$WEB_RUN_PATTERN"
            signal_matching TERM "$WEB_NODE_PATTERN"
            sleep 1
        fi
        if pgrep -f "$WEB_RUN_PATTERN" >/dev/null 2>&1 || pgrep -f "$WEB_NODE_PATTERN" >/dev/null 2>&1; then
            signal_matching KILL "$WEB_RUN_PATTERN"
            signal_matching KILL "$WEB_NODE_PATTERN"
        fi
        echo "[start_orbbec_web] 网页服务已停止"
    else
        echo "[start_orbbec_web] 网页服务未运行"
    fi
    rm -f "$WEB_PIDFILE"
}

stop_depth_colorizer() {
    local pids
    pids=$(pgrep -f "$DEPTH_PATTERN" 2>/dev/null || true)
    if [ -n "$pids" ]; then
        signal_matching INT "$DEPTH_PATTERN"
        wait_matching_gone "$DEPTH_PATTERN" 3 || true
        if pgrep -f "$DEPTH_PATTERN" >/dev/null 2>&1; then
            signal_matching TERM "$DEPTH_PATTERN"
            sleep 1
        fi
        if pgrep -f "$DEPTH_PATTERN" >/dev/null 2>&1; then
            signal_matching KILL "$DEPTH_PATTERN"
        fi
        echo "[start_orbbec_web] 深度伪彩色节点已停止"
    else
        echo "[start_orbbec_web] 深度伪彩色节点未运行"
    fi
    rm -f "$DEPTH_PIDFILE"
}

show_urls() {
    local ips ip
    ips=$(hostname -I 2>/dev/null | tr ' ' '\n' | grep -E '^[0-9]+(\.[0-9]+){3}$' | grep -v '^127\.' | sort -u)
    if [ -z "$ips" ]; then
        ips="<工控机IP>"
    fi
    for ip in $ips; do
        echo "[start_orbbec_web] 彩色网页： http://$ip:$PORT/stream_viewer?topic=/camera/color/image_raw$COLOR_TYPE_QUERY"
        echo "[start_orbbec_web] 深度网页： http://$ip:$PORT/stream_viewer?topic=$DEPTH_TOPIC$DEPTH_TYPE_QUERY"
        echo "[start_orbbec_web] 话题首页： http://$ip:$PORT/"
    done
    echo "[start_orbbec_web] 日志： $CAM_LOG , $DEPTH_LOG , $WEB_LOG"
}

show_status() {
    local pids
    pids=$(pgrep -f "$CAM_LAUNCH_PATTERN" 2>/dev/null || true)
    if [ -n "$pids" ]; then
        echo "[start_orbbec_web] 相机服务运行中，PID： $(echo $pids | tr '\n' ' ')"
    else
        echo "[start_orbbec_web] 相机服务未运行"
    fi
    pids=$(pgrep -f "$WEB_RUN_PATTERN" 2>/dev/null || true)
    if [ -n "$pids" ]; then
        echo "[start_orbbec_web] 网页服务运行中，PID： $(echo $pids | tr '\n' ' ')"
    else
        echo "[start_orbbec_web] 网页服务未运行"
    fi
    pids=$(pgrep -f "$DEPTH_PATTERN" 2>/dev/null || true)
    if [ -n "$pids" ]; then
        echo "[start_orbbec_web] 深度伪彩色节点运行中，PID： $(echo $pids | tr '\n' ' ')"
    else
        echo "[start_orbbec_web] 深度伪彩色节点未运行"
    fi
    if ss -ltn 2>/dev/null | grep -qE ":$PORT[[:space:]]"; then
        echo "[start_orbbec_web] 端口 $PORT 正在监听"
    else
        echo "[start_orbbec_web] 端口 $PORT 未监听"
    fi
    if pgrep -f "$CAM_LAUNCH_PATTERN" >/dev/null 2>&1 && pgrep -f "$WEB_RUN_PATTERN" >/dev/null 2>&1 && pgrep -f "$DEPTH_PATTERN" >/dev/null 2>&1; then
        show_urls
    fi
}

cleanup() {
    trap - EXIT INT TERM HUP
    echo
    echo "[start_orbbec_web] 正在停止相机、深度伪彩色和网页服务..."
    stop_web
    stop_depth_colorizer
    stop_camera
    echo "[start_orbbec_web] 已停止"
}

# ---- 参数 ----
while [ "$#" -gt 0 ]; do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --stop) stop_web; stop_depth_colorizer; stop_camera; exit 0 ;;
        --status) show_status; exit 0 ;;
        --daemon) DAEMON=1 ;;
        --with-point-cloud) WITH_POINT_CLOUD=1 ;;
        --color-width)
            [ "$#" -ge 2 ] || { echo "缺少 --color-width 的参数"; exit 1; }
            COLOR_WIDTH="$2"; shift ;;
        --color-height)
            [ "$#" -ge 2 ] || { echo "缺少 --color-height 的参数"; exit 1; }
            COLOR_HEIGHT="$2"; shift ;;
        --color-fps)
            [ "$#" -ge 2 ] || { echo "缺少 --color-fps 的参数"; exit 1; }
            COLOR_FPS="$2"; shift ;;
        *) echo "未知参数: $1"; usage; exit 1 ;;
    esac
    shift
done

for value in "$COLOR_WIDTH" "$COLOR_HEIGHT" "$COLOR_FPS"; do
    if ! echo "$value" | grep -qE '^[0-9]+$' || [ "$value" -le 0 ]; then
        echo "[start_orbbec_web] 彩色分辨率/帧率必须是正整数，当前：width=$COLOR_WIDTH height=$COLOR_HEIGHT fps=$COLOR_FPS"
        exit 1
    fi
done

# ---- 启动前检查 ----
if ! command -v ros2 >/dev/null 2>&1; then
    echo "[start_orbbec_web] 找不到 ros2，请先 source /opt/ros/humble/setup.bash"
    exit 1
fi
for pkg in orbbec_camera web_video_server; do
    if ! ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
        echo "[start_orbbec_web] 找不到 ROS 2 包 $pkg"
        echo "                     请安装：sudo apt install ros-humble-orbbec-camera ros-humble-web-video-server"
        exit 1
    fi
done
if [ ! -f "$DEPTH_COLORIZER" ]; then
    echo "[start_orbbec_web] 找不到深度伪彩色节点：$DEPTH_COLORIZER"
    exit 1
fi
if ! python3 -c 'import cv2, numpy, cv_bridge' >/dev/null 2>&1; then
    echo "[start_orbbec_web] Python 缺少 cv2 / numpy / cv_bridge，无法启动深度伪彩色节点。"
    exit 1
fi

# 已有服务时：三个都在则直接显示地址；只起了一部分则要求先 stop
CAM_ALIVE=$(pgrep -f "$CAM_LAUNCH_PATTERN" 2>/dev/null || true)
WEB_ALIVE=$(pgrep -f "$WEB_RUN_PATTERN" 2>/dev/null || true)
DC_ALIVE=$(pgrep -f "$DEPTH_PATTERN" 2>/dev/null || true)
if [ -n "$CAM_ALIVE" ] && [ -n "$WEB_ALIVE" ] && [ -n "$DC_ALIVE" ]; then
    echo "[start_orbbec_web] 相机、深度伪彩色和网页服务已经在运行，不重复启动。"
    show_status
    exit 0
fi
if [ -n "$CAM_ALIVE" ] || [ -n "$WEB_ALIVE" ] || [ -n "$DC_ALIVE" ]; then
    echo "[start_orbbec_web] 检测到只运行了部分服务（相机/深度/网页），请先执行："
    echo "                     bash scripts/start_orbbec_web.sh --stop"
    exit 1
fi

if ! lsusb 2>/dev/null | grep -qi '2bc5'; then
    echo "[start_orbbec_web] 未检测到 Orbbec USB 相机（USB ID 2bc5）。"
    echo "                     请确认相机已插到 USB 3.0 口并已上电。"
    exit 1
fi
if ss -ltn 2>/dev/null | grep -qE ":$PORT[[:space:]]"; then
    echo "[start_orbbec_web] 端口 $PORT 已被占用，请先停掉占用它的程序。"
    exit 1
fi

trap cleanup EXIT INT TERM HUP

# ---- 启动相机 ----
if [ "$WITH_POINT_CLOUD" = "1" ]; then
    POINT_CLOUD_ARG='enable_point_cloud:=true'
    echo "[start_orbbec_web] 启动 Orbbec Gemini 335L/335Lg 相机（${COLOR_WIDTH}x${COLOR_HEIGHT}@${COLOR_FPS}，开启点云）..."
else
    POINT_CLOUD_ARG='enable_point_cloud:=false'
    echo "[start_orbbec_web] 启动 Orbbec Gemini 335L/335Lg 相机（${COLOR_WIDTH}x${COLOR_HEIGHT}@${COLOR_FPS}，关闭点云）..."
fi
rm -f "$CAM_LOG"
setsid ros2 launch orbbec_camera gemini_330_series.launch.py \
    "$POINT_CLOUD_ARG" \
    color_width:="$COLOR_WIDTH" color_height:="$COLOR_HEIGHT" color_fps:="$COLOR_FPS" \
    > "$CAM_LOG" 2>&1 < /dev/null &
CAM_PID=$!
echo "$CAM_PID" > "$CAM_PIDFILE"

CAM_READY=0
for i in $(seq 1 40); do
    if ! kill -0 "$CAM_PID" 2>/dev/null; then
        echo "[start_orbbec_web] 相机节点已退出，日志末尾："
        tail -20 "$CAM_LOG"
        exit 1
    fi
    TOPICS=$(timeout 3 ros2 topic list 2>/dev/null || true)
    if echo "$TOPICS" | grep -qx '/camera/color/image_raw' && \
       echo "$TOPICS" | grep -qx '/camera/depth/image_raw'; then
        CAM_READY=1
        break
    fi
    sleep 0.5
done
if [ "$CAM_READY" != "1" ]; then
    echo "[start_orbbec_web] 等待相机话题超时，日志末尾："
    tail -25 "$CAM_LOG"
    exit 1
fi
echo "[start_orbbec_web] 相机就绪：/camera/color/image_raw、/camera/depth/image_raw"
if ! echo "$TOPICS" | grep -qx '/camera/color/image_raw/compressed'; then
    COLOR_TYPE_QUERY=''
    echo "[start_orbbec_web] 警告：未发现 /camera/color/image_raw/compressed，彩色网页将回退为 MJPEG 重编码。"
fi

# ---- 启动深度伪彩色节点（16UC1 -> bgr8） ----
echo "[start_orbbec_web] 启动深度伪彩色节点（$DEPTH_TOPIC）..."
rm -f "$DEPTH_LOG"
setsid python3 "$DEPTH_COLORIZER" --ros-args -p max_fps:="$DEPTH_MAX_FPS" > "$DEPTH_LOG" 2>&1 < /dev/null &
DEPTH_PID=$!
echo "$DEPTH_PID" > "$DEPTH_PIDFILE"

DEPTH_READY=0
for i in $(seq 1 20); do
    if ! kill -0 "$DEPTH_PID" 2>/dev/null; then
        echo "[start_orbbec_web] 深度伪彩色节点已退出，日志末尾："
        tail -20 "$DEPTH_LOG"
        exit 1
    fi
    TOPICS=$(timeout 3 ros2 topic list 2>/dev/null || true)
    if echo "$TOPICS" | grep -qx "$DEPTH_TOPIC"; then
        DEPTH_READY=1
        break
    fi
    sleep 0.5
done
if [ "$DEPTH_READY" != "1" ]; then
    echo "[start_orbbec_web] 等待深度伪彩色话题 $DEPTH_TOPIC 超时，日志末尾："
    tail -20 "$DEPTH_LOG"
    exit 1
fi
echo "[start_orbbec_web] 深度伪彩色就绪：$DEPTH_TOPIC"

# ---- 启动网页视频服务 ----
echo "[start_orbbec_web] 启动 web_video_server（0.0.0.0:$PORT）..."
rm -f "$WEB_LOG"
setsid ros2 run web_video_server web_video_server --ros-args \
    -p port:="$PORT" -p address:=0.0.0.0 \
    -p default_stream_type:=ros_compressed -p server_threads:=4 \
    > "$WEB_LOG" 2>&1 < /dev/null &
WEB_PID=$!
echo "$WEB_PID" > "$WEB_PIDFILE"

WEB_READY=0
for i in $(seq 1 30); do
    if ! kill -0 "$WEB_PID" 2>/dev/null; then
        echo "[start_orbbec_web] 网页服务已退出，日志末尾："
        tail -20 "$WEB_LOG"
        exit 1
    fi
    INDEX_HTML=$(curl -sS --max-time 2 "http://127.0.0.1:$PORT/" 2>/dev/null || true)
    if echo "$INDEX_HTML" | grep -q '/camera/color/image_raw' && \
       echo "$INDEX_HTML" | grep -q "$DEPTH_TOPIC"; then
        WEB_READY=1
        break
    fi
    sleep 0.5
done
if [ "$WEB_READY" != "1" ]; then
    echo "[start_orbbec_web] 等待网页服务发现相机话题超时，日志末尾："
    tail -20 "$WEB_LOG"
    exit 1
fi

# 用真实快照验证彩色和深度伪彩色两路都能出图
verify_snapshot() {
    local topic="$1"
    local outfile="$2"
    local extra_query="${3:-}"
    local code i
    for i in $(seq 1 12); do
        code=$(curl -sS --max-time 3 -o "$outfile" -w '%{http_code}' \
            "http://127.0.0.1:$PORT/snapshot?topic=$topic$extra_query" 2>/dev/null || true)
        if [ "$code" = "200" ] && [ -s "$outfile" ]; then
            return 0
        fi
        sleep 0.5
    done
    return 1
}

if ! verify_snapshot /camera/color/image_raw /tmp/orbbec_web_check_color.jpg "$COLOR_TYPE_QUERY"; then
    echo "[start_orbbec_web] 网页服务未返回彩色快照，启动失败。日志末尾："
    tail -20 "$WEB_LOG"
    exit 1
fi
if ! verify_snapshot "$DEPTH_TOPIC" /tmp/orbbec_web_check_depth.jpg; then
    echo "[start_orbbec_web] 网页服务未返回深度伪彩色快照，启动失败。日志末尾："
    tail -20 "$DEPTH_LOG"
    tail -20 "$WEB_LOG"
    exit 1
fi
echo "[start_orbbec_web] 网页预览就绪（彩色和深度伪彩色快照测试均通过）。"
show_urls

if [ "$DAEMON" = "1" ]; then
    trap - EXIT INT TERM HUP
    echo "[start_orbbec_web] 已后台启动，服务保持运行；停止请执行：bash scripts/start_orbbec_web.sh --stop"
    exit 0
fi

echo "[start_orbbec_web] 前台运行中，按 Ctrl+C 同时停止相机、深度伪彩色和网页服务。"
wait "$CAM_PID"
