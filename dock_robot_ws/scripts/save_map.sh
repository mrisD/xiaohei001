#!/bin/bash
# 保存当前 /map（2D 建图结果）为 .yaml + .pgm
#
# 用法：bash scripts/save_map.sh [地图名]
#   地图名省略时默认 map_YYYYmmdd_HHMMSS
#   保存到 dock_robot_ws/src/s100_diff/wheeltec_robot_nav2/map/
#
# 需要建图（slam_toolbox）正在运行并发布 /map。

cd "$(dirname "$0")/.." || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash

NAME="${1:-map_$(date +%Y%m%d_%H%M%S)}"
DIR="$PWD/src/s100_diff/wheeltec_robot_nav2/map"
OUT="$DIR/$NAME"

if [ -e "$OUT.yaml" ] || [ -e "$OUT.pgm" ]; then
    echo "[save_map] 已存在 $OUT.yaml/.pgm，请换一个地图名"
    exit 1
fi

echo "[save_map] 保存 /map -> $OUT.yaml / $OUT.pgm"
ros2 run nav2_map_server map_saver_cli -f "$OUT" \
    --ros-args -p save_map_timeout:=20.0 -p free_thresh_default:=0.196 2>&1 | tail -8

if [ ! -s "$OUT.yaml" ] || [ ! -s "$OUT.pgm" ]; then
    echo "[save_map] 保存失败：/map 没有发布？建图是否在运行？"
    exit 1
fi

ls -l "$OUT.yaml" "$OUT.pgm"
echo "[save_map] 完成。下次导航可用："
echo "  ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py map:=$OUT.yaml"
