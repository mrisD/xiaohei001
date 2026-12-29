#!/bin/bash
# 保存 FAST-LIO2 当前累积的 3D 点云地图（PCD）
#
# 用法：bash scripts/save_3d_map.sh [地图名]
#   地图名省略时默认 map3d_YYYYmmdd_HHMMSS
#   保存到 dock_robot_ws/maps_3d/<地图名>.pcd
#
# 需要 mapping_3d.sh 正在运行（/map_save 服务由 fast_lio 的 laser_mapping 节点提供）。
# 原理：调用 /map_save，FAST-LIO 把已累积的点云写到节点参数 map_file_path
#       （mapping_3d.sh 设为 maps_3d/fastlio_latest.pcd），这里再复制成带名字的 PCD。

cd "$(dirname "$0")/.." || exit 1
source /opt/ros/humble/setup.bash
source install/setup.bash

NAME="${1:-map3d_$(date +%Y%m%d_%H%M%S)}"
NAME="${NAME%.pcd}"

case "$NAME" in
    ""|*/*|*..*|fastlio_latest)
        echo "[save_3d_map] 地图名不合法：'$NAME'（不能带 /、不能是 .. 或 fastlio_latest）"
        exit 1
        ;;
esac

DIR="$PWD/maps_3d"
LATEST="$DIR/fastlio_latest.pcd"
OUT="$DIR/$NAME.pcd"

if [ -e "$OUT" ]; then
    echo "[save_3d_map] 已存在 $OUT，请换一个地图名"
    exit 1
fi

if ! timeout 5 ros2 service list 2>/dev/null | grep -qx '/map_save'; then
    echo "[save_3d_map] 没有找到 /map_save 服务：3D 建图（mapping_3d.sh）是否在运行？"
    exit 1
fi

mkdir -p "$DIR"
# 先删掉上一次的 latest，避免服务失败时误把旧地图当成本次结果
rm -f "$LATEST"

echo "[save_3d_map] 调用 /map_save，保存当前累积地图..."
RESP=$(timeout 30 ros2 service call /map_save std_srvs/srv/Trigger "{}" 2>&1)
RC=$?
echo "$RESP" | tail -4

if [ "$RC" -ne 0 ] || ! echo "$RESP" | grep -q 'success=True'; then
    echo "[save_3d_map] 保存失败：/map_save 调用失败或返回 success=False"
    exit 1
fi

for i in $(seq 1 20); do
    [ -s "$LATEST" ] && break
    sleep 0.25
done
if [ ! -s "$LATEST" ]; then
    echo "[save_3d_map] 保存失败：没有生成 $LATEST"
    exit 1
fi

# 检查 PCD 头里的点云数量，避免保存一个空地图
POINTS=$(awk '/^POINTS /{print $2; exit}' "$LATEST" 2>/dev/null)
if ! [[ "$POINTS" =~ ^[0-9]+$ ]] || [ "$POINTS" -le 0 ]; then
    echo "[save_3d_map] 保存失败：点云为空（FAST-LIO 还没处理到点云？）"
    exit 1
fi

cp -f "$LATEST" "$OUT" || exit 1
if [ ! -s "$OUT" ]; then
    echo "[save_3d_map] 复制到 $OUT 失败"
    exit 1
fi

echo "[save_3d_map] 完成：$OUT（$POINTS 个点，$(du -h "$OUT" | cut -f1)）"
