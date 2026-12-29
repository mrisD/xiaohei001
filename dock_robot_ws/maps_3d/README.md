# 3D 点云地图（PCD）

`bash scripts/save_3d_map.sh <名字>` 会把 FAST-LIO2 当前累积的点云保存为 `<名字>.pcd`，放在本目录。

- `fastlio_latest.pcd`：最近一次 `/map_save` 写出的原始文件（每次保存都会覆盖）。
- 只有 3D 建图（`bash scripts/mapping_3d.sh`）正在运行时才能保存；退出后再保存会提示找不到 `/map_save`。
- 这里是 **3D PCD 点云**，不是 2D 建图 / Nav2 使用的 `.yaml + .pgm` 栅格地图；2D 地图由 `scripts/save_map.sh` 存到 `src/s100_diff/wheeltec_robot_nav2/map/`。

查看点云可以用 RViz（Add → PointCloud2 → 选 PCD 文件），或 `pcl_viewer <文件>.pcd`（需要安装 `pcl-tools`）。
