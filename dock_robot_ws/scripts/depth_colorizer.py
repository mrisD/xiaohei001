#!/usr/bin/env python3
"""把 Orbbec 的 16UC1 深度图转成伪彩色 BGR 图，供 web_video_server 网页显示。

订阅：/camera/depth/image_raw（sensor_msgs/Image，16UC1，单位默认 1mm）
发布：/camera/depth/colorized（sensor_msgs/Image，bgr8）

参数（可用 --ros-args -p 名称:=值 修改）：
  input_topic   默认 /camera/depth/image_raw
  output_topic  默认 /camera/depth/colorized
  min_depth_m   默认 0.2（米）
  max_depth_m   默认 5.0（米）
  depth_scale   默认 0.001（米/计数；Orbbec 当前为 1mm/计数）
  colormap      默认 jet（OpenCV ColormapTypes 名称，jet/hsv/turbo 等）
  max_fps       默认 10（最大发布帧率；设为 0 表示不限制）
"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError


COLORMAPS = {
    'jet': cv2.COLORMAP_JET,
    'hsv': cv2.COLORMAP_HSV,
    'turbo': getattr(cv2, 'COLORMAP_TURBO', cv2.COLORMAP_JET),
    'viridis': getattr(cv2, 'COLORMAP_VIRIDIS', cv2.COLORMAP_JET),
}


class DepthColorizer(Node):
    def __init__(self):
        super().__init__('orbbec_depth_colorizer')
        self.declare_parameter('input_topic', '/camera/depth/image_raw')
        self.declare_parameter('output_topic', '/camera/depth/colorized')
        self.declare_parameter('min_depth_m', 0.2)
        self.declare_parameter('max_depth_m', 5.0)
        self.declare_parameter('depth_scale', 0.001)
        self.declare_parameter('colormap', 'jet')
        self.declare_parameter('max_fps', 10.0)

        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.min_depth_m = float(self.get_parameter('min_depth_m').value)
        self.max_depth_m = float(self.get_parameter('max_depth_m').value)
        self.depth_scale = float(self.get_parameter('depth_scale').value)
        self.colormap_name = str(self.get_parameter('colormap').value).lower()
        self.max_fps = float(self.get_parameter('max_fps').value)
        if self.colormap_name not in COLORMAPS:
            self.get_logger().warn(
                f'未知 colormap "{self.colormap_name}"，改用 jet')
            self.colormap_name = 'jet'
        self.colormap = COLORMAPS[self.colormap_name]
        if self.max_depth_m <= self.min_depth_m or self.depth_scale <= 0.0:
            self.get_logger().warn('min/max/depth_scale 参数不合法，改用默认 0.2–5.0m')
            self.min_depth_m, self.max_depth_m, self.depth_scale = 0.2, 5.0, 0.001
        if self.max_fps < 0.0:
            self.get_logger().warn('max_fps 不能为负数，设为 0（不限制）')
            self.max_fps = 0.0
        self.min_interval = (1.0 / self.max_fps) if self.max_fps > 0.0 else 0.0
        self.last_publish_time = float('-inf')

        # 预先计算裁剪边界和缩放系数；先 clip 再 convertScaleAbs，
        # 避免比最近距离还小的读数取绝对值后又变亮
        self.min_cnt = max(1, int(round(self.min_depth_m / self.depth_scale)))
        self.max_cnt = max(
            self.min_cnt + 1,
            int(round(self.max_depth_m / self.depth_scale)))
        self.depth_alpha = 255.0 / float(self.max_cnt - self.min_cnt)
        self.depth_beta = -self.min_cnt * self.depth_alpha

        self.bridge = CvBridge()
        self.frames = 0
        self.errors = 0
        self.sub = self.create_subscription(
            Image, self.input_topic, self.on_image, 5)
        self.pub = self.create_publisher(Image, self.output_topic, 5)
        self.get_logger().info(
            f'{self.input_topic} (16UC1) -> {self.output_topic} (bgr8), '
            f'range {self.min_depth_m:.2f}..{self.max_depth_m:.2f} m, '
            f'colormap={self.colormap_name}, max_fps={self.max_fps:g}')

    def on_image(self, msg):
        if self.min_interval > 0.0:
            now = time.monotonic()
            if now - self.last_publish_time < self.min_interval:
                return
            self.last_publish_time = now
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')
        except (CvBridgeError, Exception) as exc:
            self.errors += 1
            if self.errors == 1 or self.errors % 100 == 0:
                self.get_logger().warn(f'depth convert failed: {exc}')
            return

        arr = np.asarray(depth, dtype=np.uint16)
        clipped = np.clip(arr, self.min_cnt, self.max_cnt)
        normalized = cv2.convertScaleAbs(
            clipped, alpha=self.depth_alpha, beta=self.depth_beta)
        color = cv2.applyColorMap(normalized, self.colormap)
        # 0 表示无效深度，保持黑色，避免和最近距离的红色混淆
        color[arr == 0] = (0, 0, 0)
        try:
            out = self.bridge.cv2_to_imgmsg(color, encoding='bgr8')
        except (CvBridgeError, Exception) as exc:
            self.errors += 1
            if self.errors == 1 or self.errors % 100 == 0:
                self.get_logger().warn(f'depth publish convert failed: {exc}')
            return
        out.header = msg.header
        self.pub.publish(out)
        self.frames += 1
        if self.frames == 1 or self.frames % 300 == 0:
            self.get_logger().info(f'published {self.frames} colorized depth frames')


def main():
    rclpy.init()
    node = DepthColorizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            # 收到 SIGINT 时 rclpy 上下文可能已经自行关闭，无需重复 shutdown
            pass


if __name__ == '__main__':
    main()
