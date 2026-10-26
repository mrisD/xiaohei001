#!/usr/bin/env python3
"""
MoveIt Servo 低速冒烟测试（不需要 Quest 手柄）

以固定很小的速度沿某一轴持续给 Servo 发 TwistStamped，持续 duration 秒，
然后发零速度停下。用来单独验证 Servo -> 控制器 -> 电机这条链路。

用法:
  ros2 run dock_robot_quest_teleop servo_smoke_test.py --arm left --axis linear_x --speed 0.01 --duration 2.0
  ros2 run dock_robot_quest_teleop servo_smoke_test.py --arm right --axis linear_z --speed -0.01 --duration 1.0

注意:
  - 必须先把该侧 Servo 启动起来（launch 里 5 秒后会调 start_servo；
    手动起的话执行：ros2 service call /left_servo/start_servo std_srvs/srv/Trigger {}）
  - 建议先运行 move_to_servo_ready.py 到弯臂姿态，否则容易撞奇异点保护
  - 方向含义按 base_link：+X 前 / +Y 左 / +Z 上
"""

import argparse
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped

AXES = {
    'linear_x': ('linear', 'x'),
    'linear_y': ('linear', 'y'),
    'linear_z': ('linear', 'z'),
    'angular_x': ('angular', 'x'),
    'angular_y': ('angular', 'y'),
    'angular_z': ('angular', 'z'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arm', choices=['left', 'right'], required=True)
    ap.add_argument('--axis', choices=list(AXES), default='linear_x')
    ap.add_argument('--speed', type=float, default=0.01,
                    help='速度 (m/s 或 rad/s)，建议 0.005~0.02')
    ap.add_argument('--duration', type=float, default=1.0)
    ap.add_argument('--base-frame', default='base_link')
    args = ap.parse_args()

    topic = f'/{args.arm}_servo/delta_twist_cmds'

    rclpy.init()
    node = Node('servo_smoke_test')
    pub = node.create_publisher(TwistStamped, topic, 10)

    field, component = AXES[args.axis]

    def make(speed):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = args.base_frame
        setattr(getattr(msg.twist, field), component, speed)
        return msg

    print(f'发布到 {topic}')
    print(f'  {args.axis} = {args.speed:+.3f}，持续 {args.duration:.1f} s')

    # 先空转一会儿，让 publisher 与服务端建立连接
    t0 = time.time()
    while time.time() - t0 < 0.5:
        pub.publish(make(0.0))
        rclpy.spin_once(node, timeout_sec=0.01)

    # Servo 要求命令连续且有新鲜时间戳，按 100 Hz 连续发
    t0 = time.time()
    while time.time() - t0 < args.duration:
        pub.publish(make(args.speed))
        rclpy.spin_once(node, timeout_sec=0.01)

    # 明确停一次
    for _ in range(5):
        pub.publish(make(0.0))
        rclpy.spin_once(node, timeout_sec=0.01)
        time.sleep(0.01)

    print('已发零速度，结束。')
    print('如果机械臂没动，检查：')
    print('  1) ros2 service list | grep start_servo   -> 是否已 start_servo')
    print('  2) ros2 topic echo /%s_servo/status      -> 0 表示正常' % args.arm)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
