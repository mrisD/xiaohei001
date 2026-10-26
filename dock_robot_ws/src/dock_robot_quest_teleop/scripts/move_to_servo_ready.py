#!/usr/bin/env python3
"""
把双臂移动到 SRDF 里定义的 servo_ready 姿态。

MoveIt Servo 做笛卡尔遥操作时，起始姿态越接近奇异点，越容易触发
lower_singularity / hard_stop_singularity。全零姿态下手臂基本伸直，
条件数很差，所以遥操作前先摆到这个弯臂姿态。

SRDF 里对应 left_arm_servo_ready / right_arm_servo_ready，
数值要与本文件 TARGETS 保持一致。

用法:
  ros2 run dock_robot_quest_teleop move_to_servo_ready.py
  ros2 run dock_robot_quest_teleop move_to_servo_ready.py --arm left
  ros2 run dock_robot_quest_teleop move_to_servo_ready.py --duration 8.0
"""

import argparse
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

LEFT_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
RIGHT_JOINTS = ['jointr1', 'jointr2', 'jointr3', 'jointr4', 'jointr5']

# 与 my_robot.srdf 的 left_arm_servo_ready / right_arm_servo_ready 一致
LEFT_TARGET = [0.0, -0.45, -0.85, 0.45, 0.0]
RIGHT_TARGET = [0.0, -0.45, -0.85, 0.45, 0.0]

TOLERANCE = 0.08   # rad，判定到位


def to_duration(sec: float) -> Duration:
    whole = int(sec)
    return Duration(sec=whole, nanosec=int(round((sec - whole) * 1e9)))


class Mover(Node):
    def __init__(self):
        super().__init__('move_to_servo_ready')
        self.current = {}
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)

    def _on_js(self, msg):
        self.current.update(zip(msg.name, msg.position))

    def wait_for_state(self, names, timeout=5.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(n in self.current for n in names):
                return True
        return False

    def send(self, names, target, duration):
        topic = ('/left_arm_controller' if names is LEFT_JOINTS else '/right_arm_controller')
        pub = self.create_publisher(JointTrajectory, topic + '/joint_trajectory', 10)

        msg = JointTrajectory()
        msg.joint_names = list(names)
        pt = JointTrajectoryPoint()
        pt.positions = list(target)
        pt.velocities = [0.0] * len(names)
        pt.time_from_start = to_duration(duration)
        msg.points = [pt]

        time.sleep(0.3)   # 等 publisher 建立连接
        pub.publish(msg)

    def wait_arrive(self, names, target, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(abs(self.current.get(n, 1e9) - t) < TOLERANCE
                   for n, t in zip(names, target)):
                return True
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arm', choices=['left', 'right', 'both'], default='both')
    ap.add_argument('--duration', type=float, default=6.0, help='运动时长（秒）')
    args = ap.parse_args()

    rclpy.init()
    node = Mover()

    jobs = []
    if args.arm in ('left', 'both'):
        jobs.append(('left', LEFT_JOINTS, LEFT_TARGET))
    if args.arm in ('right', 'both'):
        jobs.append(('right', RIGHT_JOINTS, RIGHT_TARGET))

    try:
        for name, joints, target in jobs:
            if not node.wait_for_state(joints):
                print(f'✘ 收不到 /joint_states，先确认 ros2_control 已启动')
                return 1

        for name, joints, target in jobs:
            print(f'→ {name}: 当前 ' +
                  '[' + ', '.join(f'{node.current[n]:+.2f}' for n in joints) + ']')
            node.send(joints, target, args.duration)

        deadline = time.time() + args.duration + 8.0
        for name, joints, target in jobs:
            ok = node.wait_arrive(joints, target, deadline - time.time())
            print(f'{"✔" if ok else "✘"} {name} ' +
                  ('已到位 ' if ok else '未在超时内到位 ') +
                  '[' + ', '.join(f'{node.current.get(n, float("nan")):+.2f}' for n in joints) + ']')
            if not ok:
                return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
