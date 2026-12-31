#!/usr/bin/env python3
"""域 108：横穿车尚未占据中心线时，检查真实 STVL、短时交叉预警及恢复。"""
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2

from test_nav_blocked_path import PREFIX, ROOT, fixture, scan


def exercise(node, proc, ros):
    clock = node.create_publisher(Clock, PREFIX + '/clock', 10)
    odom = node.create_publisher(Odometry, ros['odom_topic_name'], 10)
    cloud = node.create_publisher(PointCloud2, ros['map_topic_name'], 10)
    goal = node.create_publisher(PoseStamped, ros['target_topic_name'], 10)
    velocities = []
    node.create_subscription(Twist, ros['cmd_vel_name'], lambda m: velocities.append((m.linear.x, m.linear.y)), 100)
    pose, target, points = Odometry(), PoseStamped(), scan(False)
    for msg in (pose, target, points):
        msg.header.frame_id = 'world'
    pose.pose.pose.position.x, pose.pose.pose.position.z = 1.0, 0.09
    pose.pose.pose.orientation.w = target.pose.orientation.w = 1.0
    pose.twist.twist.linear.x = 2.0
    target.pose.position.x = 8.0

    def tick(i, y):
        stamp = rclpy.time.Time(nanoseconds=(100+i)*100_000_000).to_msg()
        clock.publish(Clock(clock=stamp))
        pose.header.stamp = points.header.stamp = stamp
        odom.publish(pose)
        # 两层体素使每格至少有两个邻居，满足 STVL 快速确认；最近仍离中心线 0.675 m。
        points.data = b''.join(struct.pack('<ffff', x, y, z, 1.)
                               for x in (1.575, 1.625, 1.675) for z in (0.225, 0.275))
        points.width, points.row_step = 6, 96
        cloud.publish(points)
        velocities.clear()
        end = monotonic() + 0.095
        while monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.003)
        if proc.poll() is not None:
            raise RuntimeError(f'NAV exited early: {proc.returncode}')
        return velocities[-4:]

    for i in range(20):
        tick(i, 1.275)
    if not all(pub.get_subscription_count() for pub in (clock, odom, cloud, goal)):
        raise RuntimeError('incomplete ROS connections')
    target.header.stamp = pose.header.stamp
    goal.publish(target)
    for i in range(20, 30):
        v = tick(i, 1.275)
    if len(v) != 4 or not all(x > 0.1 for x, _ in v):
        raise RuntimeError(f'no forward motion: {v}')
    for i, y in enumerate((1.075, 0.875, 0.675), 30):
        v = tick(i, y)
        print(f'y={y}: {v}')
    if v != [(0.0, 0.0)]*4:
        raise RuntimeError('no predictive stop before crossing')
    for i in range(33, 39):
        v = tick(i, 0.675)
    if len(v) != 4 or not all(x > 0.1 for x, _ in v):
        raise RuntimeError(f'no recovery after object stops: {v}')


def main():
    (ROOT / '.cache').mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT / '.cache', prefix='crossing_') as tmp:
        os.environ.update(ROS_DOMAIN_ID='108', ROS_LOCALHOST_ONLY='1', ROS_HOME=tmp, ROS_LOG_DIR=tmp)
        os.chdir(tmp)
        ros = fixture()
        Path('hall.pgm').write_bytes(b'P5\n80 200\n255\n' + bytes([254]) * (80*200))
        Path('hall.yaml').write_text('image: hall.pgm\nresolution: 0.05\norigin: [0.0, -2.0, 0.0]\n')
        rclpy.init(args=[])
        node = rclpy.create_node('nav_crossing_test')
        args = [ROOT / 'build/nav-ros-p012/ma_nav', '--ros-args', '-p', f'planner_params_path:={tmp}/planner.yaml',
                '-p', 'use_sim_time:=true', '-r', f'/clock:={PREFIX}/clock']
        try:
            with open('nav.log', 'w') as log, subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT) as proc:
                try:
                    exercise(node, proc, ros)
                finally:
                    proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        raise
                if proc.returncode:
                    raise RuntimeError(f'NAV exit {proc.returncode}')
        except Exception:
            print(Path('nav.log').read_text(errors='replace')[-1500:])
            raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            os.chdir(ROOT)
    print('PASS: crossing guard stopped before occupancy and resumed')


if __name__ == '__main__':
    main()
