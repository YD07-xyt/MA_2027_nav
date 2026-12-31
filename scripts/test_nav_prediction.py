#!/usr/bin/env python3
"""08：走廊中心参考轨迹安全，仅改变横向测速，验证预测越界停车与恢复。"""

import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
from time import monotonic

sys.dont_write_bytecode = True

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Int16

from test_nav_blocked_path import PREFIX, ROOT, fixture, scan


def exercise(node, proc, ros):
    base = node.create_publisher(Odometry, ros['odom_topic_name'], 10)
    cloud = node.create_publisher(PointCloud2, ros['map_topic_name'], 10)
    target = node.create_publisher(PoseStamped, ros['target_topic_name'], 10)
    commands, states, paths = [], [], []
    node.create_subscription(Twist, ros['cmd_vel_name'], commands.append, 500)
    node.create_subscription(Int16, PREFIX + '/feedback', lambda m: states.append(m.data), 100)
    node.create_subscription(NavPath, PREFIX + '/opt_path', paths.append, 10)
    odom, goal, clear = Odometry(), PoseStamped(), scan(False)
    for msg in (odom, goal, clear):
        msg.header.frame_id = 'world'
    odom.pose.pose.position.x, odom.pose.pose.position.z = 1.0, 0.09
    odom.pose.pose.orientation.w = goal.pose.orientation.w = 1.0
    goal.pose.position.x = 8.0

    def publish_inputs():
        odom.header.stamp = clear.header.stamp = node.get_clock().now().to_msg()
        base.publish(odom)
        cloud.publish(clear)
        return monotonic()

    phase, since = 'ready', monotonic()
    last_input = last_cmd = running = 0.0
    forward = zeros = 0
    while True:
        rclpy.spin_once(node, timeout_sec=0.005)
        now = monotonic()
        if proc.poll() is not None or now - since > (8 if phase == 'ready' else 3):
            raise RuntimeError(f'{phase}: timeout or exit {proc.returncode}, forward={forward}, zeros={zeros}')
        if now - last_input >= 0.025:
            if phase != 'ready' and now - last_input > 0.15:
                raise RuntimeError('sensor publication stalled')
            last_input = publish_inputs()
        for state in states:
            if state == 1:
                running = now
            elif state != 0 or running:
                raise RuntimeError(f'{phase}: unexpected nav_feedback={state}')
        states.clear()
        if phase == 'ready':
            commands.clear()
            paths.clear()
            if now - since > 1 and all(p.get_subscription_count() == 1 for p in (base, cloud, target)):
                goal.header.stamp = odom.header.stamp
                target.publish(goal)
                phase, since = 'forward', now
            continue
        if last_cmd and now - last_cmd > 0.2:
            raise RuntimeError(f'{phase}: command stream lost')
        if phase == 'risk' and now - since > 0.2:
            raise RuntimeError('no prompt stop after lateral velocity injection')
        for msg in commands:
            last_cmd = now
            v, w = msg.linear, msg.angular
            values = (v.x, v.y, v.z, w.x, w.y, w.z)
            if not all(map(math.isfinite, values)):
                raise RuntimeError(f'invalid Twist: {values}')
            if phase == 'risk' and not any(values):
                print(f'stop after {now-since:.3f}s')
                phase, since = 'stop', now
            if phase == 'stop':
                if any(values):
                    raise RuntimeError(f'nonzero Twist during stop: {values}')
                zeros += 1
            elif phase in ('forward', 'resume'):
                forward = forward + 1 if v.x > 0.01 else 0
                if forward >= 10 and running >= since and paths:
                    points = [p.pose.position for p in paths[-1].poses]
                    if len(points) < 2 or not all(0.8 < p.x < 9.2 and abs(p.y) < 0.1 for p in points):
                        raise RuntimeError(f'{phase}: invalid centerline reference')
                    print(f'{phase}: {len(points)} centerline points, {forward} forward commands, vx={v.x:.3f}')
                    if phase == 'resume':
                        return
                    odom.twist.twist.linear.y = 2.7
                    phase, forward = 'risk', 0
                    since = last_input = publish_inputs()
        commands.clear()
        if phase == 'stop' and now - since >= 2:
            if zeros < 100:
                raise RuntimeError(f'insufficient stop samples: {zeros}')
            print(f'stopped for {now-since:.3f}s: {zeros} zero commands')
            paths.clear()
            odom.twist.twist.linear.y = 0.0
            phase = 'resume'
            since = last_input = publish_inputs()


def main():
    cache = ROOT / '.cache'
    cache.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=cache, prefix='prediction_') as tmp:
        os.chdir(tmp)
        os.environ.update(ROS_DOMAIN_ID='107', ROS_LOCALHOST_ONLY='1', ROS_HOME=tmp, ROS_LOG_DIR=tmp)
        ros = fixture()
        rclpy.init(args=[])
        node = rclpy.create_node('prediction_test')
        args = [ROOT / 'build/nav-ros-p012/ma_nav', '--ros-args', '-p', f'planner_params_path:={tmp}/planner.yaml',
                '-r', f'/ma_nav/nav_feedback:={PREFIX}/feedback', '-r', f'/ma_nav/opt_path:={PREFIX}/opt_path']
        try:
            with open('nav.log', 'w') as log, subprocess.Popen(
                args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
            ) as proc:
                try:
                    exercise(node, proc, ros)
                finally:
                    proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        raise
                if proc.returncode != 0:
                    raise RuntimeError(f'ma_nav exited {proc.returncode}')
        except Exception:
            print(Path('nav.log').read_text(errors='replace')[-2000:])
            raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            os.chdir(ROOT)
    print('PASS: lateral prediction stop, one goal, ma_nav exit 0')


if __name__ == '__main__':
    main()
