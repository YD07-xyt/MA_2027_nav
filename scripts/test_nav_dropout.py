#!/usr/bin/env python3
"""ROS 2 Humble：同一目标下依次中断里程计、点云，检查停车与重新交接。"""

import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Int16
from visualization_msgs.msg import Marker
import yaml

from test_nav_blocked_path import PREFIX, ROOT, fixture, scan

ODOM_TIMEOUT, CLOUD_TIMEOUT = 0.2, 0.5


def exercise(node, proc, ros):
    odom_pub = node.create_publisher(Odometry, ros['odom_topic_name'], 10)
    cloud_pub = node.create_publisher(PointCloud2, ros['map_topic_name'], 10)
    goal_pub = node.create_publisher(PoseStamped, ros['target_topic_name'], 10)
    odom, cloud, goal = Odometry(), scan(False), PoseStamped()
    odom.pose.pose.position.x, goal.pose.position.x = 1.0, 8.0
    odom.pose.pose.orientation.w = goal.pose.orientation.w = 1.0
    for msg in (odom, cloud, goal):
        msg.header.frame_id = 'world'

    last_running = last_plan = last_cmd = last_input = 0.0
    forward = 0
    phase = 'ready'

    def feedback(msg):
        nonlocal last_running
        if msg.data == 1:
            last_running = monotonic()
        elif msg.data != 0 or last_running:
            raise RuntimeError(f'{phase}: unexpected nav_feedback={msg.data}')

    def trajectory(msg):
        nonlocal last_plan
        # opt_path 在无新交接时也会发布；只认交接分支的非空样条标记。
        if msg.ns == 'trajectory' and msg.action == Marker.ADD and msg.points:
            last_plan = monotonic()

    commands = []

    def command(msg):
        v, w = msg.linear, msg.angular
        commands.append((monotonic(), (v.x, v.y, v.z, w.x, w.y, w.z)))

    node.create_subscription(Twist, ros['cmd_vel_name'], command, 500)
    node.create_subscription(Int16, PREFIX + '/feedback', feedback, 100)
    node.create_subscription(Marker, PREFIX + '/trajectory', trajectory, 10)

    def step(drop=None):
        nonlocal last_input, last_cmd, forward
        rclpy.spin_once(node, timeout_sec=0.005)
        now = monotonic()
        if proc.poll() is not None:
            raise RuntimeError(f'{phase}: early exit {proc.returncode}')
        if now - last_input >= 0.025:
            if phase != 'ready' and now - last_input > 0.15:
                raise RuntimeError(f'{phase}: sensor publication stalled')
            odom.header.stamp = cloud.header.stamp = node.get_clock().now().to_msg()
            if drop != 'odom':
                odom_pub.publish(odom)
            if drop != 'cloud':
                cloud_pub.publish(cloud)
            last_input = now
        if phase != 'ready' and last_cmd and now - last_cmd > 0.2:
            raise RuntimeError(f'{phase}: command stream lost')
        # spin_once 每次最多执行一个回调；无消息与收到全零必须区分。
        if commands:
            last_cmd, values = commands.pop()
            if not all(map(math.isfinite, values)):
                raise RuntimeError(f'{phase}: invalid Twist {values}')
            forward = forward + 1 if values[0] > 0.01 else 0
            return values
        return None

    start = monotonic()
    while monotonic() - start < 1 or not all(
        p.get_subscription_count() == 1 for p in (odom_pub, cloud_pub, goal_pub)
    ):
        step()
        if monotonic() - start > 8:
            raise RuntimeError('ready: discovery timeout')
    # 空闲期没有连续发令契约，从发目标后的首条指令开始检查间隔。
    last_cmd = 0.0
    goal.header.stamp = node.get_clock().now().to_msg()
    goal_pub.publish(goal)

    def moving(label):
        nonlocal phase, forward
        phase, forward, since = label, 0, monotonic()
        while forward < 10 or min(last_running, last_plan) < since:
            step()
            if monotonic() - since > 3:
                raise RuntimeError(f'{phase}: forward={forward}, running={last_running >= since}, '
                                   f'new trajectory={last_plan >= since}')
        print(f'{phase}: new trajectory, RUNNING, {forward} consecutive forward commands')

    moving('initial')
    for phase, timeout in (('odom', ODOM_TIMEOUT), ('cloud', CLOUD_TIMEOUT)):
        # 从最后一次实际发布计时，给 DDS、控制周期和测试端调度留余量。
        sent = last_input
        while True:
            values = step(phase)
            if monotonic() - sent > timeout + 0.1:
                raise RuntimeError(f'{phase}: no timely stop')
            if values is not None and not any(values):
                stopped = last_cmd
                break
        if stopped - sent < timeout - 0.03:
            raise RuntimeError(f'{phase}: premature stop after {stopped-sent:.3f}s')
        zeros = 1
        while last_cmd - stopped < 1:
            values = step(phase)
            if values is not None:
                if any(values):
                    raise RuntimeError(f'{phase}: nonzero while stopped {values}')
                zeros += 1
        if zeros < 50:
            raise RuntimeError(f'{phase}: insufficient zero samples: {zeros}')
        print(f'{phase}: stop after {stopped-sent:.3f}s, {zeros} zeros over {last_cmd-stopped:.3f}s')
        moving('resume ' + phase)


def main():
    cache = ROOT / '.cache'
    cache.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=cache, prefix='dropout_') as tmp:
        os.environ.update(ROS_DOMAIN_ID='105', ROS_LOCALHOST_ONLY='1', ROS_HOME=tmp,
                          ROS_LOG_DIR=tmp, TMPDIR=tmp)
        os.chdir(tmp)
        ros = fixture()
        path = Path('planner.yaml')
        cfg = yaml.safe_load(path.read_text())
        sim = yaml.safe_load((ROOT / 'config/planner_sim.yaml').read_text())
        for params in (cfg['ros2'], sim['ros2']):
            if (params['control_odom_timeout_sec'], params['cloud_timeout_sec']) != (ODOM_TIMEOUT, CLOUD_TIMEOUT):
                raise RuntimeError('unexpected input timeouts in planner YAML')
        rclpy.init(args=[])
        node = rclpy.create_node('nav_dropout_test')
        args = [ROOT / 'build/nav-ros-p012/ma_nav', '--ros-args', '-p',
                f'planner_params_path:={tmp}/planner.yaml', '-r', f'/ma_nav/nav_feedback:={PREFIX}/feedback',
                '-r', f'/ma_nav/trajectory:={PREFIX}/trajectory']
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
            print(Path('nav.log').read_text(errors='replace')[-3000:])
            raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            os.chdir(ROOT)
    print('PASS: odom and cloud dropout, one goal, ma_nav exit 0')


if __name__ == '__main__':
    main()
