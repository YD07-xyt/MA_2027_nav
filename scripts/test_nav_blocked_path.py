#!/usr/bin/env python3
"""ROS 2 Humble：单次目标，动态横墙封路停车，解除后恢复前进。"""

import math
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
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Int16
import yaml

ROOT = Path(__file__).resolve().parents[1]
PREFIX = f"/blocked_path_{os.getpid()}"


def fixture():
    # PGM 行对应 X；导航模式地图外不可通行。
    Path('hall.pgm').write_bytes(b'P5\n32 200\n255\n' + bytes([254]) * (32 * 200))
    Path('hall.yaml').write_text('image: hall.pgm\nresolution: 0.05\norigin: [0.0, -0.8, 0.0]\n')
    cfg = yaml.safe_load((ROOT / 'config/planner.yaml').read_text())
    cfg['map']['mapping_model'] = False
    cfg['logger'].update(enable=False, dir='logs')
    ros = cfg['ros2']
    for key in ros:
        if key.endswith(('_topic_name', '_srv_topic')) or key == 'cmd_vel_name':
            ros[key] = PREFIX + '/' + key
    ros.update(frame_id='world', map_odom_topic_name='', nav_segment_timeout_sec=20.0,
               map_params_path=str(ROOT / 'config/map.yaml'), global_map_path='hall.pgm',
               tunnel_regions_path='tunnels.yaml', save_global_map_path='map')
    Path('planner.yaml').write_text(yaml.safe_dump(cfg))
    return ros


def scan(blocked):
    # 封路帧只打横墙；解除后以远处地面回波穿过旧墙清障，保持有效感知。
    fields = [PointField(name=c, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, c in enumerate(('x', 'y', 'z', 'intensity'))]
    x, z = (2.525, 0.2) if blocked else (4.025, 0.0)
    data = b''.join(struct.pack('<ffff', x, i/100, z, 1.0) for i in range(-79, 80))
    return PointCloud2(height=1, width=len(data)//16, fields=fields, point_step=16,
                       row_step=len(data), data=data, is_dense=True)


def exercise(node, proc, ros):
    odom_pub = node.create_publisher(Odometry, ros['odom_topic_name'], 10)
    cloud_pub = node.create_publisher(PointCloud2, ros['map_topic_name'], 10)
    goal_pub = node.create_publisher(PoseStamped, ros['target_topic_name'], 10)
    commands, states = [], []

    def command(msg):
        v, w = msg.linear, msg.angular
        commands.append((monotonic(), (v.x, v.y, v.z, w.x, w.y, w.z)))

    node.create_subscription(Twist, ros['cmd_vel_name'], command, 500)
    node.create_subscription(Int16, PREFIX + '/feedback',
                             lambda m: states.append((monotonic(), m.data)), 100)
    odom, goal = Odometry(), PoseStamped()
    odom.pose.pose.position.x, goal.pose.position.x = 1.0, 8.0
    odom.pose.pose.orientation.w = goal.pose.orientation.w = 1.0
    clear, wall = scan(False), scan(True)
    for msg in (odom, goal, clear, wall):
        msg.header.frame_id = 'world'

    phase, since = 'ready', monotonic()
    last_input = last_cmd = last_running = 0.0
    forward = zeros = 0
    while True:
        rclpy.spin_once(node, timeout_sec=0.005)
        now = monotonic()
        if proc.poll() is not None or now - since > (8 if phase == 'ready' else 3):
            raise RuntimeError(f'{phase}: timeout or early exit ({proc.returncode}), forward={forward}, zeros={zeros}')
        if now - last_input >= 0.025:
            if phase != 'ready' and now - last_input > 0.15:
                raise RuntimeError('sensor publication stalled')
            cloud = wall if phase in ('block', 'stop') else clear
            odom.header.stamp = cloud.header.stamp = node.get_clock().now().to_msg()
            odom_pub.publish(odom)
            cloud_pub.publish(cloud)
            last_input = now
        for t, state in states:
            if state == 1:
                last_running = t
            elif state != 0 or last_running:
                raise RuntimeError(f'{phase}: unexpected nav_feedback={state}')
        states.clear()
        if phase == 'ready':
            commands.clear()
            if now - since > 1 and all(p.get_subscription_count() == 1 for p in (odom_pub, cloud_pub, goal_pub)):
                goal.header.stamp = node.get_clock().now().to_msg()
                goal_pub.publish(goal)
                phase, since = 'forward', now
            continue
        # 无路重试不周期发布 RUNNING；以 Twist 连续性检查存活，前后分别要求新 RUNNING。
        if last_cmd and now - last_cmd > 0.2:
            raise RuntimeError(f'{phase}: command stream lost')
        for t, values in commands:
            last_cmd = t
            if not all(map(math.isfinite, values)):
                raise RuntimeError(f'invalid Twist: {values}')
            if phase == 'block' and not any(values):
                print(f'stop after {t-since:.3f}s')
                phase, since = 'stop', t
            if phase == 'stop':
                if any(values):
                    raise RuntimeError(f'nonzero Twist during stop: {values}')
                zeros += 1
            elif phase in ('forward', 'resume'):
                forward = forward + 1 if values[0] > 0.01 else 0
                if forward >= 10 and last_running >= since:
                    print(f'{phase}: {forward} consecutive forward commands, vx={values[0]:.3f}')
                    if phase == 'resume':
                        return
                    wall.header.stamp = node.get_clock().now().to_msg()
                    cloud_pub.publish(wall)
                    phase, since, forward = 'block', now, 0
        commands.clear()
        if phase == 'stop' and now - since >= 2:
            if zeros < 100:
                raise RuntimeError(f'insufficient stop samples: {zeros}')
            print(f'stopped for {now-since:.3f}s: {zeros} zero commands')
            clear.header.stamp = node.get_clock().now().to_msg()
            cloud_pub.publish(clear)
            phase, since = 'resume', now


def main():
    cache = ROOT / '.cache'
    cache.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=cache, prefix='blocked_') as tmp:
        os.chdir(tmp)
        os.environ.update(ROS_DOMAIN_ID='103', ROS_LOCALHOST_ONLY='1', ROS_HOME=tmp, ROS_LOG_DIR=tmp)
        ros = fixture()
        rclpy.init(args=[])
        node = rclpy.create_node('blocked_path_test')
        args = [ROOT / 'build/nav-ros-p012/ma_nav', '--ros-args', '-p',
                f'planner_params_path:={tmp}/planner.yaml', '-r', f'/ma_nav/nav_feedback:={PREFIX}/feedback']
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
    print('PASS: blocked path, one goal, ma_nav exit 0')


if __name__ == '__main__':
    main()
