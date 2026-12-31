#!/usr/bin/env python3
"""ROS 2 Humble：真实 ma_nav 的世界系测速、普通限幅、反向制动与停车到达。"""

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
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Int16
import yaml

from test_nav_blocked_path import ROOT, fixture, scan

STEP_NS = 25_000_000
DT = STEP_NS / 1e9
EPS = 1e-6
IDLE, RUNNING, FAILED, SUCCESS = 0, 1, 2, 3


def exercise(node, proc, ros, prefix, case, limits, radius):
    clock = node.create_publisher(Clock, prefix + '/clock', 10)
    base = node.create_publisher(Odometry, ros['odom_topic_name'], 10)
    cloud = node.create_publisher(PointCloud2, ros['map_topic_name'], 10)
    target = node.create_publisher(PoseStamped, ros['target_topic_name'], 10)
    commands, states = [], []
    cmd_sub = node.create_subscription(Twist, ros['cmd_vel_name'], commands.append, 500)
    feedback = node.create_subscription(Int16, prefix + '/feedback', lambda m: states.append(m.data), 100)
    odom, goal, clear = Odometry(), PoseStamped(), scan(False)
    for msg in (odom, goal, clear):
        msg.header.frame_id = 'world'
    # yaw = +90°：世界 +X 对应车体 -Y；里程计 twist 仍直接填世界 +X。
    odom.pose.pose.orientation.z = odom.pose.pose.orientation.w = math.sqrt(0.5)
    odom.pose.pose.position.z = 0.09  # map.yaml 底盘离地高度，保证 z=0 的回波是地面。
    goal.pose.orientation.w = 1.0
    x = 5.0
    tick = running = 0
    previous = (0.0, 0.0)
    success = False

    def step(phase, speed):
        nonlocal tick, x, running, previous, success
        tick += 1
        stamp = rclpy.time.Time(nanoseconds=10**9 + tick * STEP_NS).to_msg()
        clock.publish(Clock(clock=stamp))
        x += speed * DT
        if case == 'diagonal':
            odom.pose.pose.position.y = x - 5.0
            odom.twist.twist.linear.y = speed
        if phase == 'approach' and 8.0 - x < radius:
            phase = 'inside'
        odom.pose.pose.position.x = x
        odom.twist.twist.linear.x = speed
        odom.header.stamp = clear.header.stamp = stamp
        base.publish(odom)
        cloud.publish(clear)
        # 控制器是 10 ms 墙钟 timer。每步留多个周期，检查全部样本，不能只取末帧。
        end = monotonic() + 0.04
        while monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.002)
        where = f'{case}/{phase} tick={tick} x={x:.3f} measured={speed:.3f}'
        if proc.poll() is not None:
            raise RuntimeError(f'{where}: ma_nav exited {proc.returncode}')
        for state in states:
            if state == RUNNING and not success:
                running += 1
            elif state == SUCCESS and phase == 'parked':
                success = True
            elif state == FAILED:
                raise RuntimeError(f'{where}: nav_feedback=2 (FAILED)')
            elif state != IDLE or running:
                raise RuntimeError(f'{where}: unexpected nav_feedback={state}')
        states.clear()
        if phase not in ('ready', 'start') and not commands:
            raise RuntimeError(f'{where}: missing Twist')
        variation = 0.0
        for msg in commands:
            v, w = msg.linear, msg.angular
            vx, vy = -v.y, v.x
            if not math.isfinite(math.hypot(vx, vy)) or any((v.z, w.x, w.y, w.z)):
                raise RuntimeError(f'{where}: invalid Twist {msg}')
            if math.hypot(vx, vy) > limits['max_vel'] + EPS:
                raise RuntimeError(f'{where}: speed limit exceeded {(vx, vy)}')
            if phase in ('start', 'forward', 'approach', 'inside', 'resume'):
                variation += math.dist(previous, (vx, vy))
                if variation > limits['max_acc'] * DT + EPS:
                    raise RuntimeError(f'{where}: sum |Δv|={variation:.6f} over {DT}s')
            if speed > 0.1 and vx < -EPS:
                raise RuntimeError(f'{where}: premature reverse vx={vx:.6f}')
            previous = vx, vy
        commands.clear()
        return previous

    def send_goal(dest):
        goal.header.stamp = odom.header.stamp
        goal.pose.position.x = dest
        target.publish(goal)

    ready = 0
    for _ in range(200):
        step('ready', 0.0)
        matched = (all(p.get_subscription_count() for p in (clock, base, cloud, target))
                   and node.count_publishers(cmd_sub.topic_name) and node.count_publishers(feedback.topic_name))
        ready = ready + 1 if matched else 0
        if ready >= 15:
            break
    else:
        raise RuntimeError('ROS discovery timeout')

    if case == 'diagonal':
        goal.pose.position.y = 6.0
        send_goal(11.0)
        for _ in range(10):
            step('start', 0.0)
        # 两个分量都在分轴限制内，合速度约 3.39 m/s，必须被限制到 3 m/s。
        for _ in range(50):
            vx, vy = step('forward', 2.4)
        if not running or min(vx, vy) < 1.9 or math.hypot(vx, vy) < 2.99:
            raise RuntimeError(f'diagonal did not exercise speed cap: {previous}')
        return
    send_goal(8.0)
    for _ in range(80):
        vx, vy = step('start', 0.0)
        if running and vx > 0.05:
            break
    else:
        raise RuntimeError(f'{case}: no forward start, running={running}, v={previous}')

    stable = 0
    for _ in range(40):
        vx, vy = step('forward', 0.6)
        stable = stable + 1 if vx > 0.4 and abs(vy) < 0.05 else 0
        if stable >= 8:
            break
    else:
        raise RuntimeError(f'{case}: unstable world velocity at yaw=90°, v={previous}')

    if case == 'reverse':
        send_goal(1.0)
        # 先保持原速，再降到略高于 0.1 m/s，跨过刹车轨迹时长及多个规划周期。
        for _ in range(12):
            step('brake', 0.6)
        before = running
        for _ in range(24):
            step('brake', 0.12)
        if running == before:
            raise RuntimeError('no fresh RUNNING after preemption')
        stable = 0
        for _ in range(80):
            vx, vy = step('resume', 0.0)
            stable = stable + 1 if vx < -0.03 and abs(vy) < 0.05 else 0
            if stable >= 5:
                return
        raise RuntimeError(f'no sustained reverse after stop, v={previous}')

    # 强制以恒速驶入半径：仍在接近时应延续跟踪，不能按半径直接截断。
    while 8.0 - x >= radius:
        step('approach', 0.8)
    before = running
    while x + 0.8 * DT < 8.0 - EPS:
        vx, _ = step('inside', 0.8)
        if vx <= EPS:
            raise RuntimeError(f'premature cutoff on clear final approach at x={x:.3f}')
    if running == before:
        raise RuntimeError('no fresh RUNNING inside goal radius')
    # 合成测速不随指令减速，强行越过停车点后必须零速等待，不能反向追点或提前成功。
    for _ in range(3):
        step('overshoot', 0.8)
    if previous != (0.0, 0.0):
        raise RuntimeError(f'no stop after overshoot at x={x:.3f}, v={previous}')
    for _ in range(60):
        step('parked', 0.0)
        if success and previous == (0.0, 0.0):
            return
    raise RuntimeError(f'parked: success={success}, v={previous}')


def run(case, tmp):
    prefix = f'/motion_{os.getpid()}_{case}'
    ros = fixture()
    if case == 'diagonal':
        Path('hall.pgm').write_bytes(b'P5\n400 400\n255\n' + bytes([254])*160000)
        Path('hall.yaml').write_text('image: hall.pgm\nresolution: 0.05\norigin: [0.0, -5.0, 0.0]\n')
    cfg = yaml.safe_load(Path('planner.yaml').read_text())['planner_config']
    node = rclpy.create_node('motion_test_' + case)
    args = [ROOT / 'build/nav-ros-p012/ma_nav', '--ros-args', '-p',
            f'planner_params_path:={tmp}/planner.yaml', '-p', 'use_sim_time:=true',
            '-r', f'/clock:={prefix}/clock', '-r', f'/ma_nav/nav_feedback:={prefix}/feedback']
    try:
        with open('nav.log', 'w') as log, subprocess.Popen(
            args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        ) as proc:
            try:
                exercise(node, proc, ros, prefix, case, cfg['path_planning_params'],
                         cfg['replan_params']['goal_reached_radius'])
            finally:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    raise
            if proc.returncode != 0:
                raise RuntimeError(f'ma_nav exited {proc.returncode}')
    finally:
        node.destroy_node()


def main():
    cache = ROOT / '.cache'
    cache.mkdir(exist_ok=True)
    failures = []
    with tempfile.TemporaryDirectory(dir=cache, prefix='motion_') as tmp:
        os.environ.update(ROS_DOMAIN_ID='106', ROS_LOCALHOST_ONLY='1', ROS_HOME=tmp,
                          ROS_LOG_DIR=tmp, TMPDIR=tmp)
        rclpy.init(args=[])
        try:
            for case in ('reverse', 'arrival', 'diagonal'):
                folder = Path(tmp) / case
                folder.mkdir()
                os.chdir(folder)
                try:
                    run(case, folder)
                    print(f'PASS: {case}')
                except RuntimeError as exc:
                    print(Path('nav.log').read_text(errors='replace')[-3000:])
                    failures.append(f'{case}: {exc}')
        finally:
            os.chdir(ROOT)
            rclpy.try_shutdown()
    if failures:
        raise RuntimeError('\n'.join(failures))


if __name__ == '__main__':
    main()
