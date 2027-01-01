#!/usr/bin/env python3
"""Isolated RMUC2027 six-body test. No ground truth is sent to NAV."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Int16, String
from visualization_msgs.msg import MarkerArray
import yaml


NAV = Path(__file__).resolve().parents[1]
ROOT = NAV.parents[1]
INSTALL = ROOT / 'install'
SIM = INSTALL / 'ma_mujoco_sim'
CONFIG = SIM / 'share/ma_mujoco_sim/config'
PEERS = ['red2', 'red3', 'blue1', 'blue2', 'blue3']


def read(path):
    return yaml.safe_load(path.read_text())


def prepare(work, case):
    for name in ['global_map.pgm', 'global_map.yaml', 'global_map.terrain.bin', 'tunnel_regions.yaml']:
        shutil.copyfile(ROOT / 'map/mujoco/rmuc2027/red1' / name, work / name)
    teams = read(CONFIG / 'teams.yaml')
    patrol = teams['ma_mujoco_sim']['ros__parameters']['patrol']
    routes = patrol['RMUC2027']
    if case == 'cross':
        routes['red3'] = [4.71, 8.40, 0.345, 0., 4.71, 10.90]
        routes['red2'] = [5.76, 10.65, 0.345, 0., 5.76, 9.50]
    elif case == 'diagonal':
        patrol['speed'] = 1.35
        routes['red3'] = [5.34, 8.64, .345, 0., 4.47, 10.90]
    elif case == 'headon':
        routes['red3'] = [6.85, 9.75, 0.345, 0., 4.20, 9.75]
    elif case == 'follow':
        patrol['speed'] = .55
        routes['red3'] = [4.32, 9.68, .345, 0., 7.80, 9.68]
    elif case == 'occlusion':
        routes['red2'] = [4.27, 9.6, .345, 0., 4.27, 9.6]
        routes['red3'] = [5.42, 8.48, .345, 0., 5.42, 10.75]
    else:
        routes['red3'] = [4.40, 8.45, 0.345, 0., 4.40, 7.75]
    sentry = read(CONFIG / 'sentry.yaml')['ma_mujoco_sim']['ros__parameters']
    roll, pitch, yaw = sentry['lidar']['rpy']
    x, y, z = sentry['lidar']['xyz']
    dx, dy, dz = sentry['imu']['xyz']
    if pitch or yaw or any(sentry['imu']['rpy']):
        raise ValueError('unexpected MA27 extrinsics')
    offset = [x+dx, y+math.cos(roll)*dy-math.sin(roll)*dz, z+math.sin(roll)*dy+math.cos(roll)*dz]
    front = read(INSTALL / 'frontend/share/frontend/config/lio.yaml')
    back = read(INSTALL / 'backend/share/backend/config/backend.yaml')
    for section in ['uwb', 'prior_map', 'loop', 'startup_hint', 'visualization']:
        back[section]['enabled'] = False
    back['trajectory'].update(save_directory=str(work/'runtime'), save_on_shutdown=False)
    back['output']['legacy']['enabled'] = False
    back['common']['body']['rotation'].update(roll_deg=math.degrees(roll), pitch_deg=0., yaw_deg=0.)
    back['common']['body']['offset'].update(x=-offset[0], y=-offset[1], z=-offset[2])
    back['pure_odometry'].update(origin_x=offset[0], origin_y=offset[1])
    back['use_sim_time'] = True
    grid = read(NAV/'config/map_sim.yaml')
    planner = read(NAV/'config/planner_sim.yaml')
    planner['ros2'].update(map_params_path=str(work/'map.yaml'), global_map_path=str(work/'global_map.pgm'),
                           save_global_map_path=str(work/'saved'), tunnel_regions_path=str(work/'tunnel_regions.yaml'),
                           target_topic_name='/probe/goal', cmd_vel_name='/probe/cmd', fold_cmd_topic_name='/probe/fold',
                           fold_feedback_topic_name='/ma_nav/fold_state')
    speed = sentry['chassis']['max_speed']
    p = planner['planner_config']
    p['path_planning_params']['max_vel'] = p['ma_spline_opt_params']['v_max'] = speed
    duration = sentry['gimbal']['fold']['duration']
    p['fold_params'].update(fold_time=duration, unfold_time=duration)
    planner['mpc_param']['x_min'][2:] = [-speed]*2
    planner['mpc_param']['x_max'][2:] = [speed]*2
    for name, config in [('teams', teams), ('map', grid), ('planner', planner), ('front', front),
                         ('backend', {'/**': {'ros__parameters': back}})]:
        (work/(name+'.yaml')).write_text(yaml.safe_dump(config, sort_keys=False))
    return planner['ros2']


def run(args, work, node, procs, trace):
    cfg = prepare(work, args.case)
    now = 0.
    latest = {}
    cutoff = False
    if args.case == 'emergency':
        # 只切断 NAV 的感知输入，定位继续运行；只以速度真值触发，不反馈给控制器。
        relay = node.create_publisher(PointCloud2, '/probe/cloud', 1)
        node.create_subscription(PointCloud2, cfg['map_topic_name'], lambda m: None if cutoff else relay.publish(m),
                                 qos_profile_sensor_data)
    def launch(key, path, *options):
        env = os.environ.copy()
        if key == 'rviz':
            plugin = Path('/opt/ros/humble/lib/libnav2_rviz_plugins.so')
            if plugin.exists():
                env['LD_PRELOAD'] = str(plugin)
        with (work/(key+'.log')).open('w') as log:
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            print(key, digest, flush=True)
            with (work/'processes.jsonl').open('a') as meta:
                print(json.dumps([key, str(path), digest, options]), file=meta)
            procs.append(subprocess.Popen([str(path), '--ros-args', *options], stdout=log, env=env,
                                          stderr=subprocess.STDOUT, cwd=work, start_new_session=True))

    def receive(key, m):
        nonlocal now
        if key == 'clock':
            now = m.clock.sec + 1e-9*m.clock.nanosec
            return
        if isinstance(m, Odometry):
            p, v = m.pose.pose.position, m.twist.twist.linear
            q = m.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            data = [p.x, p.y, v.x, v.y, m.header.stamp.sec+1e-9*m.header.stamp.nanosec, yaw]
        elif key == 'cmd':
            data = [m.linear.x, m.linear.y]
        elif key == 'tracks':
            if m.markers:
                stamp = m.markers[0].header.stamp
                trace.append((now, 'event', stamp.sec+stamp.nanosec*1e-9))
            data = [[a.id, a.points[0].x, a.points[0].y, a.points[1].x-a.points[0].x,
                     a.points[1].y-a.points[0].y] for a in m.markers if a.ns == 'velocity' and len(a.points) == 2]
        elif key == 'stvl':
            data = np.ndarray((m.width*m.height, 2), dtype='<f4', buffer=m.data,
                              strides=(m.point_step, 4)).tolist() if m.width else []
        else:
            data = m.data
        latest[key] = data
        trace.append((now, key, data))

    def wait(ok, limit):
        end = time.monotonic()+limit
        while not ok():
            if time.monotonic() >= end or any(p.poll() is not None for p in procs):
                raise RuntimeError(f'timeout or process exit at {now}: {list(latest)}, state={latest.get("state")}')
            rclpy.spin_once(node, timeout_sec=.05)

    streams = [('clock', Clock, '/clock'), ('ego', Odometry, '/sim/ground_truth/odom'),
               ('lio', Odometry, cfg['odom_topic_name']), ('quality', String, '/backend_node/localization_state'),
               ('fold', Bool, '/ma_nav/fold_state'), ('cmd', Twist, '/probe/cmd'),
               ('state', Int16, '/ma_nav/nav_feedback'), ('tracks', MarkerArray, '/ma_nav/dynamic_tracks'),
               ('stvl', PointCloud2, '/ma_nav/map/stvl_dynamic')]
    streams.extend((k, Odometry, '/sim/robots/'+k+'/odom') for k in PEERS)
    for key, typ, topic in streams:
        node.create_subscription(typ, topic, lambda m, k=key: receive(k, m), qos_profile_sensor_data
                                 if key in ('clock', 'quality', 'tracks', 'stvl') else 100)
    goal = node.create_publisher(PoseStamped, '/probe/goal', 5)
    until = time.monotonic()+1.5
    wait(lambda: time.monotonic() >= until, 4)
    if now or latest or node.get_node_names() != [node.get_name()]:
        raise RuntimeError('domain is not empty')
    launch('sim', SIM/'lib/ma_mujoco_sim/simulation', '--params-file', str(CONFIG/'sentry.yaml'),
           '--params-file', str(work/'teams.yaml'), '-p', 'world:=RMUC2027', '-p', 'robot:=sentry', '-p', 'teams:=true',
           '-p', 'headless:=true', '-p', 'mid360:=true', '-p', 'competition:=false', '-p', 'nav_robot:=red1',
           '-r', '/cmd_vel:=/probe/cmd', '-r', '/gimbal/fold:=/probe/fold')
    wait(lambda: now >= 1 and all(k in latest for k in PEERS+['ego']), 35)
    launch('backend', INSTALL/'backend/lib/backend/backend_node', '-r', '__node:=backend_node',
           '--params-file', str(work/'backend.yaml'), '-r', '/tf:=/sim/lio/tf')
    launch('front', INSTALL/'frontend/lib/frontend/zlio_node', '-p', f'config_file:={work}/front.yaml',
           '-p', 'input_type:=livox', '-p', 'lidar_topic:=/livox/lidar', '-p', 'imu_topic:=/livox/imu',
           '-p', 'imu_acceleration_scale:=1.0', '-p', 'use_sim_time:=true', '-p', 'coordinated_reset:=true')
    launch('fold', INSTALL/'bringup/lib/bringup/mujoco_fold_feedback.py', '-p', 'use_sim_time:=true')
    wait(lambda: 'lio' in latest and 'fold' in latest and 'pose_trusted=true' in latest.get('quality', ''), 55)
    remap = ['-r', cfg['map_topic_name']+':=/probe/cloud'] if args.case == 'emergency' else []
    launch('nav', args.binary, '-p', 'use_sim_time:=true', '-p', f'planner_params_path:={work}/planner.yaml', *remap)
    if args.rviz:
        launch('rviz', Path(shutil.which('rviz2')), '-p', 'use_sim_time:=true', '--', '-d', str(NAV/'config/nav.rviz'), '-f', 'map')
    wait(lambda: goal.get_subscription_count() == 1 and node.count_publishers('/probe/cmd') == 1, 18)
    ready = now+4.
    wait(lambda: now >= ready, 45)
    if node.count_subscribers('/probe/cmd') != 2 or node.count_subscribers('/cmd_vel') or 'pose_trusted=true' not in latest['quality']:
        raise RuntimeError('control peers or localization invalid')
    if args.rviz:
        wait(lambda: node.count_subscribers('/ma_nav/dynamic_tracks') >= 2, 15)
    if args.case in ('cross', 'diagonal'):
        threshold = 8.85 if args.case == 'cross' else 8.95
        wait(lambda: latest['red3'][1] < threshold and latest['red3'][3] > .2, 55)
    elif args.case == 'follow':
        wait(lambda: latest['red3'][0] < 4.9 and latest['red3'][2] > .2, 60)
    elif args.case == 'headon':
        wait(lambda: latest['red3'][0] > 6.25 and latest['red3'][2] < -.2, 60)
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = rclpy.time.Time(nanoseconds=round(now*1e9)).to_msg()
    msg.pose.orientation.w = 1.
    msg.pose.position.x, msg.pose.position.y = (5.0 if args.case in ('brake', 'emergency') else 3.9), .15
    trace.append((now, 'goal', [msg.pose.position.x, .15]))
    goal.publish(msg)
    if args.case == 'emergency':
        wait(lambda: math.hypot(*latest['ego'][2:4]) >= 2., 25)
        cutoff = True
        trace.append((now, 'cutoff', latest['ego']))
        wait(lambda: math.hypot(*latest['cmd']) < 1e-5 and math.hypot(*latest['ego'][2:4]) <= .1, 10)
    else:
        wait(lambda: latest.get('state') in (2, 3), 100)
    end = now+.6
    wait(lambda: now >= end, 12)


def evaluate(args, trace):
    rows = lambda key: [(t, v) for t, k, v in trace if k == key]
    start, goal = rows('goal')[0]
    ego = np.array([v for _, v in rows('ego')])
    ts = ego[:, 4]
    others = {k: np.array([v for _, v in rows(k)]) for k in PEERS}
    def peer(k, t):
        a = others[k]
        return np.array([np.interp(t, a[:, 4], a[:, i]) for i in range(4)]).T
    minimum = min(np.linalg.norm(ego[:, :2]-peer(k, ts)[:, :2], axis=1).min() for k in PEERS)
    # MA27 moving/assembly.xml: 两车底盘均为半边长 .254 m 方盒，按四条分离轴检查投影。
    gaps = []
    for k, body in others.items():
        if np.max(np.diff(body[:, 4])) > .25 or body[0, 4] > start or body[-1, 4] < ts[-1]-.25:
            raise RuntimeError('incomplete peer truth '+k)
        rel = peer(k, ts)[:, :2]-ego[:, :2]
        heading = np.interp(ts, body[:, 4], np.unwrap(body[:, 5]))
        delta = heading-ego[:, 5]
        axes = []
        for angle in (heading, ego[:, 5]):
            c, s = np.cos(angle), np.sin(angle)
            axes.extend([abs(rel[:, 0]*c+rel[:, 1]*s), abs(rel[:, 1]*c-rel[:, 0]*s)])
        gaps.append(np.max(axes, axis=0)-.254*(1+abs(np.cos(delta))+abs(np.sin(delta))))
    gap = float(np.min(gaps))
    speed = np.linalg.norm(ego[:, 2:4], axis=1)
    peak = int(np.argmax(speed))
    stopped = np.flatnonzero((ts > ts[peak]) & (speed <= .1))
    matches, errors, ids = [], [], []
    events = rows('event')
    for i, (rx, tracks) in enumerate(rows('tracks')):
        t = events[i][1]
        target = peer('red3', t)
        if np.linalg.norm(target[2:]) < .35 or np.linalg.norm(target[:2]-peer_ego(ego, t)) > 4.5:
            continue
        xy = target[:2]-ego[0, :2]
        best = min(tracks, key=lambda a: math.dist(a[1:3], xy), default=None)
        found = best is not None and math.dist(best[1:3], xy) < .45
        matches.append(found)
        if found:
            ids.append(best[0])
            errors.append(math.dist(best[3:], target[2:]))
    # 占据与历史轨迹的空间交集只作拖影代理：统计落在上一秒足迹、当前已离开的位置。
    trails, background, cells = [], 0, 0
    last_inside = {}
    first = None
    for t, cloud in rows('stvl'):
        if not cloud:
            continue
        xy = np.unique(np.array(cloud), axis=0)
        centers = np.array([peer(k, t)[:2] for k in PEERS])-ego[0, :2]
        dist = np.linalg.norm(xy[:, None]-centers, axis=2)
        if first is None and np.min(dist[:, 1]) <= .40:
            first = t-rows('stvl')[0][0]
        cells += len(xy)
        for pt, d in zip(xy, dist.min(axis=1)):
            if d <= .40:
                last_inside[tuple(pt)] = t
            elif t-last_inside.get(tuple(pt), -10.) <= 1.:
                trails.append(t-last_inside[tuple(pt)])
            else:
                background += 1
    stats = dict(case=args.case, duration=rows('state')[-1][0]-start, min_center_m=float(minimum),
                 min_box_gap_m=gap, red3_first_from_first_stvl_s=first, trail_max_s=max(trails, default=None),
                 background_fraction=background/cells if cells else None,
                 event_to_probe_p99_s=float(np.percentile([t-e for t, e in events],99)) if events else None,
                 peak_mps=float(speed[peak]), stop_mps=float(speed[-1]), state=rows('state')[-1][1],
                 peak_to_stop_m=float(np.linalg.norm(ego[stopped[0], :2]-ego[peak, :2])) if stopped.size else None,
                 goal_error_m=math.dist(rows('lio')[-1][1][:2], goal), stvl_frames=len(rows('stvl')),
                 matched=len(ids), eligible=len(matches), id_changes=sum(a != b for a, b in zip(ids, ids[1:])),
                 velocity_mae=float(np.mean(errors)) if errors else None)
    if args.case == 'emergency':
        cut, pose = rows('cutoff')[0]
        zero = next(t for t, v in rows('cmd') if t >= cut and math.hypot(*v) < 1e-5)
        stats.update(cut_to_zero_s=zero-cut, cut_to_rest_m=math.dist(pose[:2], ego[-1, :2]),
                     zero_to_rest_m=math.dist(peer_ego(ego, zero), ego[-1, :2]))
        terminal = zero-cut <= .6 and all(math.hypot(*v) < 1e-5 for t, v in rows('cmd') if t > zero)
    else:
        terminal = stats['state'] == 3 and stats['goal_error_m'] < .3
    stats['pass'] = bool(gap > 0 and speed[peak] > (2.0 if args.case in ('brake', 'emergency') else .5) and
                         speed[-1] <= .1 and terminal and
                         math.hypot(*rows('cmd')[-1][1]) < 1e-5 and stats['stvl_frames'] and
                         (args.baseline or args.case != 'cross' or len(ids) >= 3))
    return stats


def peer_ego(ego, t):
    return [np.interp(t, ego[:, 4], ego[:, i]) for i in range(2)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', choices=['cross', 'headon', 'brake', 'follow', 'occlusion', 'emergency', 'diagonal'])
    parser.add_argument('--domain', required=True, type=int, choices=range(1, 102))
    parser.add_argument('--binary', required=True, type=Path)
    parser.add_argument('--baseline', action='store_true', help='pre-tracker binary only')
    parser.add_argument('--rviz', action='store_true')
    args = parser.parse_args()
    args.binary = args.binary.resolve(strict=True)
    folder = NAV/'.cache/nav-safety'
    folder.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix=args.case+'_', dir=folder))
    print(work, flush=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1', ROS_HOME=str(work),
                      ROS_LOG_DIR=str(work), TMPDIR=str(work), HOME=str(work))
    rclpy.init(args=[])
    node = rclpy.create_node('dynamic_mujoco_probe')
    procs, trace = [], []
    try:
        run(args, work, node, procs, trace)
        stats = evaluate(args, trace)
        print(stats)
        (work/'report.json').write_text(json.dumps(stats, indent=2, allow_nan=False))
        if not stats['pass']:
            raise SystemExit(1)
    finally:
        for proc in reversed(procs):
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        node.destroy_node()
        rclpy.try_shutdown()
        with (work/'trace.jsonl').open('w') as out:
            for row in trace:
                print(json.dumps(row), file=out)


if __name__ == '__main__':
    main()
