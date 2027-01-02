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
import sys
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
ORIGINAL = ('cross', 'headon', 'brake', 'follow', 'occlusion', 'emergency', 'diagonal')

# 固定 RMUC2027 red1 快照。导航目标为出生点相对 map，车流为 MuJoCo 世界坐标，单位 m。
# 巡逻顺序和回家点取 rmuc2027.xml；补给点来自 decision/config/match_points.yaml。
P1, P2, P3, P4 = (2.18, 3.2), (2.15, -.73), (8., 3.55), (10.6, 1.)
SPAWN = [3.21, 9.60]
FLANK = (1.20, -4.05)
SIDE_CROSS = [3.85, 7.8, .345, 0., 5.1, 7.8]
REAR = [1.80, 5.70, .295, 0., 2.70, 5.70]
MATCH = {
    'opening': dict(goals=[(2.65, 4.36)], speed=1.25, red3=[5.60, 10.50, .31, 0., 3.75, 10.50]),
    'patrol_pair': dict(goals=[P1, P2]),
    'patrol_far': dict(goals=[P3]),
    'patrol_mid': dict(goals=[P4]),
    'supply': dict(goals=[(-1.11, -7.50)]),
    'recall': dict(goals=[P1, (0., 0.)]),
    'screen': dict(goals=[(4.90, -3.45)], red2=REAR, red3=[4.30, 7.65, .345, 0., 4.30, 7.65]),
    'counterflow': dict(goals=[(4.90, -3.45)], speed=1.15, red2=REAR,
                        blue3=[8.1, 6.10, .31, 3.14159265, 4.4, 6.10]),
    'flank_cross': dict(goals=[FLANK], red2=REAR, red3=SIDE_CROSS, delay=0.),
    'flank_late': dict(goals=[FLANK], red2=REAR, red3=SIDE_CROSS, delay=.75),
    'two_wave': dict(goals=[FLANK], red2=[6.30, 6.20, .31, 0., 3.40, 6.20], red3=SIDE_CROSS, delay=0.),
    'handoff': dict(goals=[(1.25, -3.60)], speed=.8, red2=REAR,
                    red3=[4.46, 6.0, .31, 0., 7.86, 6.0]),
}
# 固定同一出发路口，分别改变车流速度 (m/s) 和触发后等待时间 (s)。
PHASES = {
    f'flank_v{round(speed*1000)}_d{round(delay*1000)}': dict(MATCH['flank_cross'], speed=speed, delay=delay)
    for speed in (.65, .875, 1.25) for delay in (0., .375, .75)
}
SCENES = MATCH | PHASES
FLAT = NAV/'map/mujoco_flat/rmuc2027/red1'
TUNNELS = [f't{i}_{kind}' for kind in ('forward', 'reverse', 'restart', 'fault', 'traffic') for i in range(6)]


def flat_scenes():
    audit = json.loads((FLAT/'audit.json').read_text())
    if hashlib.sha256((FLAT/'global_map.pgm').read_bytes()).hexdigest() != audit['pgm_sha256']:
        raise ValueError('flat PGM does not match the point and tunnel audit')
    points = {k: tuple(v['xy']) for k, v in audit['points'].items()}
    SCENES.update(opening=dict(MATCH['opening'], goals=[points['opening']]),
                  patrol_pair=dict(goals=[points['P1'], points['P2']]), patrol_mid=dict(goals=[points['P4']]),
                  recall=dict(goals=[points['P1'], points['home']]))
    for case in TUNNELS:
        i, kind = int(case[1]), case.split('_')[1]
        tunnel = audit['tunnels'][i]
        start, end = np.array(tunnel['ends'])
        if kind == 'reverse' or (kind == 'traffic' and i in (2, 3)):
            start, end = end, start
        axis = (end-start)/np.linalg.norm(end-start)
        center = np.array(tunnel['center'])
        goals = [tuple(end)]
        if kind == 'restart':
            goals.insert(0, tuple(center-.90*axis))
        scene = dict(goals=goals, start=start.tolist(), center=center.tolist(), axis=axis.tolist(), kind=kind)
        if kind == 'traffic':
            # 在出口外侧短距离巡逻；纵向窄道不安排横穿墙体的对车。
            a, b = (end+SPAWN+d*axis for d in (.70, 1.65))
            scene.update(red3=[*a.tolist(), .55, 0., *b.tolist()], speed=.65)
        SCENES[case] = scene


def read(path):
    return yaml.safe_load(path.read_text())


def prepare(work, case, flat=False):
    source = FLAT if flat else ROOT/'map/mujoco/rmuc2027/red1'
    for name in ['global_map.pgm', 'global_map.yaml', 'global_map.terrain.bin', 'tunnel_regions.yaml']:
        shutil.copyfile(source/name, work/name)
    teams = read(CONFIG / 'teams.yaml')
    patrol = teams['ma_mujoco_sim']['ros__parameters']['patrol']
    routes = patrol['RMUC2027']
    start = SCENES.get(case, {}).get('start', [0., 0.])
    if case in SCENES:
        scene = SCENES[case]
        if routes['red1'][:2] != SPAWN or routes['red1'][3] != 0.:
            raise ValueError('match scenarios require RMUC2027 red1 spawn and zero yaw')
        patrol['speed'] = scene.get('speed', patrol['speed'])
        routes.update({key: scene[key] for key in PEERS if key in scene})
        if case in TUNNELS:
            routes['red1'][:3] = [SPAWN[0]+start[0], SPAWN[1]+start[1], .55]
        (work/'scene.json').write_text(json.dumps(dict(case=case, **scene), indent=2))
    elif case == 'cross':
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
    back['pure_odometry'].update(origin_x=offset[0]+start[0], origin_y=offset[1]+start[1])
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
    cfg = prepare(work, args.case, args.flat)
    scene = SCENES.get(args.case, {})
    now = 0.
    latest = {}
    cutoff = False
    if scene.get('kind') == 'fault':
        feedback = node.create_publisher(Bool, '/probe/restored_fold', 1)
        node.create_subscription(Bool, '/ma_nav/fold_state', lambda m: feedback.publish(m) if cutoff else None, 1)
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
            if key == 'lio' and args.case in SCENES:
                # 记录车体 Z 轴在地图平面的投影，区分坡上低速与平地等待。
                data.extend([2*(q.x*q.z+q.w*q.y), 2*(q.y*q.z-q.w*q.x)])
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
    if args.case in TUNNELS:
        streams.append(('fold_cmd', Bool, '/probe/fold'))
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
    if scene.get('kind') == 'fault':
        remap += ['-r', '/ma_nav/fold_state:=/probe/restored_fold']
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
    # MuJoCo 的 twist 在车体系，不能直接用它判断世界系行驶方向。
    def world_vx(body):
        return math.cos(body[5])*body[2] - math.sin(body[5])*body[3]

    if args.case in TUNNELS and (math.dist(latest['lio'][:2], scene['start']) > .1 or
            math.dist(latest['ego'][:2], np.array(scene['start'])+SPAWN) > .1):
        raise RuntimeError(f"tunnel spawn mismatch: {latest['lio']}, {latest['ego']}")
    if 'delay' in scene:
        wait(lambda: latest['red3'][0] < 4.18 and world_vx(latest['red3']) > .2, 55)
        trigger = now
        trace.append((now, 'trigger', latest['red3']))
        wait(lambda: now >= trigger + scene['delay'], 4)
    elif args.case == 'opening':
        wait(lambda: latest['red3'][0] > 5.10 and world_vx(latest['red3']) < -.2, 55)
    elif args.case == 'handoff':
        wait(lambda: math.dist(latest['red3'][:2], scene['red3'][:2]) < .25, 55)
    elif args.case in ('cross', 'diagonal'):
        threshold = 8.85 if args.case == 'cross' else 8.95
        wait(lambda: latest['red3'][1] < threshold and latest['red3'][3] > .2, 55)
    elif args.case == 'follow':
        wait(lambda: latest['red3'][0] < 4.9 and latest['red3'][2] > .2, 60)
    elif args.case == 'headon':
        wait(lambda: latest['red3'][0] > 6.25 and latest['red3'][2] < -.2, 60)

    def send(x, y):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rclpy.time.Time(nanoseconds=round(now*1e9)).to_msg()
        msg.pose.orientation.w = 1.
        msg.pose.position.x, msg.pose.position.y = x, y
        latest.pop('state', None)
        trace.append((now, 'goal', [x, y]))
        goal.publish(msg)

    goals = scene.get('goals', [(5.0 if args.case in ('brake', 'emergency') else 3.9, .15)])
    send(*goals[0])
    if scene.get('kind') == 'fault':
        until = now+4.
        wait(lambda: now >= until, 30)
        trace.append((now, 'restore', True))
        cutoff = True
    if args.case == 'patrol_pair' or scene.get('kind') == 'restart':
        wait(lambda: latest.get('state') in (2, 3), 100)
        if latest['state'] == 3:
            resume = now + 1.
            wait(lambda: now >= resume, 8)
            send(*goals[1])
    elif args.case == 'recall':
        # 用定位进度触发抢占，不把真值或对车信息传给 NAV。
        wait(lambda: latest.get('state') in (2, 3) or (latest.get('state') == 1
             and math.hypot(*latest['lio'][:2]) >= 1.35 and math.hypot(*latest['lio'][2:4]) >= .4), 100)
        if latest['state'] == 1:
            send(*goals[1])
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
    goals = rows('goal')
    start, goal = goals[0][0], goals[-1][1]
    ego = np.array([v for _, v in rows('ego')])
    origin = SPAWN if args.case in TUNNELS else ego[0, :2]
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
        xy = target[:2]-origin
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
        centers = np.array([peer(k, t)[:2] for k in PEERS])-origin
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
    if args.flat:
        from PIL import Image
        cfg = read(FLAT/'global_map.yaml')
        image = np.asarray(Image.open(FLAT/'global_map.pgm'))[::-1]
        survey = np.asarray(Image.open(NAV/'map/mujoco_survey/rmuc2027/red1/global_map.pgm'))[::-1]
        grid = np.floor((ego[:, :2]-SPAWN-cfg['origin'][:2])/cfg['resolution']).astype(int)
        if (grid < 0).any() or (grid >= image.shape).any():
            raise RuntimeError('ego truth outside surveyed map')
        stats['forbidden_samples'] = int(np.count_nonzero((survey != image)[tuple(grid.T)]))
        stats['pass'] = stats['pass'] and not stats['forbidden_samples']
    if args.case in SCENES:
        scene = SCENES[args.case]
        end = next(t for t, state in rows('state') if t >= goals[-1][0] and state in (2, 3))
        active = (ts >= start) & (ts <= end)
        drive = ego[active]
        if len(drive) < 2 or np.max(np.diff(np.r_[start, drive[:, 4], end])) > .25:
            raise RuntimeError('incomplete ego truth during task')
        moving = drive[speed[active] >= .5]
        # 以真值复核“指令非零但底盘不动”，不把主动发零等待算作顶住障碍。
        commands = np.array([[t, math.hypot(*v)] for t, v in rows('cmd')])
        last = np.searchsorted(commands[:, 0], drive[:, 4], side='right') - 1
        requested = np.where(last >= 0, commands[last, 1], 0.)
        slow = speed[active] < .1
        intervals = np.diff(drive[:, 4])
        stalled = slow[:-1] & (requested[:-1] >= .12)
        edges = np.flatnonzero(np.diff(np.r_[False, stalled, False])).reshape(-1, 2)
        longest = max((drive[b, 4]-drive[a, 4] for a, b in edges), default=0.)
        stopped_at = None
        stops = []
        for t, cmd in rows('cmd'):
            if not start <= t <= end:
                continue
            if math.hypot(*cmd) < 1e-5:
                if stopped_at is None:
                    stopped_at = t
            elif stopped_at is not None:
                stops.append(t-stopped_at)
                stopped_at = None
        # 分段核对反馈，防止首段成功被误认为巡逻完成，或中途改令根本没有发生。
        legs = []
        for i, (sent, target) in enumerate(goals):
            until = goals[i+1][0] if i+1 < len(goals) else math.inf
            state = next(((t, v) for t, v in rows('state') if sent <= t < until and v in (2, 3)), None)
            finish = state[0] if state else until
            pose = next(v for t, v in reversed(rows('lio')) if t <= finish)
            truth = np.asarray(peer_ego(ego, finish)) - origin
            legs.append(dict(goal=target, duration_s=finish-sent, state=state[1] if state else 'preempted',
                             error_m=math.dist(pose[:2], target), truth_error_m=math.dist(truth, target)))
        completed = [tuple(target) for _, target in goals] == scene['goals'] and all(
            leg['state'] == 'preempted' if args.case == 'recall' and i == 0 else
            leg['state'] == 3 and leg['error_m'] < .3 for i, leg in enumerate(legs))
        # 另记场景覆盖。绕远或对车主动让路可能使刺激缺失，不能算作已验证避障。
        encounters = {}
        for name in PEERS:
            traffic = peer(name, drive[:, 4])
            distance = np.linalg.norm(drive[:, :2]-traffic[:, :2], axis=1)
            near = (distance < 1.8) & (np.linalg.norm(traffic[:, 2:], axis=1) > .2)
            encounters[name] = dict(min_m=float(distance.min()), closest_s=float(drive[distance.argmin(), 4]-start),
                                    moving_near=bool(near.any()), moving_near_s=float(np.diff(drive[:, 4])[near[:-1]].sum()))
            if args.case == 'counterflow' and name == 'blue3':
                # 直接用相邻世界坐标的位移核对下方通道的对向交会。
                step = np.diff(drive[:, 4])
                opposed = near[:-1] & (np.diff(drive[:, 0]) > .2*step) & (np.diff(traffic[:, 0]) < -.2*step)
                encounters[name]['opposed_s'] = float(step[opposed].sum())
        covered = True
        if 'delay' in scene:
            covered = encounters['red3']['moving_near']
            trigger, body = rows('trigger')[0]
            vx = math.cos(body[5])*body[2] - math.sin(body[5])*body[3]
            stats.update(trigger_vx_mps=vx, delay_s=start-trigger, patrol_mps=scene.get('speed', .875))
            covered = bool(covered and body[0] < 4.18 and vx > .2 and abs(start-trigger-scene['delay']) <= .05)
            if args.case == 'two_wave':
                covered = (covered and encounters['red2']['moving_near'] and
                           encounters['red3']['closest_s'] < encounters['red2']['closest_s'])
        elif args.case == 'opening':
            covered = encounters['red3']['moving_near']
        elif args.case == 'screen':
            offset = np.linalg.norm(peer('red3', drive[:, 4])[:, :2] - scene['red3'][:2], axis=1)
            encounters['red3']['station_drift_m'] = float(offset.max())
            covered = encounters['red3']['min_m'] < 1.8 and float(offset.max()) <= .12
        elif args.case == 'counterflow':
            covered = encounters['blue3']['opposed_s'] > 0
        elif args.case == 'handoff':
            separation = np.linalg.norm(peer('red3', drive[:, 4])[:, :2] - (np.array(goal)+SPAWN), axis=1)
            released = drive[separation > 1.]
            encounters['red3']['release_s'] = float(released[0, 4]-start) if len(released) else None
            covered = bool(separation[0] < .3 and len(released))
        elif args.case in ('patrol_pair', 'recall'):
            covered = len(legs) == 2
        elif args.case in TUNNELS:
            axis = np.array(scene['axis'])
            relative = drive[:, :2]-origin-scene['center']
            along = relative @ axis
            lateral = abs(relative @ [-axis[1], axis[0]])
            # 用物理反馈和完整真值序列独立检查进洞、出洞与门禁，不允许绕开洞口到达。
            inside = (abs(along) <= .265+.30) & (lateral <= .49)
            def levels(key):
                samples = np.asarray(rows(key))
                last = np.searchsorted(samples[:, 0], drive[:, 4], side='right')-1
                return (last >= 0) & (drive[:, 4]-samples[last, 0] <= .30) & (samples[last, 1] == 1)
            unsafe = inside & ~(levels('fold') & levels('fold_cmd'))
            crossed = bool(along[0] < -.565 and along[-1] > .565 and (inside & (abs(along) < .05)).any()
                           and np.all(lateral[abs(along) <= .565] < .49))
            released = any(t >= end and not val for t, val in rows('fold_cmd'))
            covered = crossed and not unsafe.any() and released and all(leg['truth_error_m'] < .3 for leg in legs)
            stats.update(crossed=crossed, unsafe_samples=int(unsafe.sum()), unfold_cmd=released,
                         inside_peak_mps=float(speed[active][inside].max()) if inside.any() else None)
            if scene['kind'] == 'fault':
                restore = rows('restore')[0][0]
                hold = (commands[:, 0] >= restore-.5) & (commands[:, 0] < restore)
                waited = bool(hold.sum() >= 10 and np.all(commands[hold, 1] < 1e-5)
                              and np.all(along[drive[:, 4] < restore] < -.565)
                              and any(t < restore and v for t, v in rows('fold_cmd')))
                stats['held_without_feedback'] = waited
                covered = covered and waited
            elif scene['kind'] == 'traffic':
                traffic = peer('red3', drive[:, 4])
                near_exit = (along > .265) & (np.linalg.norm(traffic[:, :2]-drive[:, :2], axis=1) < 1.8)
                covered = covered and bool((near_exit & (np.linalg.norm(traffic[:, 2:], axis=1) > .2)).any())
            elif scene['kind'] == 'restart':
                covered = covered and len(legs) == 2 and goals[1][0]-start >= legs[0]['duration_s']+.95
        nav_pass = bool(stats['pass'] and completed and speed[active].max() > .5)
        stats.update(duration=end-start, legs=legs, encounters=encounters, stimulus_covered=covered,
                     start_to_05_s=float(moving[0, 4]-start) if len(moving) else None,
                     nav_pass=nav_pass, path_m=float(np.linalg.norm(np.diff(drive[:, :2], axis=0), axis=1).sum()),
                     slow_s=float(intervals[slow[:-1]].sum()), loaded_s=float(intervals[stalled].sum()),
                     longest_loaded_s=float(longest), long_stops=sum(s >= .1 for s in stops))
        stats['pass'] = nav_pass and covered
    return stats


def peer_ego(ego, t):
    return [np.interp(t, ego[:, 4], ego[:, i]) for i in range(2)]


def run_match(args, folder):
    # 各场独立进程与 ROS 域检查；出错继续下一场，最终退出码反映整个批次。
    cases = {'phases': PHASES, 'match': MATCH, 'original': ORIGINAL, 'tunnels': TUNNELS}[args.case]
    batch = Path(tempfile.mkdtemp(prefix=args.case+'_', dir=folder))
    print(batch, flush=True)
    digest = hashlib.sha256(args.binary.read_bytes()).hexdigest()
    passed = 0
    with (batch/'results.jsonl').open('x') as out:
        for case in cases:
            if hashlib.sha256(args.binary.read_bytes()).hexdigest() != digest:
                raise RuntimeError('NAV binary changed during match suite')
            cmd = [sys.executable, '-B', __file__, case, '--domain', str(args.domain), '--binary', str(args.binary)]
            if args.flat:
                cmd.append('--flat')
            proc = subprocess.run(cmd, text=True, capture_output=True)
            (batch/(case+'.log')).write_text(proc.stdout + proc.stderr)
            work = next((p for p in map(Path, proc.stdout.splitlines())
                         if p.parent == folder and p.name.startswith(case+'_')), None)
            report = log = None
            if work:
                try:
                    if (work/'nav.log').is_file():
                        log = (work/'nav.log').read_text(errors='replace')
                    data = json.loads((work/'report.json').read_text())
                    if isinstance(data, dict) and data.get('case') == case and isinstance(data.get('pass'), bool):
                        report = data
                except (OSError, ValueError) as exc:
                    print(case, exc, file=sys.stderr)
            ok = bool(proc.returncode == 0 and report and report['pass'])
            status = 'pass' if ok else 'run_error'
            if report and proc.returncode == 1 and not report['pass']:
                status = 'timeout' if log and 'navigation task exceeded timeout' in log else (
                    'uncovered' if report.get('nav_pass') else 'nav_failed')
            passed += ok
            print(json.dumps(dict(case=case, directory=str(work) if work else None, rc=proc.returncode, sha256=digest,
                                  status=status, odom_timeouts=log.count('Odom timeout') if log is not None else None,
                                  passed=ok, report=report), allow_nan=False), file=out, flush=True)
            print(case, status, work, flush=True)
    print(f'{passed}/{len(cases)} passed')
    return passed == len(cases)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', choices=[*ORIGINAL, *SCENES, *TUNNELS, 'original', 'match', 'phases', 'tunnels'],
                        help='match: RMUC tasks; phases: 3 speeds x 3 delays')
    parser.add_argument('--domain', required=True, type=int, choices=range(1, 102))
    parser.add_argument('--binary', required=True, type=Path)
    parser.add_argument('--baseline', action='store_true', help='pre-tracker binary only')
    parser.add_argument('--rviz', action='store_true')
    parser.add_argument('--flat', action='store_true', help='use surveyed flat map and low-ground test points')
    args = parser.parse_args()
    if args.flat:
        flat_scenes()
    elif args.case in TUNNELS or args.case == 'tunnels':
        parser.error('tunnel suite requires --flat')
    args.binary = args.binary.resolve(strict=True)
    folder = NAV/'.cache/nav-safety'
    folder.mkdir(parents=True, exist_ok=True)
    if args.case in ('match', 'phases', 'original', 'tunnels'):
        if args.rviz or args.baseline:
            parser.error('batch requires headless current NAV')
        raise SystemExit(0 if run_match(args, folder) else 1)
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
