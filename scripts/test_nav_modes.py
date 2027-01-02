#!/usr/bin/env python3
"""域 104：真实 red1 导出图 + 合成里程计与点云，隔离验证 ma_nav 地图模式。"""

import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_srvs.srv import Trigger
import yaml

ROOT = Path(__file__).resolve().parents[1]
SOURCE = Path('/home/xyt/MA_2027_Sentry/map/mujoco/rmuc2027/red1')
BINARY = ROOT / 'build/nav-ros-p012/ma_nav'


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def read_map(directory):
    meta = yaml.safe_load((directory / 'global_map.yaml').read_text())
    magic, size, maximum, pixels = (directory / 'global_map.pgm').read_bytes().split(b'\n', 3)
    ny, nx = map(int, size.split())
    require(magic == b'P5' and maximum == b'255' and len(pixels) == nx * ny, 'invalid PGM')
    require(meta['image'] == 'global_map.pgm' and meta['resolution'] == 0.05, 'invalid map metadata')
    require((directory / 'global_map.terrain.bin').stat().st_size > 0, 'empty terrain')
    return nx, ny, meta['origin'][:2], pixels


def fixture(work, mode):
    planner = yaml.safe_load((ROOT / 'config/planner_sim.yaml').read_text())
    real = yaml.safe_load((ROOT / 'config/planner.yaml').read_text())
    require(real['map']['mapping_model'] is True and planner['map']['mapping_model'] is False,
            'unexpected real/sim map defaults')
    grid = yaml.safe_load((ROOT / 'config/map_sim.yaml').read_text())
    grid['rog_map']['grid_map'].update(x_right=28.0, y_left=12.0)
    grid['rog_map']['perception']['robot']['footprint_ground_offset'] = 0.095
    (work / 'map.yaml').write_text(yaml.safe_dump(grid))
    planner['map']['mapping_model'] = mode == 'mapping'
    planner['logger'] = dict(enable=False, dir=str(work))
    ros = planner['ros2']
    require((ros['frame_id'], ros['odom_topic_name'], ros['map_odom_topic_name'], ros['map_topic_name'])
            == ('map', '/localization/body_odometry', '', '/localization/lio_world_cloud'),
            'unexpected Z-Localization simulation inputs')
    # 该夹具专测独立建图位姿缺失和恢复，显式启用第二路；仿真默认共享车体位姿。
    ros['map_odom_topic_name'] = '/mapping_odom'
    prefix = f'/modes_{os.getpid()}_{mode}'
    for key in ros:
        if key.endswith(('_topic_name', '_srv_topic')) or key == 'cmd_vel_name':
            ros[key] = prefix + ros[key]
    source = work / 'absent' if mode == 'missing' else SOURCE
    ros.update(map_params_path=str(work / 'map.yaml'), global_map_path=str(source / 'global_map.pgm'),
               save_global_map_path=str(work / 'saved'), tunnel_regions_path=str(work / 'tunnels.yaml'),
               map_odom_imu_in_base=[0.0] * 6)
    (work / 'planner.yaml').write_text(yaml.safe_dump(planner))
    return ros, prefix


def exercise(node, proc, work, mode, ros, prefix):
    clock = node.create_publisher(Clock, prefix + '/clock', 10)
    base = node.create_publisher(Odometry, ros['odom_topic_name'], 10)
    imu = node.create_publisher(Odometry, ros['map_odom_topic_name'], 10)
    cloud = node.create_publisher(PointCloud2, ros['map_topic_name'], 10)
    goal = node.create_publisher(PoseStamped, ros['target_topic_name'], 10)
    save = node.create_client(Trigger, ros['save_map_srv_topic'])
    grids = []
    node.create_subscription(OccupancyGrid, prefix + '/grid', grids.append, 10)
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    odom.pose.pose.position.z = 0.095
    target = PoseStamped()
    target.pose.orientation.w = 1.0
    target.pose.position.x = 100.0
    fields = [PointField(name=c, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, c in enumerate(('x', 'y', 'z', 'intensity'))]
    data = b''.join(struct.pack('<ffff', x/20 + 0.025, y/20 + 0.025, 0.0, 1.0)
                    for x in range(15, 55) for y in range(-12, 12))
    scan = PointCloud2(height=1, width=len(data)//16, fields=fields, point_step=16,
                       row_step=len(data), data=data, is_dense=True)
    for msg in (odom, scan, target):
        msg.header.frame_id = ros['frame_id']

    start = monotonic()

    def pump(seconds, sensors=False, mapping_pose=False, until=None):
        end = monotonic() + seconds
        while monotonic() < end:
            require(proc.poll() is None, f'early exit {proc.returncode}')
            stamp = rclpy.time.Time(seconds=10 + monotonic() - start).to_msg()
            clock.publish(Clock(clock=stamp))
            if sensors:
                odom.header.stamp = scan.header.stamp = stamp
                base.publish(odom)
                if mapping_pose:
                    odom.header.frame_id = 'wrong' if mapping_pose == 'wrong' else ros['frame_id']
                    imu.publish(odom)
                    odom.header.frame_id = ros['frame_id']
                cloud.publish(scan)
            tick = monotonic() + 0.04
            while monotonic() < tick:
                rclpy.spin_once(node, timeout_sec=0.005)
                if until and until():
                    return
        require(until is None, f'{mode}: timeout waiting for ROS response')

    pump(8, until=lambda: save.service_is_ready() and node.count_publishers(prefix + '/grid') == 1
         and all(p.get_subscription_count() for p in (clock, base, imu, cloud, goal)))
    if mode == 'navigation':
        pump(3, until=lambda: bool(grids))
        nx, ny, origin, pixels = read_map(SOURCE)
        grid = grids[0]
        pos = grid.info.origin.position
        require((grid.info.width, grid.info.height) == (nx, ny) and [pos.x, pos.y] == origin
                and abs(grid.info.resolution - 0.05) < 1e-7 and grid.header.frame_id == 'map',
                'static geometry mismatch')
        # NAV PGM 的行沿 -X、列沿 +Y；ROS 栅格的 X 下标连续。
        occupied = {(nx - 1 - i//ny) + (i % ny)*nx for i, px in enumerate(pixels) if px == 0}
        require(occupied and occupied == {i for i, v in enumerate(grid.data) if v == 100},
                'static occupied cells differ from PGM')
        print(f'navigation: {nx}x{ny}, origin={origin}, occupied={len(occupied)} before sensors')
    else:
        pump(0.6, sensors=True)
        require(not grids, 'grid published without mapping odom or static map')
        pump(0.4, sensors=True, mapping_pose='wrong')
        require(not grids, 'grid published with wrong mapping frame')
        target.header.stamp = scan.header.stamp
        goal.publish(target)
        pump(0.2)
    pump(1.0, sensors=True, mapping_pose=True)
    require(bool(grids) == (mode != 'missing'), f'{mode}: unexpected grid readiness')
    target.header.stamp = scan.header.stamp
    goal.publish(target)
    pump(0.4)
    if mode != 'missing':
        future = save.call_async(Trigger.Request())
        pump(5, until=future.done)
        result = future.result()
        require(result.success, result.message)
        nx, ny, origin, pixels = read_map(work / 'saved')
        if mode == 'navigation':
            require((nx, ny, origin) == read_map(SOURCE)[:3], 'navigation geometry changed after scans')
        else:
            x, y = (int((v - o)/0.05) for v, o in zip((0.025, 0.025), origin))
            require(0 <= x < nx and 0 <= y < ny and pixels[(nx-1-x)*ny+y] == 254,
                    'robot footprint not free in saved map')
        print(f'{mode}: saved {nx}x{ny}, origin={origin}, free={pixels.count(254)}')


def run(work, mode):
    work.mkdir()
    ros, prefix = fixture(work, mode)
    node = rclpy.create_node('test_' + mode)
    args = [BINARY, '--ros-args', '-p', f'planner_params_path:={work}/planner.yaml',
            '-p', 'use_sim_time:=true', '-r', f'/clock:={prefix}/clock',
            '-r', f'/ma_nav/grid_map_occ:={prefix}/grid']
    log = work / 'nav.log'
    try:
        with log.open('w') as output, subprocess.Popen(
            args, cwd=work, stdout=output, stderr=subprocess.STDOUT, start_new_session=True
        ) as proc:
            try:
                exercise(node, proc, work, mode, ros, prefix)
            finally:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    raise
            require(proc.returncode == 0, f'ma_nav exit {proc.returncode}')
        text = log.read_text(errors='replace')
        expected = {'navigation': 'outside loaded navigation map bounds',
                    'mapping': 'outside mapping max_map_size', 'missing': 'map no init'}
        require(expected[mode] in text, f'missing rejection: {expected[mode]}')
        if mode == 'missing':
            require('Static global map not loaded' in text, 'missing static map not diagnosed')
            require(text.count('map no init') >= 2, 'goal not rejected before and after scans')
        if mode == 'mapping':
            require(0 <= text.find('map no init') < text.find(expected[mode]), 'premature mapping readiness')
        print(f'PASS {mode}: {expected[mode]}, exit 0')
    except Exception:
        print(log.read_text(errors='replace')[-3000:])
        raise
    finally:
        node.destroy_node()


def main():
    cache = ROOT / '.cache'
    require(not cache.is_symlink(), 'refusing symlink cache')
    cache.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=cache, prefix='modes_') as tmp:
        os.environ.update(ROS_DOMAIN_ID='104', ROS_LOCALHOST_ONLY='1', ROS_HOME=tmp,
                          ROS_LOG_DIR=tmp, TMPDIR=tmp)
        rclpy.init(args=[])
        try:
            for mode in ('navigation', 'missing', 'mapping'):
                run(Path(tmp) / mode, mode)
        finally:
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
