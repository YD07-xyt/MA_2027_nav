#!/usr/bin/env python3
"""RMUC2027 red1 离线制图、四连通与八邻域无切角距离核查。默认只核对已生成文件。"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage as nd
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
import yaml

MAP = Path(__file__).resolve().parents[1] / 'map'
SOURCE = MAP / 'mujoco_survey/rmuc2027/red1'
FLAT = MAP / 'mujoco_flat/rmuc2027/red1'
HASHES = {
    'global_map.pgm': 'c3466ce35f2810b2049ab91e4b60960f3dfd1bff4f38bb8110f2b1238e30e43d',
    'global_map.terrain.bin': '92ad4caba59d83c1421e14d241da575b5110696c4e837ca5158955ee57c01a18',
    'global_map.yaml': '90d0dc5c12c360ad51af86f7926b32a413eb7b6dc7a6d4503907971c0d857d38',
    'tunnel_regions.yaml': '5bc3748e44abddc0074f3c3fa2bb4d760a66d778d70ad971d82754589821700f',
}
POINTS = dict(home=(0., 0.), P1=(2.18, .50), P2=(1.80, -.50), P3=(8., 3.55), P4=(5.30, .45),
              opening=(2.65, .50), supply=(-1.11, -7.50), flank=(1.20, -4.05), screen=(4.90, -3.45),
              handoff=(1.25, -3.60), cross=(3.9, .15), brake=(5., .15))
ORIGINAL = dict(P1=(2.18, 3.2), P2=(2.15, -.73), P4=(10.6, 1.), opening=(2.65, 4.36))
# 沿限高区短轴的入口/出口距离，单位 m。T0 东坡和 T2 西坡延伸到离中心约 1.6 m。
EXTENTS = [(1.45, 1.95), (1.35, 1.45), (1.95, 1.45), (1.45, 1.35), (1.8, 1.8), (1.8, 1.8)]


def routes(distance, points, resolution, forbidden):
    safe = distance >= .30
    labels, count = nd.label(safe)
    ids = np.arange(safe.size).reshape(safe.shape)
    edges = []
    for dx, dy in [(0, 1), (1, 0), (1, 1), (1, -1)]:
        ok = safe & np.roll(safe, -dx, 0) & np.roll(safe, -dy, 1) & np.roll(safe, (-dx, -dy), (0, 1))
        edges.append((ids[ok], np.roll(ids, (-dx, -dy), (0, 1))[ok], np.full(ok.sum(), np.hypot(dx, dy))))
    src, dst, weight = map(np.concatenate, zip(*edges))
    graph = csr_matrix((weight, (src, dst)), shape=(safe.size, safe.size))
    starts = [ids[q] for q in points.values()]
    lengths, prev = dijkstra(graph, directed=False, indices=starts, return_predecessors=True)
    matrix = {}
    for i, name in enumerate(points):
        matrix[name] = {}
        for other, end in zip(points, starts):
            if not np.isfinite(lengths[i, end]):
                matrix[name][other] = None
                continue
            path = [end]
            while path[-1] != starts[i]:
                path.append(prev[i, path[-1]])
            if forbidden.flat[path].any() or not labels[points[name]] or labels[points[name]] != labels[points[other]]:
                raise ValueError(f'invalid path: {name} -> {other}')
            matrix[name][other] = dict(m=round(lengths[i, end]*resolution, 4),
                                       min_m=round(distance.flat[path].min(), 4))
    return matrix, labels, count


def main(write):
    data = {key: (SOURCE/key).read_bytes() for key in HASHES}
    if {k: hashlib.sha256(v).hexdigest() for k, v in data.items()} != HASHES:
        raise ValueError('survey changed: review ramp boundaries before generating')
    cfg = yaml.safe_load(data['global_map.yaml'])
    origin, res = np.array(cfg['origin'][:2]), cfg['resolution']
    raw = np.array(Image.open(SOURCE/'global_map.pgm'))[::-1]
    z = np.frombuffer(data['global_map.terrain.bin'], '<f4', raw.size, 48).reshape(raw.shape)
    x, y = (np.indices(raw.shape)+.5)*res + origin[:, None, None]
    index = lambda pt: tuple(np.floor((np.array(pt)-origin)/res).astype(int))
    free = raw == 254
    if not np.isfinite(z[free]).all():
        raise ValueError('missing ground')
    relief = nd.maximum_filter(np.where(free, z, -np.inf), 7) - nd.minimum_filter(np.where(free, z, np.inf), 7)
    exempt = np.zeros_like(free)
    tunnels = []
    for region, (a, b) in zip(yaml.safe_load(data['tunnel_regions.yaml'])['regions'], EXTENTS, strict=True):
        pts = np.array(region['points'])[:, :2]
        center = pts.mean(0)
        axis = np.ptp(pts, axis=0).argmin()
        offset = (x-center[0], y-center[1])
        exempt |= (offset[axis] >= -a) & (offset[axis] <= b) & (abs(offset[1-axis]) <= .49)
        tunnels.append((center, np.eye(2)[axis], a, b))
    forbidden = free & (relief > .04) & ~exempt
    flat = raw.copy()
    flat[forbidden] = 0
    distance = lambda image: nd.distance_transform_edt(np.pad(image == 254, 1))[1:-1, 1:-1]*res
    edt = distance(flat)
    points = POINTS | {'old_'+k: v for k, v in ORIGINAL.items()}
    cells = {k: index(v) for k, v in points.items()}
    matrix, labels, count = routes(edt, cells, res, forbidden)
    before, _, _ = routes(distance(raw), cells, res, np.zeros_like(free))
    for k, row in matrix.items():
        for j, path in row.items():
            if path and k != j:
                path['ratio'] = round(path['m']/before[k][j]['m'], 4)
            elif path is None and k in POINTS and j in POINTS:
                raise ValueError(f'disconnected: {k} -> {j}')
    home = labels[cells['home']]
    report = dict(changed=int(forbidden.sum()), components=count, points={}, tunnels=[], matrix=matrix)
    for k, (u, v) in points.items():
        result = dict(xy=[u, v], center_m=float(edt[cells[k]]), connected=bool(labels[cells[k]] == home))
        for r in [.3, .4]:
            disk = np.hypot(x-u, y-v) <= r
            result[str(r)] = dict(cells=int(disk.sum()), min_m=float(edt[disk].min()),
                                  outside=int(np.count_nonzero(labels[disk] != home)))
            if k in POINTS and (result[str(r)]['outside'] or result['center_m'] < .5):
                raise ValueError((k, result))
        report['points'][k] = result
    for center, axis, a, b in tunnels:
        ends = [center-a*axis, center+b*axis]
        line = [index(p) for p in np.linspace(*ends, 200)]
        if any(labels[q] != home or forbidden[q] for q in line):
            raise ValueError(f'tunnel blocked: {center}')
        report['tunnels'].append(dict(ends=np.round(ends, 5).tolist(), center=center.tolist(),
                                      min_m=float(min(edt[q] for q in line))))
    for pt in [(1.85, 1.84), (2.17, 1.65), (5.8, 3.47), (6.05, 3.60)]:
        if edt[index(pt)] >= .2:
            raise ValueError(f'old stall reachable: {pt}')
    data['global_map.pgm'] = b'P5\n304 564\n255\n' + flat[::-1].tobytes()
    report['pgm_sha256'] = hashlib.sha256(data['global_map.pgm']).hexdigest()
    data['audit.json'] = (json.dumps(report, indent=2)+'\n').encode()
    if write:
        FLAT.mkdir(parents=True, exist_ok=True)
        for name, content in data.items():
            (FLAT/name).write_bytes(content)
        rgb = np.zeros((*raw.shape, 3), np.uint8)
        rgb[:] = [22, 40, 59]
        rgb[free] = [230, 236, 235]
        rgb[forbidden] = [238, 94, 55]
        rgb[free & exempt] = [61, 191, 169]
        for name in ['terrain_mask', 'overview']:
            if name == 'overview':
                rgb[free & ~forbidden & (labels != home)] = [154, 161, 176]
            img = Image.fromarray(rgb.transpose(1, 0, 2)[::-1]).resize((1692, 912), 0)
            draw = ImageDraw.Draw(img)
            for k, pt in (points | {f'T{i}': t[0] for i, t in enumerate(tunnels)}).items():
                i, j = index(pt)
                u, v = 3*i+1, 3*(raw.shape[1]-1-j)+1
                color = '#983069' if k.startswith('old_') else '#003b8f'
                draw.ellipse((u-4, v-4, u+4, v+4), fill=color)
                draw.text((u+4, v-14), k, fill=color, stroke_width=1, stroke_fill='white')
            img.save(FLAT/(name+'.png'))
    for name, content in data.items():
        if (FLAT/name).read_bytes() != content:
            raise ValueError('unexpected flat map file: '+name)
    print(report['pgm_sha256'], report['changed'], count, 'components;', len(POINTS)**2, 'routes; 12 tunnel directions')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write', action='store_true')
    main(parser.parse_args().write)
