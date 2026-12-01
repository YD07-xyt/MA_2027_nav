#!/usr/bin/env python3
"""2.5D 地图数据模型与无损 I/O（.pgm + .yaml + .terrain.bin）。

与 C++ 侧 src/map/src/core/{map_io.cpp,static_terrain_prior.cpp} 及 grid_geometry.hpp 严格对齐：
- 内部数组统一采用图像坐标 (row, col)，形状为 (nx, ny)：
    ix = nx - 1 - row, iy = col
    world_x = (ix + 0.5) * resolution + origin_x
    world_y = (iy + 0.5) * resolution + origin_y
- .terrain.bin 文件头 48 字节小端序：<4sIiidddQ（MATP, version=1, nx, ny, res, ox, oy, reserved=0）
- 紧跟 ground_z (float32, NaN=无地面) 与 overhang_min_z (float32, +inf=无悬空)，按 ix * ny + iy 排列。
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import os
from pathlib import Path
import shutil
import struct
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np
from PIL import Image, ImageDraw
import yaml

try:
    from scipy import ndimage as _ndimage
except ImportError:
    _ndimage = None

TERRAIN_MAGIC = b"MATP"
TERRAIN_VERSION = 1
TERRAIN_HEADER_FMT = "<4sIiidddQ"
TERRAIN_HEADER_SIZE = struct.calcsize(TERRAIN_HEADER_FMT)
assert TERRAIN_HEADER_SIZE == 48

PGM_OCCUPIED = 0
PGM_UNKNOWN = 205
PGM_FREE = 254

CELL_OCCUPIED = 0
CELL_UNKNOWN = 1
CELL_FREE = 2


def companion_terrain_path(path: Path) -> Path:
    """推导同 stem 的伴随 .terrain.bin 路径（与 StaticTerrainPrior::companionPath 对齐）。"""
    s = str(path)
    if s.endswith(".terrain.bin"):
        return path
    for suffix in (".pgm", ".yaml", ".yml"):
        if s.endswith(suffix):
            return Path(s[: -len(suffix)] + ".terrain.bin")
    return Path(s + ".terrain.bin")


def resolve_map_triplet(input_path: Path) -> Tuple[Path, Path, Path]:
    """根据用户传入的 .pgm / .yaml / .yml / .terrain.bin 推导三件套路径 (pgm, yaml, terrain)。"""
    p = input_path.expanduser().resolve()
    s = str(p)
    if s.endswith(".terrain.bin"):
        stem = s[: -len(".terrain.bin")]
        yaml_path = Path(stem + ".yaml")
        if not yaml_path.exists() and Path(stem + ".yml").exists():
            yaml_path = Path(stem + ".yml")
        pgm_path = Path(stem + ".pgm")
        terrain_path = p
    elif s.endswith(".yaml") or s.endswith(".yml"):
        yaml_path = p
        stem = s[: s.rfind(".")]
        pgm_path = Path(stem + ".pgm")
        terrain_path = Path(stem + ".terrain.bin")
    elif s.endswith(".pgm"):
        pgm_path = p
        stem = s[: -len(".pgm")]
        yaml_path = Path(stem + ".yaml")
        if not yaml_path.exists() and Path(stem + ".yml").exists():
            yaml_path = Path(stem + ".yml")
        terrain_path = Path(stem + ".terrain.bin")
    else:
        raise ValueError(f"不支持的地图文件扩展名: {p.name}（请打开 .pgm / .yaml / .terrain.bin）")

    # 如果 yaml 中 image 字段显式指向特定 pgm，按 map_io.cpp 规则解析
    if yaml_path.exists():
        meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
        image_field = meta.get("image")
        if isinstance(image_field, str) and image_field:
            img_p = Path(image_field)
            if not img_p.is_absolute():
                img_p = (yaml_path.parent / img_p).resolve()
            if img_p.exists():
                pgm_path = img_p
                cand_t = companion_terrain_path(pgm_path)
                if cand_t.exists():
                    terrain_path = cand_t
    return pgm_path, yaml_path, terrain_path


def _read_pgm_p5(path: Path) -> np.ndarray:
    """严格读取 P5 二进制 PGM，返回 (h, w) uint8 数组（与 map_io.cpp 一致）。"""
    raw = path.read_bytes()
    n = len(raw)
    idx = 0

    def next_token() -> bytes:
        nonlocal idx
        while idx < n:
            b = raw[idx]
            if b == ord("#"):
                while idx < n and raw[idx] != ord("\n"):
                    idx += 1
            elif b in (9, 10, 11, 12, 13, 32):
                idx += 1
            else:
                break
        start = idx
        while idx < n and raw[idx] not in (9, 10, 11, 12, 13, 32, ord("#")):
            idx += 1
        return raw[start:idx]

    magic = next_token()
    if magic != b"P5":
        raise ValueError(f"仅支持 P5 二进制 PGM，实际为 {magic!r}: {path}")
    w = int(next_token())
    h = int(next_token())
    maxval = int(next_token())
    if maxval != 255 or w <= 0 or h <= 0:
        raise ValueError(f"非法 PGM 头: w={w}, h={h}, maxval={maxval}")

    # 消耗 maxval 后的单个空白分隔符（兼容 CRLF）
    if idx < n and raw[idx] == ord("\r") and idx + 1 < n and raw[idx + 1] == ord("\n"):
        idx += 2
    elif idx < n:
        idx += 1

    expected = w * h
    payload = raw[idx:]
    if len(payload) < expected:
        raise ValueError(f"PGM 像素数据截断: 期望 {expected} 字节，实际 {len(payload)} 字节")
    return np.frombuffer(payload[:expected], dtype=np.uint8).reshape((h, w)).copy()


def _write_bytes_atomic(dst: Path, data: bytes, make_backup: bool = False) -> None:
    """原子写文件（.tmp + fsync + os.replace）；首次保存可生成 .bak 备份。"""
    dst.parent.mkdir(parents=True, exist_ok=True)
    if make_backup and dst.exists():
        bak = Path(str(dst) + ".bak")
        if not bak.exists():
            shutil.copy2(dst, bak)
    tmp = Path(str(dst) + ".tmp")
    try:
        with open(tmp, "wb") as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, dst)
    except Exception:
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError:
                pass
        raise


@dataclass
class ConsistencyReport:
    """三层一致性体检结果（布尔掩码，形状均为 (nx, ny)）。"""

    free_missing_ground: np.ndarray
    inverted_overhang: np.ndarray
    low_clearance: np.ndarray
    occupied_with_overhang: np.ndarray

    @property
    def total_issues(self) -> int:
        return int(
            self.free_missing_ground.sum()
            + self.inverted_overhang.sum()
            + self.low_clearance.sum()
            + self.occupied_with_overhang.sum()
        )

    def summary_text(self, min_clearance_m: float) -> str:
        return (
            f"FREE 缺地面高度: {int(self.free_missing_ground.sum())} 格\n"
            f"悬空 <= 地面 (倒挂异常): {int(self.inverted_overhang.sum())} 格\n"
            f"净空 < {min_clearance_m:.2f} m (低矮告警): {int(self.low_clearance.sum())} 格\n"
            f"OCCUPIED 残余悬空: {int(self.occupied_with_overhang.sum())} 格"
        )


@dataclass
class MapBundle:
    """三层 2.5D 地图内存工作区（统一为显示坐标系 row=0..nx-1, col=0..ny-1）。"""

    pgm_path: Path
    yaml_path: Path
    terrain_path: Path
    nx: int
    ny: int
    resolution: float
    origin_x: float
    origin_y: float
    negate: int = 0
    occupied_thresh: float = 0.65
    free_thresh: float = 0.196
    pgm: np.ndarray = field(default_factory=lambda: np.empty((0, 0), dtype=np.uint8))
    ground_z: np.ndarray = field(default_factory=lambda: np.empty((0, 0), dtype=np.float32))
    overhang_min_z: np.ndarray = field(default_factory=lambda: np.empty((0, 0), dtype=np.float32))
    has_terrain_file: bool = False
    dirty: bool = False

    @classmethod
    def load(cls, input_path: Path | str) -> "MapBundle":
        pgm_path, yaml_path, terrain_path = resolve_map_triplet(Path(input_path))
        if not pgm_path.exists():
            raise FileNotFoundError(f"未找到 PGM 文件: {pgm_path}")
        if not yaml_path.exists():
            raise FileNotFoundError(f"未找到 YAML 文件: {yaml_path}")

        meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
        if not isinstance(meta, dict):
            raise ValueError(f"无效的 YAML 地图配置: {yaml_path}")
        resolution = float(meta["resolution"])
        origin = meta["origin"]
        if not isinstance(origin, list) or len(origin) < 2:
            raise ValueError(f"YAML origin 字段非法: {origin}")
        origin_x = float(origin[0])
        origin_y = float(origin[1])
        negate = int(meta.get("negate", 0))
        occupied_thresh = float(meta.get("occupied_thresh", 0.65))
        free_thresh = float(meta.get("free_thresh", 0.196))

        pgm = _read_pgm_p5(pgm_path)
        nx, ny = int(pgm.shape[0]), int(pgm.shape[1])

        ground_z = np.full((nx, ny), np.nan, dtype=np.float32)
        overhang_min_z = np.full((nx, ny), np.inf, dtype=np.float32)
        has_terrain = False

        if terrain_path.exists():
            raw = terrain_path.read_bytes()
            if len(raw) < TERRAIN_HEADER_SIZE:
                raise ValueError(f".terrain.bin 文件过小: {terrain_path}")
            magic, version, t_nx, t_ny, t_res, t_ox, t_oy, _reserved = struct.unpack_from(TERRAIN_HEADER_FMT, raw, 0)
            if magic != TERRAIN_MAGIC:
                raise ValueError(f".terrain.bin 魔数错误: {magic!r}")
            if version != TERRAIN_VERSION:
                raise ValueError(f"不支持的 .terrain.bin 版本: {version}")
            if (
                t_nx != nx
                or t_ny != ny
                or abs(t_res - resolution) > 1e-6
                or abs(t_ox - origin_x) > 1e-4
                or abs(t_oy - origin_y) > 1e-4
            ):
                raise ValueError(
                    f".terrain.bin 几何与 PGM/YAML 不匹配: "
                    f"terrain=({t_nx}x{t_ny}, res={t_res}, origin=({t_ox},{t_oy})) vs "
                    f"pgm=({nx}x{ny}, res={resolution}, origin=({origin_x},{origin_y}))"
                )
            cell_count = nx * ny
            expected_size = TERRAIN_HEADER_SIZE + 2 * cell_count * 4
            if len(raw) != expected_size:
                raise ValueError(f".terrain.bin 字节数异常: 期望 {expected_size}, 实际 {len(raw)}")

            gz_grid = np.frombuffer(raw, dtype="<f4", count=cell_count, offset=TERRAIN_HEADER_SIZE).reshape((nx, ny))
            oh_grid = np.frombuffer(
                raw, dtype="<f4", count=cell_count, offset=TERRAIN_HEADER_SIZE + cell_count * 4
            ).reshape((nx, ny))
            # ix -> row 翻转（pgm_row = nx - 1 - ix）
            ground_z = np.ascontiguousarray(gz_grid[::-1, :], dtype=np.float32)
            overhang_min_z = np.ascontiguousarray(oh_grid[::-1, :], dtype=np.float32)
            # 保留文件中的精确原点值（避免浮点微小差异）
            origin_x = t_ox
            origin_y = t_oy
            resolution = t_res
            has_terrain = True

        return cls(
            pgm_path=pgm_path,
            yaml_path=yaml_path,
            terrain_path=terrain_path,
            nx=nx,
            ny=ny,
            resolution=resolution,
            origin_x=origin_x,
            origin_y=origin_y,
            negate=negate,
            occupied_thresh=occupied_thresh,
            free_thresh=free_thresh,
            pgm=pgm,
            ground_z=ground_z,
            overhang_min_z=overhang_min_z,
            has_terrain_file=has_terrain,
            dirty=False,
        )

    def encode_pgm_bytes(self) -> bytes:
        header = f"P5\n{self.ny} {self.nx}\n255\n".encode("ascii")
        return header + np.ascontiguousarray(self.pgm, dtype=np.uint8).tobytes()

    def encode_terrain_bytes(self) -> bytes:
        header = struct.pack(
            TERRAIN_HEADER_FMT,
            TERRAIN_MAGIC,
            TERRAIN_VERSION,
            self.nx,
            self.ny,
            self.resolution,
            self.origin_x,
            self.origin_y,
            0,
        )
        gz_grid = np.ascontiguousarray(self.ground_z[::-1, :], dtype="<f4")
        oh_grid = np.ascontiguousarray(self.overhang_min_z[::-1, :], dtype="<f4")
        return header + gz_grid.tobytes() + oh_grid.tobytes()

    def encode_yaml_text(self, pgm_filename: str) -> str:
        return (
            f"image: {pgm_filename}\n"
            f"resolution: {self.resolution:.12g}\n"
            f"origin: [{self.origin_x:.12g}, {self.origin_y:.12g}, 0.0]\n"
            f"negate: {self.negate}\n"
            f"occupied_thresh: {self.occupied_thresh:.12g}\n"
            f"free_thresh: {self.free_thresh:.12g}\n"
            f"mode: trinary\n"
        )

    def save(
        self,
        target_stem_path: Optional[Path | str] = None,
        make_backup: bool = True,
        write_yaml: bool = False,
    ) -> Tuple[Path, Path]:
        """原子写回 .pgm 与 .terrain.bin；若指定另存路径则同步写出 .yaml。"""
        if target_stem_path is not None:
            pgm_dst, yaml_dst, terrain_dst = resolve_map_triplet(Path(target_stem_path))
            write_yaml = True
        else:
            pgm_dst, yaml_dst, terrain_dst = self.pgm_path, self.yaml_path, self.terrain_path

        _write_bytes_atomic(pgm_dst, self.encode_pgm_bytes(), make_backup=make_backup)
        _write_bytes_atomic(terrain_dst, self.encode_terrain_bytes(), make_backup=make_backup)
        if write_yaml or not yaml_dst.exists():
            _write_bytes_atomic(
                yaml_dst, self.encode_yaml_text(pgm_dst.name).encode("utf-8"), make_backup=make_backup
            )

        self.pgm_path = pgm_dst
        self.yaml_path = yaml_dst
        self.terrain_path = terrain_dst
        self.has_terrain_file = True
        self.dirty = False
        return pgm_dst, terrain_dst

    # ---------- 坐标换算 ----------

    def row_col_to_grid(self, row: int, col: int) -> Tuple[int, int]:
        return (self.nx - 1 - row), col

    def grid_to_row_col(self, ix: int, iy: int) -> Tuple[int, int]:
        return (self.nx - 1 - ix), iy

    def row_col_to_world(self, row: int, col: int) -> Tuple[float, float]:
        ix, iy = self.row_col_to_grid(row, col)
        wx = (ix + 0.5) * self.resolution + self.origin_x
        wy = (iy + 0.5) * self.resolution + self.origin_y
        return wx, wy

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.nx and 0 <= col < self.ny

    # ---------- 分类与诊断 ----------

    def cell_states(self) -> np.ndarray:
        """按 map_io.cpp 阈值规则将 PGM 像素分类为 CELL_OCCUPIED / CELL_UNKNOWN / CELL_FREE。"""
        px = self.pgm.astype(np.float64)
        occ_prob = (px / 255.0) if self.negate != 0 else ((255.0 - px) / 255.0)
        states = np.full(self.pgm.shape, CELL_UNKNOWN, dtype=np.uint8)
        states[occ_prob > self.occupied_thresh] = CELL_OCCUPIED
        states[occ_prob < self.free_thresh] = CELL_FREE
        return states

    def cell_state_at(self, row: int, col: int) -> int:
        """O(1) 单像素占据分类（避免悬停探针高频整图分配）。"""
        px = float(self.pgm[row, col])
        occ_prob = (px / 255.0) if self.negate != 0 else ((255.0 - px) / 255.0)
        if occ_prob > self.occupied_thresh:
            return CELL_OCCUPIED
        if occ_prob < self.free_thresh:
            return CELL_FREE
        return CELL_UNKNOWN

    def check_consistency(self, min_clearance_m: float = 0.24) -> ConsistencyReport:
        states = self.cell_states()
        gz_ok = np.isfinite(self.ground_z)
        oh_ok = np.isfinite(self.overhang_min_z)

        free_missing_ground = (states == CELL_FREE) & (~gz_ok)
        both_ok = gz_ok & oh_ok
        clearance = np.where(both_ok, self.overhang_min_z - self.ground_z, np.inf)
        inverted_overhang = both_ok & (clearance <= 0.0)
        low_clearance = both_ok & (clearance > 0.0) & (clearance < min_clearance_m)
        occupied_with_overhang = (states == CELL_OCCUPIED) & oh_ok

        return ConsistencyReport(
            free_missing_ground=free_missing_ground,
            inverted_overhang=inverted_overhang,
            low_clearance=low_clearance,
            occupied_with_overhang=occupied_with_overhang,
        )

    def ground_range(self) -> Tuple[float, float]:
        valid = self.ground_z[np.isfinite(self.ground_z)]
        if valid.size == 0:
            return -0.5, 1.0
        lo, hi = float(valid.min()), float(valid.max())
        if hi - lo < 1e-4:
            return lo - 0.1, hi + 0.1
        return lo, hi

    def overhang_range(self) -> Tuple[float, float]:
        valid = self.overhang_min_z[np.isfinite(self.overhang_min_z)]
        if valid.size == 0:
            return 0.0, 2.0
        lo, hi = float(valid.min()), float(valid.max())
        if hi - lo < 1e-4:
            return lo - 0.1, hi + 0.1
        return lo, hi

    # ---------- 快照（撤销/重做） ----------

    def snapshot(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        return self.pgm.copy(), self.ground_z.copy(), self.overhang_min_z.copy()

    def restore(self, snap: Tuple[np.ndarray, np.ndarray, np.ndarray]) -> None:
        self.pgm = snap[0].copy()
        self.ground_z = snap[1].copy()
        self.overhang_min_z = snap[2].copy()
        self.dirty = True


class UndoStack:
    """固定容量撤销/重做栈。"""

    def __init__(self, max_steps: int = 50):
        self.max_steps = max(1, int(max_steps))
        self._undo: deque[Tuple[np.ndarray, np.ndarray, np.ndarray]] = deque(maxlen=self.max_steps)
        self._redo: List[Tuple[np.ndarray, np.ndarray, np.ndarray]] = []

    def clear(self) -> None:
        self._undo.clear()
        self._redo.clear()

    def push(self, snap: Tuple[np.ndarray, np.ndarray, np.ndarray]) -> None:
        self._undo.append(snap)
        self._redo.clear()

    def can_undo(self) -> bool:
        return len(self._undo) > 0

    def can_redo(self) -> bool:
        return len(self._redo) > 0

    def undo(self, bundle: MapBundle) -> bool:
        if not self._undo:
            return False
        self._redo.append(bundle.snapshot())
        bundle.restore(self._undo.pop())
        return True

    def redo(self, bundle: MapBundle) -> bool:
        if not self._redo:
            return False
        self._undo.append(bundle.snapshot())
        bundle.restore(self._redo.pop())
        return True


# ==================== 硬边几何掩码生成 ====================


def bresenham_line(r0: int, c0: int, r1: int, c1: int) -> List[Tuple[int, int]]:
    """整数 Bresenham 线段（防高速拖拽断笔）。"""
    pts: List[Tuple[int, int]] = []
    dr = abs(r1 - r0)
    dc = abs(c1 - c0)
    sr = 1 if r0 < r1 else -1
    sc = 1 if c0 < c1 else -1
    err = dr - dc
    r, c = r0, c0
    while True:
        pts.append((r, c))
        if r == r1 and c == c1:
            break
        e2 = 2 * err
        if e2 > -dc:
            err -= dc
            r += sr
        if e2 < dr:
            err += dr
            c += sc
    return pts


def brush_mask(
    shape: Tuple[int, int],
    centers: Sequence[Tuple[int, int]],
    radius: int,
    square: bool = False,
) -> np.ndarray:
    """生成硬边画笔掩码（0 抗锯齿）。radius=0 表示单像素。"""
    h, w = shape
    mask = np.zeros((h, w), dtype=bool)
    rad = max(0, int(radius))
    if rad == 0:
        for r, c in centers:
            if 0 <= r < h and 0 <= c < w:
                mask[r, c] = True
        return mask

    yy, xx = np.ogrid[-rad : rad + 1, -rad : rad + 1]
    stamp = np.ones((2 * rad + 1, 2 * rad + 1), dtype=bool) if square else (yy * yy + xx * xx <= rad * rad)

    for r, c in centers:
        r0 = max(0, r - rad)
        r1 = min(h, r + rad + 1)
        c0 = max(0, c - rad)
        c1 = min(w, c + rad + 1)
        if r0 >= r1 or c0 >= c1:
            continue
        sr0 = r0 - (r - rad)
        sc0 = c0 - (c - rad)
        mask[r0:r1, c0:c1] |= stamp[sr0 : sr0 + (r1 - r0), sc0 : sc0 + (c1 - c0)]
    return mask


def rect_mask(shape: Tuple[int, int], r0: int, c0: int, r1: int, c1: int) -> np.ndarray:
    h, w = shape
    mask = np.zeros((h, w), dtype=bool)
    ra, rb = max(0, min(r0, r1)), min(h - 1, max(r0, r1))
    ca, cb = max(0, min(c0, c1)), min(w - 1, max(c0, c1))
    if ra <= rb and ca <= cb:
        mask[ra : rb + 1, ca : cb + 1] = True
    return mask


def polygon_mask(shape: Tuple[int, int], vertices_rc: Sequence[Tuple[int, int]]) -> np.ndarray:
    """使用 PIL ImageDraw.polygon（硬边无抗锯齿）生成多边形掩码。"""
    h, w = shape
    if len(vertices_rc) < 3:
        return np.zeros((h, w), dtype=bool)
    img = Image.new("L", (w, h), 0)
    pts = [(int(c), int(r)) for (r, c) in vertices_rc]
    ImageDraw.Draw(img).polygon(pts, fill=1, outline=1)
    return np.asarray(img, dtype=np.uint8) > 0


def flood_fill_mask(
    bundle: MapBundle,
    layer: str,
    seed_r: int,
    seed_c: int,
    tol_m: float = 0.03,
    connectivity: int = 4,
) -> np.ndarray:
    """4/8 邻域硬边连通域魔棒选区。"""
    h, w = bundle.nx, bundle.ny
    mask = np.zeros((h, w), dtype=bool)
    if not bundle.in_bounds(seed_r, seed_c):
        return mask

    if layer == "pgm":
        states = bundle.cell_states()
        target_state = states[seed_r, seed_c]
        eligible = states == target_state
    elif layer == "ground":
        arr = bundle.ground_z
        seed_v = float(arr[seed_r, seed_c])
        if math.isfinite(seed_v):
            eligible = np.isfinite(arr) & (np.abs(arr - seed_v) <= max(0.0, tol_m))
        else:
            eligible = ~np.isfinite(arr)
    elif layer == "overhang":
        arr = bundle.overhang_min_z
        seed_v = float(arr[seed_r, seed_c])
        if math.isfinite(seed_v):
            eligible = np.isfinite(arr) & (np.abs(arr - seed_v) <= max(0.0, tol_m))
        else:
            eligible = ~np.isfinite(arr)
    else:
        raise ValueError(f"未知图层: {layer}")

    if not eligible[seed_r, seed_c]:
        return mask

    if _ndimage is not None:
        structure = (
            np.ones((3, 3), dtype=np.int8)
            if connectivity == 8
            else np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.int8)
        )
        labels, _n_labels = _ndimage.label(eligible, structure=structure)
        target_label = int(labels[seed_r, seed_c])
        if target_label == 0:
            return mask
        return labels == target_label

    # 无 scipy 时退化为纯 Python BFS
    dirs = (
        ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))
        if connectivity == 8
        else ((-1, 0), (1, 0), (0, -1), (0, 1))
    )
    q: deque[Tuple[int, int]] = deque([(seed_r, seed_c)])
    mask[seed_r, seed_c] = True
    while q:
        r, c = q.popleft()
        for dr, dc in dirs:
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and not mask[nr, nc] and eligible[nr, nc]:
                mask[nr, nc] = True
                q.append((nr, nc))
    return mask


# ==================== 编辑算法 ====================


def interpolate_missing_ground(
    bundle: MapBundle,
    target_mask: Optional[np.ndarray] = None,
    max_radius: int = 6,
    overwrite_existing: bool = False,
) -> int:
    """按切比雪夫逐环中位数补洞（对齐 StaticTerrainPrior::interpolateMissingGround）。

    - target_mask 为 None 时默认处理全部「FREE 且 ground_z 为 NaN」的格；
    - overwrite_existing=True 时可对选区内已有高度格做邻域中位数去噪平滑。
    """
    h, w = bundle.nx, bundle.ny
    gz_orig = bundle.ground_z
    if target_mask is None:
        states = bundle.cell_states()
        todo = (states == CELL_FREE) & (~np.isfinite(gz_orig))
    else:
        todo = target_mask.astype(bool) if overwrite_existing else (target_mask.astype(bool) & (~np.isfinite(gz_orig)))

    coords = np.argwhere(todo)
    if coords.size == 0:
        return 0

    gz_new = gz_orig.copy()
    filled = 0
    rad_limit = max(1, int(max_radius))

    for r, c in coords:
        r_i, c_i = int(r), int(c)
        val = math.nan
        for rad in range(1, rad_limit + 1):
            r0 = max(0, r_i - rad)
            r1 = min(h, r_i + rad + 1)
            c0 = max(0, c_i - rad)
            c1 = min(w, c_i + rad + 1)
            patch = gz_orig[r0:r1, c0:c1]
            # 仅取第 rad 环边界（切比雪夫距离 == rad）
            rr = np.arange(r0, r1)[:, None]
            cc = np.arange(c0, c1)[None, :]
            ring = np.maximum(np.abs(rr - r_i), np.abs(cc - c_i)) == rad
            vals = patch[ring & np.isfinite(patch)]
            if vals.size > 0:
                val = float(np.median(vals))
                break
        if math.isfinite(val):
            gz_new[r_i, c_i] = np.float32(val)
            filled += 1

    if filled > 0:
        bundle.ground_z = gz_new
        bundle.dirty = True
    return filled


def apply_mask_edit(
    bundle: MapBundle,
    mask: np.ndarray,
    layer: str,
    *,
    pgm_value: int = PGM_FREE,
    height_value: float = 0.0,
    erase: bool = False,
    overhang_relative: bool = True,
    sync_occ_clear_terrain: bool = True,
    sync_free_fill_ground: bool = True,
    restrict_ground_to_free: bool = False,
) -> int:
    """按布尔掩码对指定图层执行硬边写入，并处理 PGM ↔ Terrain 联动。返回修改像素数。"""
    if not np.any(mask):
        return 0

    changed = 0
    if layer == "pgm":
        val = PGM_UNKNOWN if erase else int(pgm_value)
        bundle.pgm[mask] = np.uint8(val)
        changed = int(mask.sum())
        if val == PGM_OCCUPIED and sync_occ_clear_terrain:
            bundle.ground_z[mask] = np.float32(np.nan)
            bundle.overhang_min_z[mask] = np.float32(np.inf)
        elif val == PGM_FREE and sync_free_fill_ground:
            interpolate_missing_ground(bundle, target_mask=mask, max_radius=6, overwrite_existing=False)
    elif layer == "ground":
        eff = mask & (bundle.cell_states() == CELL_FREE) if restrict_ground_to_free else mask
        if not np.any(eff):
            return 0
        val_f = np.float32(np.nan) if erase else np.float32(height_value)
        bundle.ground_z[eff] = val_f
        changed = int(eff.sum())
    elif layer == "overhang":
        if erase:
            bundle.overhang_min_z[mask] = np.float32(np.inf)
            changed = int(mask.sum())
        elif overhang_relative:
            # 相对地面模式：ground_z + 净空高度；仅对已有有效 ground_z 的格写入
            eff = mask & np.isfinite(bundle.ground_z)
            if not np.any(eff):
                return 0
            bundle.overhang_min_z[eff] = (bundle.ground_z[eff] + np.float32(height_value)).astype(np.float32)
            changed = int(eff.sum())
        else:
            bundle.overhang_min_z[mask] = np.float32(height_value)
            changed = int(mask.sum())
    else:
        raise ValueError(f"未知图层: {layer}")

    if changed > 0:
        bundle.dirty = True
    return changed


def apply_ramp_edit(
    bundle: MapBundle,
    r0: int,
    c0: int,
    r1: int,
    c1: int,
    z0: float,
    z1: float,
    half_width_cells: int,
    restrict_ground_to_free: bool = False,
) -> int:
    """两点斜坡工具：沿 (r0,c0) -> (r1,c1) 的带状区域线性插值 ground_z。"""
    dr = float(r1 - r0)
    dc = float(c1 - c0)
    length = math.hypot(dr, dc)
    if length < 1e-6:
        m = brush_mask((bundle.nx, bundle.ny), [(r0, c0)], max(0, half_width_cells))
        return apply_mask_edit(
            bundle, m, "ground", height_value=z0, restrict_ground_to_free=restrict_ground_to_free
        )

    ur = dr / length
    uc = dc / length
    hw = max(0.5, float(half_width_cells))

    pad = int(math.ceil(hw)) + 1
    ra = max(0, min(r0, r1) - pad)
    rb = min(bundle.nx - 1, max(r0, r1) + pad)
    ca = max(0, min(c0, c1) - pad)
    cb = min(bundle.ny - 1, max(c0, c1) + pad)

    rr = np.arange(ra, rb + 1, dtype=np.float64)[:, None] - r0
    cc = np.arange(ca, cb + 1, dtype=np.float64)[None, :] - c0

    along = rr * ur + cc * uc
    perp = np.abs(-rr * uc + cc * ur)
    sub_mask = (along >= -0.5) & (along <= length + 0.5) & (perp <= hw + 0.25)

    if restrict_ground_to_free:
        states = bundle.cell_states()[ra : rb + 1, ca : cb + 1]
        sub_mask &= states == CELL_FREE

    if not np.any(sub_mask):
        return 0

    t = np.clip(along / length, 0.0, 1.0)
    vals = (z0 + t * (z1 - z0)).astype(np.float32)
    bundle.ground_z[ra : rb + 1, ca : cb + 1][sub_mask] = vals[sub_mask]
    bundle.dirty = True
    return int(sub_mask.sum())


# ==================== 伪彩色渲染合成 ====================


def _build_turbo_lut() -> np.ndarray:
    """Google Turbo 256x3 RGB 查色表（纯 NumPy 多项式，避免引入 cv2 引发 Qt 插件冲突）。"""
    x = np.linspace(0.0, 1.0, 256, dtype=np.float64)
    r = np.clip(
        0.13572138
        + x * (4.61539260 + x * (-42.66032258 + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943)))),
        0.0,
        1.0,
    )
    g = np.clip(
        0.09140261
        + x * (2.19418839 + x * (4.84296658 + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604)))),
        0.0,
        1.0,
    )
    b = np.clip(
        0.10667330
        + x * (12.64194608 + x * (-60.58204836 + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973)))),
        0.0,
        1.0,
    )
    return np.ascontiguousarray(np.rint(np.stack((r, g, b), axis=1) * 255.0).astype(np.uint8))


TURBO_RGB_LUT = _build_turbo_lut()
_CHECKER_CACHE: dict[Tuple[int, int], np.ndarray] = {}


def _get_checker_bg(h: int, w: int) -> np.ndarray:
    key = (h, w)
    cached = _CHECKER_CACHE.get(key)
    if cached is not None:
        return cached
    yy = (np.arange(h) // 4)[:, None]
    xx = (np.arange(w) // 4)[None, :]
    checker = ((yy + xx) & 1) == 0
    bg = np.where(checker[:, :, None], np.float32(42.0), np.float32(32.0))
    bg = np.ascontiguousarray(np.broadcast_to(bg, (h, w, 3)))
    if len(_CHECKER_CACHE) > 8:
        _CHECKER_CACHE.clear()
    _CHECKER_CACHE[key] = bg
    return bg


@dataclass
class RenderOptions:
    show_pgm: bool = True
    pgm_alpha: float = 1.0
    show_ground: bool = True
    ground_alpha: float = 0.72
    show_contours: bool = False
    contour_step_m: float = 0.05
    ground_auto_range: bool = True
    ground_vmin: float = -0.3
    ground_vmax: float = 1.0
    show_overhang: bool = True
    overhang_alpha: float = 0.80
    overhang_clearance_mode: bool = False
    min_clearance_m: float = 0.24
    show_consistency: bool = False


def render_composite_rgba(
    bundle: MapBundle,
    opts: RenderOptions,
    consistency: Optional[ConsistencyReport] = None,
) -> Tuple[np.ndarray, Tuple[float, float]]:
    """合成 (nx, ny, 4) uint8 RGBA 图像，同时返回实际使用的 ground 色标范围 (vmin, vmax)。"""
    h, w = bundle.nx, bundle.ny
    # 1. 底图：PGM 完全不透明时跳过棋盘格混合，加速高频刷图
    if opts.show_pgm and opts.pgm_alpha >= 0.999:
        pgm_f = bundle.pgm.astype(np.float32)
        rgb = np.empty((h, w, 3), dtype=np.float32)
        rgb[:, :, 0] = pgm_f
        rgb[:, :, 1] = pgm_f
        rgb[:, :, 2] = pgm_f
    else:
        rgb = _get_checker_bg(h, w).copy()
        if opts.show_pgm and opts.pgm_alpha > 0.0:
            a = np.float32(np.clip(opts.pgm_alpha, 0.0, 1.0))
            pgm_f = bundle.pgm.astype(np.float32) * a
            rgb *= np.float32(1.0) - a
            rgb[:, :, 0] += pgm_f
            rgb[:, :, 1] += pgm_f
            rgb[:, :, 2] += pgm_f

    # 2. ground_z 伪彩色 + 等高线
    if opts.ground_auto_range:
        vmin, vmax = bundle.ground_range()
    else:
        vmin, vmax = opts.ground_vmin, max(opts.ground_vmin + 1e-3, opts.ground_vmax)

    if opts.show_ground and opts.ground_alpha > 0.0:
        gz_ok = np.isfinite(bundle.ground_z)
        if np.any(gz_ok):
            a = np.float32(np.clip(opts.ground_alpha, 0.0, 1.0))
            inv_span = np.float32(255.0 / max(1e-6, vmax - vmin))
            scaled = np.clip((bundle.ground_z[gz_ok] - np.float32(vmin)) * inv_span, 0.0, 255.0)
            lut_idx = scaled.astype(np.uint8)
            gz_rgb = TURBO_RGB_LUT[lut_idx].astype(np.float32)
            if a >= 0.999:
                rgb[gz_ok] = gz_rgb
            else:
                rgb[gz_ok] = rgb[gz_ok] * (np.float32(1.0) - a) + gz_rgb * a

            if opts.show_contours and opts.contour_step_m > 1e-4:
                bins = np.floor(np.where(gz_ok, bundle.ground_z, 0.0) / opts.contour_step_m).astype(np.int32)
                edge = np.zeros((h, w), dtype=bool)
                edge[1:, :] |= gz_ok[1:, :] & gz_ok[:-1, :] & (bins[1:, :] != bins[:-1, :])
                edge[:, 1:] |= gz_ok[:, 1:] & gz_ok[:, :-1] & (bins[:, 1:] != bins[:, :-1])
                rgb[edge] = rgb[edge] * np.float32(0.35) + np.float32(255.0 * 0.65)

    # 3. overhang_min_z 悬空层（仅对有效稀疏像元计算）
    if opts.show_overhang and opts.overhang_alpha > 0.0:
        oh_ok = np.isfinite(bundle.overhang_min_z)
        if np.any(oh_ok):
            a = np.float32(np.clip(opts.overhang_alpha, 0.0, 1.0))
            oh_vals = bundle.overhang_min_z[oh_ok]
            oh_rgb = np.empty((oh_vals.size, 3), dtype=np.float32)
            if opts.overhang_clearance_mode:
                gz_vals = bundle.ground_z[oh_ok]
                gz_fin = np.isfinite(gz_vals)
                clr = np.where(gz_fin, oh_vals - gz_vals, np.nan)
                oh_rgb[:] = (255.0, 165.0, 0.0)  # 橙色：有悬空但无地面参考
                oh_rgb[gz_fin & (clr >= opts.min_clearance_m)] = (0.0, 230.0, 210.0)  # 青绿：净空充足
                oh_rgb[gz_fin & (clr < opts.min_clearance_m)] = (255.0, 45.0, 75.0)  # 鲜红：净空不足
            else:
                oh_lo, oh_hi = bundle.overhang_range()
                t = np.clip((oh_vals - oh_lo) / max(1e-6, oh_hi - oh_lo), 0.0, 1.0).astype(np.float32)
                oh_rgb[:, 0] = 220.0 + 35.0 * t
                oh_rgb[:, 1] = 40.0 + 170.0 * t
                oh_rgb[:, 2] = 255.0
            if a >= 0.999:
                rgb[oh_ok] = oh_rgb
            else:
                rgb[oh_ok] = rgb[oh_ok] * (np.float32(1.0) - a) + oh_rgb * a

    # 4. 一致性体检叠加层
    if opts.show_consistency and consistency is not None:
        rgb[consistency.free_missing_ground] = (255.0, 215.0, 0.0)      # 金黄：FREE 缺 ground_z
        rgb[consistency.occupied_with_overhang] = (180.0, 90.0, 255.0)  # 紫色：OCCUPIED 残余悬空
        rgb[consistency.low_clearance] = (255.0, 110.0, 30.0)           # 橙红：净空不足
        rgb[consistency.inverted_overhang] = (255.0, 20.0, 60.0)        # 亮红：悬空 <= 地面

    rgba = np.empty((h, w, 4), dtype=np.uint8)
    rgba[:, :, :3] = np.clip(rgb, 0.0, 255.0).astype(np.uint8)
    rgba[:, :, 3] = 255
    return rgba, (vmin, vmax)
