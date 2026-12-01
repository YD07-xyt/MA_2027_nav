#!/usr/bin/env python3
"""terrain_io.py 离线无界面单元测试（只读校验 rmuc2027 真实文件，所有写操作仅在临时目录）。"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from terrain_io import (  # noqa: E402
    CELL_FREE,
    CELL_OCCUPIED,
    MapBundle,
    PGM_FREE,
    PGM_OCCUPIED,
    RenderOptions,
    UndoStack,
    apply_mask_edit,
    apply_ramp_edit,
    bresenham_line,
    brush_mask,
    flood_fill_mask,
    interpolate_missing_ground,
    polygon_mask,
    rect_mask,
    render_composite_rgba,
)


class TerrainIOTest(unittest.TestCase):
    def setUp(self) -> None:
        self.repo_root = _THIS_DIR.parents[2]
        self.rmuc_pgm = self.repo_root / "map" / "rmuc2027.pgm"
        self.rmuc_terrain = self.repo_root / "map" / "rmuc2027.terrain.bin"

    def test_rmuc2027_lossless_roundtrip(self) -> None:
        self.assertTrue(self.rmuc_pgm.exists())
        self.assertTrue(self.rmuc_terrain.exists())

        bundle = MapBundle.load(self.rmuc_pgm)
        self.assertEqual((bundle.nx, bundle.ny), (470, 320))
        self.assertAlmostEqual(bundle.resolution, 0.05, places=6)
        self.assertTrue(bundle.has_terrain_file)

        # 未修改时二进制编码必须与原始 .terrain.bin 逐字节一致
        orig_bin = self.rmuc_terrain.read_bytes()
        encoded_bin = bundle.encode_terrain_bytes()
        self.assertEqual(len(encoded_bin), len(orig_bin))
        self.assertEqual(encoded_bin, orig_bin)

        # 写入临时目录并重新加载验证完全等价
        with tempfile.TemporaryDirectory() as td:
            dst_pgm = Path(td) / "copy.pgm"
            saved_pgm, saved_ter = bundle.save(target_stem_path=dst_pgm, make_backup=True, write_yaml=True)
            self.assertEqual(saved_ter.read_bytes(), orig_bin)
            reloaded = MapBundle.load(saved_pgm)
            self.assertTrue(np.array_equal(reloaded.pgm, bundle.pgm))
            self.assertTrue(np.array_equal(reloaded.ground_z, bundle.ground_z, equal_nan=True))
            self.assertTrue(np.array_equal(reloaded.overhang_min_z, bundle.overhang_min_z, equal_nan=True))

    def test_coordinate_mapping_and_tools(self) -> None:
        bundle = MapBundle.load(self.rmuc_pgm)
        # row=nx-1 -> ix=0, col=0 -> iy=0
        ix, iy = bundle.row_col_to_grid(bundle.nx - 1, 0)
        self.assertEqual((ix, iy), (0, 0))
        wx, wy = bundle.row_col_to_world(bundle.nx - 1, 0)
        self.assertAlmostEqual(wx, bundle.origin_x + 0.5 * bundle.resolution, places=6)
        self.assertAlmostEqual(wy, bundle.origin_y + 0.5 * bundle.resolution, places=6)

        undo = UndoStack(max_steps=10)
        undo.push(bundle.snapshot())

        # 画笔 + 线段
        pts = bresenham_line(20, 20, 20, 30)
        self.assertEqual(len(pts), 11)
        bm = brush_mask((bundle.nx, bundle.ny), pts, radius=1, square=False)
        apply_mask_edit(bundle, bm, "ground", height_value=0.42)
        self.assertAlmostEqual(float(bundle.ground_z[20, 25]), 0.42, places=5)

        # 悬空相对地面写入
        rm = rect_mask((bundle.nx, bundle.ny), 20, 20, 20, 30)
        apply_mask_edit(bundle, rm, "overhang", height_value=0.30, overhang_relative=True)
        self.assertAlmostEqual(float(bundle.overhang_min_z[20, 25]), 0.72, places=5)

        # 撤销应完整还原
        self.assertTrue(undo.undo(bundle))
        self.assertTrue(np.array_equal(bundle.encode_terrain_bytes(), self.rmuc_terrain.read_bytes()))

    def test_polygon_flood_ramp_inpaint_and_render(self) -> None:
        # 构造最小合成地图验证所有编辑算法与渲染管线
        with tempfile.TemporaryDirectory() as td:
            pgm_p = Path(td) / "mini.pgm"
            yaml_p = Path(td) / "mini.yaml"
            ter_p = Path(td) / "mini.terrain.bin"
            b = MapBundle(
                pgm_path=pgm_p,
                yaml_path=yaml_p,
                terrain_path=ter_p,
                nx=40,
                ny=50,
                resolution=0.05,
                origin_x=0.0,
                origin_y=0.0,
                pgm=np.full((40, 50), PGM_FREE, dtype=np.uint8),
                ground_z=np.full((40, 50), 0.10, dtype=np.float32),
                overhang_min_z=np.full((40, 50), np.inf, dtype=np.float32),
            )

            # 1. 多边形涂障碍并联动清 ground_z
            pm = polygon_mask((40, 50), [(5, 5), (5, 15), (15, 15), (15, 5)])
            apply_mask_edit(b, pm, "pgm", pgm_value=PGM_OCCUPIED, sync_occ_clear_terrain=True)
            self.assertEqual(int(b.cell_states()[10, 10]), CELL_OCCUPIED)
            self.assertTrue(math.isnan(float(b.ground_z[10, 10])))

            # 2. 魔棒选中刚画的障碍连通域，涂回 FREE 并自动补 ground_z
            fm = flood_fill_mask(b, "pgm", 10, 10)
            self.assertTrue(fm[10, 10])
            self.assertFalse(fm[0, 0])
            apply_mask_edit(b, fm, "pgm", pgm_value=PGM_FREE, sync_free_fill_ground=True)
            self.assertEqual(int(b.cell_states()[10, 10]), CELL_FREE)
            self.assertAlmostEqual(float(b.ground_z[10, 10]), 0.10, places=4)

            # 3. 两点斜坡线性插值 0.0 -> 0.5
            changed = apply_ramp_edit(b, 25, 10, 25, 30, 0.0, 0.5, half_width_cells=2)
            self.assertGreater(changed, 0)
            self.assertAlmostEqual(float(b.ground_z[25, 10]), 0.0, places=4)
            self.assertAlmostEqual(float(b.ground_z[25, 20]), 0.25, places=4)
            self.assertAlmostEqual(float(b.ground_z[25, 30]), 0.5, places=4)

            # 4. 补洞与一致性检查 + 区域擦除 + 渲染
            b.ground_z[30, 30] = np.nan
            b.overhang_min_z[25, 20] = np.float32(0.35)  # 净空 0.10 < 0.24
            rep = b.check_consistency(min_clearance_m=0.24)
            self.assertTrue(rep.free_missing_ground[30, 30])
            self.assertTrue(rep.low_clearance[25, 20])
            filled = interpolate_missing_ground(b)
            self.assertEqual(filled, 1)
            self.assertTrue(math.isfinite(float(b.ground_z[30, 30])))

            # 区域擦除悬空（置 +inf）与 O(1) cell_state_at 一致性验证
            self.assertEqual(b.cell_state_at(25, 20), int(b.cell_states()[25, 20]))
            oh_rect = rect_mask((40, 50), 24, 19, 26, 21)
            apply_mask_edit(b, oh_rect, "overhang", erase=True)
            self.assertTrue(math.isinf(float(b.overhang_min_z[25, 20])))

            rgba, (vmin, vmax) = render_composite_rgba(b, RenderOptions(show_contours=True, show_consistency=True), rep)
            self.assertEqual(rgba.shape, (40, 50, 4))
            self.assertLess(vmin, vmax)

            # 5. 保存与首次 .bak 备份测试
            b.save(make_backup=True, write_yaml=True)
            self.assertTrue(ter_p.exists())
            self.assertIn("mode: trinary", yaml_p.read_text(encoding="utf-8"))
            b.ground_z[0, 0] = np.float32(0.99)
            b.save(make_backup=True, write_yaml=False)
            self.assertTrue(Path(str(ter_p) + ".bak").exists())


if __name__ == "__main__":
    unittest.main()
