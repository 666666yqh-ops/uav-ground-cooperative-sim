import math
import unittest

from sim.config import SimConfig
from sim.geometry import Track


class TestTrackGeometry(unittest.TestCase):
    def setUp(self):
        self.cfg = SimConfig()
        self.a = self.cfg.arena
        self.t = Track(self.a)

    def test_length_and_key_points(self):
        r = self.a.arc_radius
        self.assertAlmostEqual(self.t.length, 300.0 + 150.0 * math.pi, places=6)
        self.assertEqual(self.t.point(0.0), tuple(self.a.A))
        self.assertEqual(self.t.point(self.t.s_B), tuple(self.a.B))
        self.assertEqual(self.t.point(self.t.s_C), tuple(self.a.C))
        self.assertEqual(self.t.point(self.t.s_D), tuple(self.a.D))
        # 回到 A
        ax, ay = self.t.point(self.t.length - 1e-9)
        self.assertAlmostEqual(ax, self.a.A[0], places=6)
        self.assertAlmostEqual(ay, self.a.A[1], places=6)

    def test_arc_extremes(self):
        r = self.a.arc_radius
        top = self.t.point(self.t.s_B + math.pi * r / 2)
        self.assertAlmostEqual(top[0], 225.0, places=6)
        self.assertAlmostEqual(top[1], 425.0, places=6)
        bottom = self.t.point(self.t.s_D + math.pi * r / 2)
        self.assertAlmostEqual(bottom[0], 225.0, places=6)
        self.assertAlmostEqual(bottom[1], 125.0, places=6)

    def test_direction_clockwise(self):
        # 左侧直道从 A 向上：轨迹方向 (0,1)，场地中心在行进方向右侧 => 顺时针
        self.assertEqual(self.t.tangent(0.0), (0.0, 1.0))
        tx, ty = self.t.tangent(0.0)
        vx, vy = 225.0 - self.a.A[0], 275.0 - self.a.A[1]
        cross = tx * vy - ty * vx
        self.assertLess(cross, 0.0)
        # 顶部弧顶点向右，右侧直道向下，底部弧顶点向左
        r = self.a.arc_radius
        tx, ty = self.t.tangent(self.t.s_B + math.pi * r / 2)
        self.assertAlmostEqual(tx, 1.0, places=6)
        self.assertAlmostEqual(ty, 0.0, places=6)
        tx, ty = self.t.tangent(self.t.s_C)
        self.assertAlmostEqual(ty, -1.0, places=6)
        tx, ty = self.t.tangent(self.t.s_D + math.pi * r / 2)
        self.assertAlmostEqual(tx, -1.0, places=6)

    def test_tangent_continuity(self):
        # 分段连接处切线连续
        for s in (self.t.s_B, self.t.s_C, self.t.s_D):
            t1 = self.t.tangent(s - 1e-6)
            t2 = self.t.tangent(s + 1e-6)
            self.assertAlmostEqual(t1[0], t2[0], places=4)
            self.assertAlmostEqual(t1[1], t2[1], places=4)

    def test_sample_closed(self):
        pts = self.t.sample(4.0)
        self.assertGreater(len(pts), 150)
        self.assertAlmostEqual(pts[0][0], pts[-1][0], places=6)
        self.assertAlmostEqual(pts[0][1], pts[-1][1], places=6)

    def test_project_on_track_and_unwrap(self):
        # 轨迹上各点投影距离为 0，弧长还原
        for s in (-30.0, -5.0, 0.0, 40.0, self.t.s_B, self.t.s_B + 60.0,
                  self.t.s_C + 30.0, self.t.s_D, self.t.s_D + 80.0):
            x, y = self.t.point(s)
            hint = -30.0 if s < 0 else s - 10.0
            d, sp, px, py = self.t.project(x, y, hint)
            self.assertLess(d, 1e-9, msg="s=%s" % s)
            # 展开值应与 hint 同圈
            self.assertAlmostEqual(sp, s, delta=1e-6, msg="s=%s hint=%s" % (s, hint))
        # 起点附近（下半圆 D->A 一侧）投影：横向偏离 3cm → 距离 3cm，弧长基本不变
        x0, y0 = self.t.point(-30.0)
        h = self.t.heading(-30.0)
        nx, ny = -math.sin(h), math.cos(h)
        d, sp, px, py = self.t.project(x0 + 3.0 * nx, y0 + 3.0 * ny, -30.0)
        self.assertAlmostEqual(d, 3.0, delta=0.02)
        self.assertAlmostEqual(sp, -30.0, delta=0.1)
        # 直线段外侧点：投影到直道中心线
        d, sp, px, py = self.t.project(155.0, 280.0, 50.0)
        self.assertAlmostEqual(d, 5.0, places=6)
        self.assertAlmostEqual(sp, 80.0, places=6)
        self.assertAlmostEqual(px, 150.0, places=6)
        self.assertAlmostEqual(py, 280.0, places=6)


if __name__ == "__main__":
    unittest.main()
