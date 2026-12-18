import math
import unittest

from controllers.base import Command, Observation, load_controller
from sim.config import SimConfig
from sim.world import World


def _drive(world, seconds, cmd, dt=0.005):
    for _ in range(int(round(seconds / dt))):
        world.step(dt, cmd)


class TestCar(unittest.TestCase):
    def test_car_lap_and_speed_profile(self):
        w = World(SimConfig())
        w.start()
        cmd = Command(car_speed=18.0)
        _drive(w, 5.0, cmd)
        self.assertAlmostEqual(w.car_v, 18.0, places=2)
        # u ≈ -30 + 18*(5 - 0.12)
        self.assertAlmostEqual(w.car_u, -30.0 + 18.0 * (5.0 - 0.12), delta=0.5)
        self.assertFalse(w.car_lap_done)
        self.assertFalse(w.car_stop_violation)
        for _ in range(int(60.0 / 0.005)):
            if w.car_lap_done:
                break
            w.step(0.005, cmd)
        self.assertTrue(w.car_lap_done)
        # 总弧长 L = 300 + 150π（含起点在 A 后方 30cm）：加速滞后约 0.12s，
        # 越线后按最大减速度 150cm/s² 制动约 0.12s 停稳
        L = 300.0 + 150.0 * math.pi
        self.assertAlmostEqual(w.car_t_lap, L / 18.0 + 0.12 + 0.12, delta=0.2)
        self.assertEqual(w.car_v, 0.0)
        # 停在终点：中心越过起始位置后制动约 v²/(2a)=1.1cm，停在起始位置前方 ~1cm 处
        self.assertGreaterEqual(w.car_u, L - 30.0)
        self.assertLess(w.car_u - (L - 30.0), 2.0)
        sx, sy = w.track.point(-30.0)
        self.assertLess(math.hypot(w.car_pos[0] - sx, w.car_pos[1] - sy), 2.0)
        # 全程无中途停车违规，且循线偏差在厘米级
        self.assertFalse(w.car_stop_violation)
        self.assertLess(w.car_model.max_track_err, 1.5)

    def test_realistic_line_following_on_curves(self):
        """真实循线：圆弧段前轮转角/航向角速度符合自行车模型，直线段回正，偏差厘米级。"""
        for speed in (18.0, 30.0):
            w = World(SimConfig())
            w.start()
            cmd = Command(car_speed=speed)
            dt = 0.005
            max_err = 0.0
            arc_steer = []
            arc_omega = []
            t_enter_arc = None
            for _ in range(int(round(80.0 / dt))):
                w.step(dt, cmd)
                c = w.car_model
                max_err = max(max_err, abs(c.track_err))
                # 上半圆中段（u ∈ [s_B+50, s_C-50]）统计
                if w.track.s_B + 50.0 < c.u < w.track.s_C - 50.0:
                    arc_steer.append(c.steer)
                    arc_omega.append(c.yaw_rate)
                    if t_enter_arc is None:
                        t_enter_arc = w.t
                if w.car_lap_done:
                    break
            self.assertTrue(w.car_lap_done, "speed=%s" % speed)
            self.assertFalse(w.car_stop_violation)
            self.assertLess(max_err, 1.5)
            # 上圆弧半径 75cm（顺时针右转）：稳态前轮转角 ≈ -atan(30/75)=-0.3805rad，δ<0、ω<0
            self.assertGreater(len(arc_steer), 10)
            self.assertTrue(all(s < -0.30 for s in arc_steer))
            self.assertAlmostEqual(sum(arc_steer) / len(arc_steer), -math.atan(30.0 / 75.0), delta=0.05)
            self.assertAlmostEqual(sum(arc_omega) / len(arc_omega), -speed / 75.0, delta=0.04)
            # 直线段（左侧直道，t=3.5s 时两种速度均仍在直道内）方向回正、转角接近 0
            w2 = World(SimConfig(seed=11))
            w2.start()
            for _ in range(int(round(3.5 / dt))):
                w2.step(dt, cmd)
            self.assertTrue(10.0 < w2.car_u < 140.0)
            self.assertLess(abs(w2.car_model.steer), 0.05)
            self.assertAlmostEqual(w2.car_heading, math.pi / 2.0, delta=0.02)
            self.assertLess(abs(w2.car_model.track_err), 1.0)

    def test_line_lost_stops_car_and_violates(self):
        """丢线保护：车体偏离轨迹超过传感器半宽 → 约 0.3s 后制动停车，触发停车违规。"""
        w = World(SimConfig())
        w.start()
        c = w.car_model
        # 沿车体左法线方向偏移 8cm（> sensor_span=6cm）
        c.x += -math.sin(c.yaw) * 8.0
        c.y += math.cos(c.yaw) * 8.0
        dt = 0.005
        cmd = Command(car_speed=18.0)
        for _ in range(int(round(0.25 / dt))):
            w.step(dt, cmd)
        # 丢线未满 0.3s 时仍在行驶
        self.assertGreater(c.v, 5.0)
        self.assertFalse(w.car_lap_done)
        for _ in range(int(round(1.2 / dt))):
            w.step(dt, cmd)
        self.assertTrue(c.line_lost)
        self.assertLess(c.v, 0.5)
        self.assertTrue(w.car_stop_violation)
        self.assertFalse(w.car_lap_done)
        self.assertTrue(any(e["type"] == "car_stop_violation" for e in w.events))

    def test_line_tracking_with_noise_and_perturbation(self):
        """噪声与外扰：初始横向偏差 2cm + 初始航向偏差 0.04rad，仍应稳定循线并完成一圈。"""
        w = World(SimConfig(seed=7))
        w.start()
        c = w.car_model
        c.x += -math.sin(c.yaw) * 2.0
        c.y += math.cos(c.yaw) * 2.0
        c.yaw += 0.04
        cmd = Command(car_speed=20.0)
        dt = 0.005
        late_err = 0.0
        for _ in range(int(round(70.0 / dt))):
            w.step(dt, cmd)
            if w.t >= 5.0:
                late_err = max(late_err, abs(w.car_model.track_err))
            if w.car_lap_done:
                break
        self.assertTrue(w.car_lap_done)
        self.assertFalse(w.car_stop_violation)
        # 初始瞬态偏差在 2~3cm 内被迅速收敛，之后稳定在 1cm 以内
        self.assertLess(c.max_track_err, 3.0)
        self.assertLess(late_err, 1.0)

    def test_stop_violation(self):
        w = World(SimConfig())
        w.start()
        _drive(w, 1.0, Command(car_speed=20.0))
        self.assertFalse(w.car_stop_violation)
        _drive(w, 0.3, Command(car_speed=0.0))
        self.assertFalse(w.car_stop_violation)
        _drive(w, 0.6, Command(car_speed=0.0))
        self.assertTrue(w.car_stop_violation)


class TestDroneContact(unittest.TestCase):
    def _hover_over_car(self, w, z, vz=0.0, rel=(0.0, 0.0)):
        cx, cy = w.car_pos
        w.drone_x, w.drone_y, w.drone_z = cx, cy, z
        w.drone_vx, w.drone_vy, w.drone_vz = rel[0], rel[1], vz
        w.drone_airborne = True
        w.drone_landed_on = None

    def test_soft_landing_on_platform(self):
        w = World(SimConfig())
        w.start()
        self._hover_over_car(w, 20.4, vz=-15.0)
        for _ in range(30):
            w.step(0.005, Command())
            if w.drone_attached:
                break
        self.assertTrue(w.drone_attached)
        self.assertEqual(w.drone_landed_on, "car")
        ev = [e for e in w.events if e["type"] == "land_car"][0]
        self.assertTrue(ev["soft"])
        self.assertLess(ev["d"], 1.0)
        # 附着后随平台运动（起点位于 A 点后方的圆弧段，行进方向斜向左上）
        x0, y0 = w.drone_x, w.drone_y
        _drive(w, 1.0, Command(car_speed=20.0))
        self.assertGreater(math.hypot(w.drone_x - x0, w.drone_y - y0), 10.0)
        self.assertEqual(w.drone_landed_on, "car")

    def test_hard_landing_bounces(self):
        w = World(SimConfig())
        w.start()
        self._hover_over_car(w, 20.5, vz=-80.0)
        for _ in range(4):
            w.step(0.005, Command())
        types = [e["type"] for e in w.events]
        self.assertIn("land_car_hard", types)
        self.assertFalse(w.drone_attached)
        self.assertTrue(w.drone_airborne)

    def test_touch_ground_off_pad(self):
        w = World(SimConfig())
        w.start()
        w.drone_x, w.drone_y, w.drone_z = 350.0, 450.0, 1.0
        w.drone_vz = -20.0
        w.drone_airborne = True
        w.drone_landed_on = None
        for _ in range(30):
            w.step(0.005, Command())
            if not w.drone_airborne:
                break
        ev = [e for e in w.events if e["type"] == "ground_touch"]
        self.assertEqual(len(ev), 1)
        self.assertGreater(ev[0]["d_h"], 37.5)
        self.assertFalse(w.drone_airborne)
        self.assertEqual(w.drone_landed_on, "ground")

    def test_payload_free_fall_hits_platform_center(self):
        """小车静止、无人机悬停在平台中心正上方释放：物资落在平台中心附近。"""
        w = World(SimConfig())
        w.start()
        self._hover_over_car(w, 150.0)
        w.drone_vz = 0.0
        w.step(0.005, Command(release=True))
        self.assertEqual(w.payload_state, "falling")
        for _ in range(400):
            w.step(0.005, Command(vz=0.0))
            if w.payload_state != "falling":
                break
        self.assertEqual(w.payload_state, "rest_car")
        self.assertIsNotNone(w.payload_d)
        self.assertLess(w.payload_d, 4.0)
        ev = [e for e in w.events if e["type"] == "payload_land"]
        self.assertEqual(len(ev), 1)

    def test_payload_miss_ground(self):
        w = World(SimConfig())
        w.start()
        w.drone_x, w.drone_y, w.drone_z = 350.0, 450.0, 150.0
        w.drone_airborne = True
        w.drone_landed_on = None
        w.step(0.005, Command(release=True))
        for _ in range(500):
            w.step(0.005, Command(vz=0.0))
            if w.payload_state == "rest_ground":
                break
        self.assertEqual(w.payload_state, "rest_ground")
        self.assertIsNone(w.payload_d)
        self.assertTrue(any(e["type"] == "payload_ground" for e in w.events))

    def test_net_boundary_clamp(self):
        w = World(SimConfig())
        w.start()
        w.drone_x, w.drone_y, w.drone_z = 1.0, 250.0, 150.0
        w.drone_vx = -100.0
        w.drone_airborne = True
        w.drone_landed_on = None
        for _ in range(3):
            w.step(0.005, Command(vx=-100.0, vz=0.0))
        self.assertGreaterEqual(w.drone_x, 0.0)
        self.assertGreater(w.net_hits, 0)


class TestControllerLoader(unittest.TestCase):
    def test_builtin_names(self):
        cfg = SimConfig()
        c = load_controller("idle", cfg)
        self.assertEqual(c.name, "idle")
        cmd = c.compute(Observation(task="throw", time=0.0, dt=0.02, started=False, finished=False))
        self.assertEqual((cmd.vx, cmd.vy, cmd.vz, cmd.car_speed, cmd.release), (0.0, 0.0, 0.0, 0.0, False))
        b = load_controller("baseline", cfg)
        self.assertEqual(b.name, "baseline")

    def test_load_from_file(self):
        import os
        import tempfile
        src = (
            "from controllers.base import BaseController, Command\n"
            "class Controller(BaseController):\n"
            "    name = 'tmp'\n"
            "    def compute(self, obs):\n"
            "        return Command(car_speed=12.0)\n"
        )
        fd, path = tempfile.mkstemp(suffix=".py", text=True)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                f.write(src)
            c = load_controller(path, SimConfig())
            self.assertEqual(c.name, "tmp")
            self.assertEqual(c.compute(Observation(task="throw", time=0.0, dt=0.02,
                                                  started=True, finished=False)).car_speed, 12.0)
        finally:
            os.remove(path)


if __name__ == "__main__":
    unittest.main()
