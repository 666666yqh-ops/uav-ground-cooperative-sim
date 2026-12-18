"""无人机对小车 / 平台靶标的感知模型。

* ideal  : 直接返回真实位置、速度、航向（忽略观测噪声与视场限制）。
* sensor : 下视相机模型。只有平台位于相机视场内才给出带噪声的测量：
           cam_radius = max(0, (无人机高度 - 平台高度)) * tan(半视场角)
           位置噪声 σ = noise_base + noise_per_cm * 高度
           不可见时 target 为 None，控制器需自行搜索或做航位推算。
"""

import math
import random

from .config import SimConfig


class Perception:
    def __init__(self, cfg: SimConfig, rng: random.Random):
        self.cfg = cfg
        self.pcfg = cfg.perception
        self.rng = rng

    def cam_radius(self, world) -> float:
        """相机在平台高度平面上的视场半径。"""
        z = world.drone_z - world.platform_top
        if z <= 0.0:
            return 0.0
        return z * math.tan(math.radians(self.pcfg.cam_half_fov_deg))

    def observe(self, world) -> dict:
        pcfg = self.pcfg
        rad = self.cam_radius(world) if (world.drone_airborne and not world.drone_attached) else 0.0
        px, py = world.car_pos
        h = world.car_heading
        sp = world.car_v
        true_target = {
            "x": px, "y": py,
            "vx": sp * math.cos(h), "vy": sp * math.sin(h),
            "speed": sp, "heading": h,
        }

        if pcfg.mode != "sensor":
            return {"target": true_target, "visible": True, "cam_radius": rad}

        d = math.hypot(world.drone_x - px, world.drone_y - py)
        visible = bool(world.drone_airborne and rad > 1.0 and d <= rad)
        if not visible:
            return {"target": None, "visible": False, "cam_radius": rad}

        sigma = pcfg.noise_base + pcfg.noise_per_cm * max(0.0, world.drone_z)
        nx = self.rng.gauss(0.0, sigma)
        ny = self.rng.gauss(0.0, sigma)
        nh = self.rng.gauss(0.0, pcfg.heading_noise)
        ns = self.rng.gauss(0.0, pcfg.vel_noise)
        hh = h + nh
        ss = max(0.0, sp + ns)
        target = {
            "x": px + nx, "y": py + ny,
            "vx": ss * math.cos(hh), "vy": ss * math.sin(hh),
            "speed": ss, "heading": hh,
        }
        return {"target": target, "visible": True, "cam_radius": rad}
