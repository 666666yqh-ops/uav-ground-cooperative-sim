"""仿真世界：小车、无人机、抛投物的动力学与接触判定。

物理步长建议 0.005s（200Hz）。所有长度单位 cm，时间 s，角度 rad。

参考点约定
----------
* 小车：自行车运动学模型 + 前向循线传感器 + 纯追踪循线控制（见 `sim/car.py`）。
  平台位置 = 平台中心真实位置（可能有厘米级循线偏差）；航向 = 车体真实航向。
* 无人机位置 = 起落架底部参考点：停在地面时 z=0，停在平台上时 z=平台承载面高度。
* 抛投物：释放后仅受重力（可加释放扰动），落到平台或地面后静止并随平台移动。
"""

import math
import random
from typing import Optional, Tuple

from .car import LineCar
from .config import SimConfig
from .geometry import Track, clamp, clamp_vec


class World:
    def __init__(self, cfg: SimConfig):
        self.cfg = cfg
        self.arena = cfg.arena
        self.track = Track(cfg.arena)
        self.rng = random.Random(cfg.seed)

        self.t = 0.0
        self.started = False
        self.events = []

        # ---- 小车状态（真实循线模型）----
        self.car_model = LineCar(cfg, self.track, emit=self._emit)

        # ---- 无人机状态 ----
        hx, hy = cfg.arena.H
        self.drone_x = hx
        self.drone_y = hy
        self.drone_z = 0.0
        self.drone_vx = 0.0
        self.drone_vy = 0.0
        self.drone_vz = 0.0
        self.drone_yaw = 0.0
        self.drone_yaw_rate = 0.0
        self.drone_airborne = False
        self.drone_landed_on: Optional[str] = "ground"   # "ground" | "car" | None
        self.drone_attached = False
        self._attach_offset: Optional[Tuple[float, float]] = None   # 车体系下无人机相对平台中心的偏移
        self.net_hits = 0

        # ---- 抛投物状态 ----
        self.payload_state = "carried"           # carried | falling | rest_car | rest_ground
        self.payload_x = hx
        self.payload_y = hy
        self.payload_z = 0.0
        self.payload_vx = 0.0
        self.payload_vy = 0.0
        self.payload_vz = 0.0
        self.payload_d: Optional[float] = None   # 落到平台后距平台中心的距离
        self._payload_offset: Optional[Tuple[float, float]] = None

    # ------------------------------------------------------------------ 基本属性
    @property
    def car_pos(self) -> Tuple[float, float]:
        return self.car_model.pos

    @property
    def car_heading(self) -> float:
        return self.car_model.heading

    @property
    def car_u(self) -> float:
        return self.car_model.u

    @property
    def car_v(self) -> float:
        return self.car_model.v

    @property
    def car_lap_done(self) -> bool:
        return self.car_model.lap_done

    @property
    def car_t_lap(self) -> Optional[float]:
        return self.car_model.t_lap

    @property
    def car_stop_violation(self) -> bool:
        return self.car_model.stop_violation

    @property
    def car_yaw_rate(self) -> float:
        return self.car_model.yaw_rate

    @property
    def platform_top(self) -> float:
        return self.cfg.car.platform_top_z

    def car_vel(self) -> Tuple[float, float]:
        return self.car_model.vel()

    def world_to_car(self, x: float, y: float) -> Tuple[float, float]:
        px, py = self.car_pos
        h = self.car_heading
        c, s = math.cos(h), math.sin(h)
        dx, dy = x - px, y - py
        return c * dx + s * dy, -s * dx + c * dy

    def car_to_world(self, lx: float, ly: float) -> Tuple[float, float]:
        px, py = self.car_pos
        h = self.car_heading
        c, s = math.cos(h), math.sin(h)
        return px + c * lx - s * ly, py + s * lx + c * ly

    def _emit(self, kind: str, **info):
        ev = {"t": round(self.t, 4), "type": kind}
        ev.update(info)
        self.events.append(ev)

    # ------------------------------------------------------------------ 控制入口
    def start(self):
        """小车“一键启动”：开始计时，同时通过无线指令触发无人机任务。"""
        if self.started:
            return
        self.started = True
        self.t = 0.0
        self._emit("car_start")

    def step(self, dt: float, cmd):
        """推进一个物理步长。cmd 需具备 vx, vy, vz, yaw_rate, car_speed, release 属性。"""
        if not self.started:
            return
        self.t += dt

        self._step_car(dt, cmd)
        self._step_drone(dt, cmd)
        self._maybe_release(cmd)
        self._step_payload(dt)

    # ------------------------------------------------------------------ 小车
    def _step_car(self, dt: float, cmd):
        self.car_model.step(dt, float(cmd.car_speed))

    # ------------------------------------------------------------------ 无人机
    def _step_drone(self, dt: float, cmd):
        dc = self.cfg.drone

        # 偏航（一阶响应）
        r_cmd = clamp(float(cmd.yaw_rate), -dc.yaw_rate_max, dc.yaw_rate_max)
        self.drone_yaw_rate += (r_cmd - self.drone_yaw_rate) * min(1.0, dt / dc.yaw_tau)
        self.drone_yaw += self.drone_yaw_rate * dt

        if self.drone_attached:
            # 随平台运动
            lx, ly = self._attach_offset
            x, y = self.car_to_world(lx, ly)
            self.drone_x, self.drone_y = x, y
            self.drone_z = self.platform_top
            self.drone_vx, self.drone_vy = self.car_vel()
            self.drone_vz = 0.0
            if cmd.vz > dc.detach_vz_cmd:
                self.drone_attached = False
                self.drone_landed_on = None
                self._attach_offset = None
                self.drone_airborne = True
                self._emit("takeoff_from_car", x=round(self.drone_x, 2), y=round(self.drone_y, 2),
                           z=round(self.drone_z, 2))
            return

        if self.drone_landed_on == "ground" and not self.drone_airborne:
            self.drone_vx = self.drone_vy = self.drone_vz = 0.0
            if cmd.vz > dc.detach_vz_cmd:
                self.drone_landed_on = None
                self.drone_airborne = True
                hx, hy = self.arena.H
                self._emit("takeoff", x=round(self.drone_x, 2), y=round(self.drone_y, 2),
                           d_h=round(math.hypot(self.drone_x - hx, self.drone_y - hy), 2))
            return

        # ---- 空中飞行：速度指令 + 一阶响应 + 加速度/速度限幅 ----
        z_prev = self.drone_z
        cvx, cvy = clamp_vec(float(cmd.vx), float(cmd.vy), dc.max_speed_xy)
        cvz = clamp(float(cmd.vz), -dc.max_speed_z, dc.max_speed_z)
        ax = (cvx - self.drone_vx) / dc.vel_tau
        ay = (cvy - self.drone_vy) / dc.vel_tau
        ax, ay = clamp_vec(ax, ay, dc.max_accel_xy)
        az = clamp((cvz - self.drone_vz) / dc.vel_tau, -dc.max_accel_z, dc.max_accel_z)
        self.drone_vx += ax * dt
        self.drone_vy += ay * dt
        self.drone_vz += az * dt
        self.drone_x += self.drone_vx * dt
        self.drone_y += self.drone_vy * dt
        self.drone_z += self.drone_vz * dt

        # 安全网边界
        net = False
        if self.drone_x < 0.0:
            self.drone_x, self.drone_vx, net = 0.0, max(0.0, self.drone_vx), True
        elif self.drone_x > self.arena.width:
            self.drone_x, self.drone_vx, net = self.arena.width, min(0.0, self.drone_vx), True
        if self.drone_y < 0.0:
            self.drone_y, self.drone_vy, net = 0.0, max(0.0, self.drone_vy), True
        elif self.drone_y > self.arena.height:
            self.drone_y, self.drone_vy, net = self.arena.height, min(0.0, self.drone_vy), True
        if self.drone_z > dc.ceiling_z:
            self.drone_z, self.drone_vz, net = dc.ceiling_z, min(0.0, self.drone_vz), True
        if net:
            self.net_hits += 1
            self._emit("net_hit", x=round(self.drone_x, 2), y=round(self.drone_y, 2),
                       z=round(self.drone_z, 2))

        # 平台接触（下降穿越平台承载面且水平位于平台范围内）
        pz = self.platform_top
        if self.drone_vz <= 0.0 and z_prev > pz and self.drone_z <= pz:
            lx, ly = self.world_to_car(self.drone_x, self.drone_y)
            half = self.cfg.car.platform_size / 2.0
            if abs(lx) <= half and abs(ly) <= half:
                self._touch_platform(lx, ly, pz)
                return

        # 地面接触
        if self.drone_z <= 0.0:
            self.drone_z = 0.0
            vz_td = self.drone_vz
            self.drone_vx = self.drone_vy = self.drone_vz = 0.0
            self.drone_airborne = False
            self.drone_landed_on = "ground"
            hx, hy = self.arena.H
            d_h = math.hypot(self.drone_x - hx, self.drone_y - hy)
            self._emit("ground_touch", x=round(self.drone_x, 2), y=round(self.drone_y, 2),
                       vz=round(vz_td, 2), d_h=round(d_h, 2))

    def _touch_platform(self, lx: float, ly: float, pz: float):
        dc = self.cfg.drone
        vz_td = self.drone_vz
        car_vx, car_vy = self.car_vel()
        rel = math.hypot(self.drone_vx - car_vx, self.drone_vy - car_vy)
        d_center = math.hypot(lx, ly)
        self.drone_z = pz
        if abs(vz_td) > dc.rough_touch_vz:
            # 硬着陆：弹跳，无法稳定停在平台上
            self.drone_vz = -0.22 * vz_td
            self._emit("land_car_hard", vz=round(vz_td, 2), rel=round(rel, 2),
                       d=round(d_center, 2), x=round(self.drone_x, 2), y=round(self.drone_y, 2))
            return
        soft = abs(vz_td) <= dc.soft_touch_vz and rel <= dc.soft_touch_rel_xy
        self.drone_attached = True
        self.drone_airborne = False
        self.drone_landed_on = "car"
        self._attach_offset = (lx, ly)
        self.drone_vz = 0.0
        self.drone_vx, self.drone_vy = car_vx, car_vy
        self._emit("land_car", vz=round(vz_td, 2), rel=round(rel, 2), d=round(d_center, 2),
                   soft=bool(soft), x=round(self.drone_x, 2), y=round(self.drone_y, 2),
                   u=round(self.car_u, 2))

    # ------------------------------------------------------------------ 抛投物
    def _maybe_release(self, cmd):
        if cmd.release and self.payload_state == "carried" and self.drone_airborne:
            dc = self.cfg.drone
            j = dc.payload_jitter_xy
            jx = self.rng.gauss(0.0, j) if j > 0 else 0.0
            jy = self.rng.gauss(0.0, j) if j > 0 else 0.0
            self.payload_state = "falling"
            self.payload_x = self.drone_x
            self.payload_y = self.drone_y
            self.payload_z = self.drone_z
            self.payload_vx = self.drone_vx + jx
            self.payload_vy = self.drone_vy + jy
            self.payload_vz = self.drone_vz + dc.payload_eject_vz
            self._emit("release", x=round(self.payload_x, 2), y=round(self.payload_y, 2),
                       z=round(self.payload_z, 2), u=round(self.car_u, 2))

    def _step_payload(self, dt: float):
        st = self.payload_state
        if st == "carried":
            self.payload_x, self.payload_y, self.payload_z = self.drone_x, self.drone_y, self.drone_z
            return
        if st == "rest_ground":
            return
        if st == "rest_car":
            lx, ly = self._payload_offset
            self.payload_x, self.payload_y = self.car_to_world(lx, ly)
            self.payload_z = self.platform_top + 0.6
            return

        # falling
        g = self.cfg.payload.gravity
        z0 = self.payload_z
        self.payload_vz -= g * dt
        self.payload_x += self.payload_vx * dt
        self.payload_y += self.payload_vy * dt
        self.payload_z += self.payload_vz * dt

        pz = self.platform_top
        if z0 > pz >= self.payload_z:
            lx, ly = self.world_to_car(self.payload_x, self.payload_y)
            half = self.cfg.car.platform_size / 2.0
            if abs(lx) <= half and abs(ly) <= half:
                self.payload_state = "rest_car"
                self._payload_offset = (lx, ly)
                self.payload_z = pz + 0.6
                d = math.hypot(lx, ly)
                self.payload_d = d
                self._emit("payload_land", d=round(d, 2), x=round(self.payload_x, 2),
                           y=round(self.payload_y, 2), u=round(self.car_u, 2))
                return
        if self.payload_z <= 0.0:
            self.payload_z = 0.0
            self.payload_state = "rest_ground"
            self._emit("payload_ground", x=round(self.payload_x, 2), y=round(self.payload_y, 2),
                       u=round(self.car_u, 2))
