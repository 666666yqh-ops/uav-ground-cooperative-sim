"""Gazebo/PX4 实机状态（米/米每秒）与赛题既有规则裁判（厘米制）之间的适配层。

复用原有 `sim/` 的 Track / SimConfig / Judge / SimSession 快照接口：
* `GazeboWorld`：字段名与 `sim.world.World` 保持一致，全部长度用 cm；
  小车与离线仿真共用 `sim.car.LineCar`（自行车模型 + 前向循线传感器 + 纯追踪控制，
  含采样滞后/噪声/丢线停车），抛投物弹道按原规则参数积分，事件以 `events` 列表记录，
  由 `sim.judge` 直接消费（同一套评分逻辑，网页地面站无需修改）。
* `BridgeSession`：继承 `sim.session.SimSession`，复用 `meta()` / `snapshot()` / `_finish()`，
  仅把物理推进替换为 Gazebo 真实时间步进。
"""

import math
import random
from pathlib import Path

from . import _ensure_sim_path  # noqa: F401  (把原项目根目录加入 sys.path)

from controllers.base import Command, Observation, default_car_speed, load_controller  # noqa: E402
from sim.car import LineCar  # noqa: E402
from sim.config import SimConfig  # noqa: E402
from sim.geometry import Track  # noqa: E402
from sim.judge import make_judge  # noqa: E402
from sim.session import SimSession  # noqa: E402


class GazeboWorld:
    """规则裁判视角下的世界状态（单位 cm），由 ROS 2 节点每 20ms 写入无人机/事件。"""

    def __init__(self, cfg: SimConfig, has_payload: bool = True):
        self.cfg = cfg
        self.track = Track(cfg.arena)
        self.rng = random.Random(cfg.seed)
        self.has_payload = bool(has_payload)
        self.car_model = LineCar(cfg, self.track, emit=self.emit,
                                 rng=random.Random(cfg.seed + 0xC0FFEE))
        self.reset()

    def reset(self):
        cfg = self.cfg
        self.t = 0.0
        self.started = False
        self.events = []
        self.car_speed_last = 0.0
        self.car_model.reset()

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
        self.drone_landed_on = "ground"
        self.drone_attached = False
        self.attached_lx = 0.0
        self.attached_ly = 0.0
        self.net_hits = 0

        if self.has_payload:
            self.payload_state = "carried"
            self.payload_x, self.payload_y, self.payload_z = hx, hy, 0.0
        else:
            # 任务二（动态起降）不携带抛投物：不随无人机，状态为 none
            self.payload_state = "none"
            self.payload_x, self.payload_y, self.payload_z = -1000.0, -1000.0, 0.0
        self.payload_vx = self.payload_vy = self.payload_vz = 0.0
        self.payload_d = None
        self._payload_offset = None

    # ------------------------------------------------------------------ 小车几何
    @property
    def car_pos(self):
        return self.car_model.pos

    @property
    def car_heading(self):
        return self.car_model.heading

    @property
    def car_u(self):
        return self.car_model.u

    @property
    def car_v(self):
        return self.car_model.v

    @property
    def car_lap_done(self):
        return self.car_model.lap_done

    @property
    def car_t_lap(self):
        return self.car_model.t_lap

    @property
    def car_stop_violation(self):
        return self.car_model.stop_violation

    @property
    def car_yaw_rate(self):
        return self.car_model.yaw_rate

    def car_vel(self):
        return self.car_model.vel()

    def world_to_car(self, x, y):
        px, py = self.car_pos
        h = self.car_heading
        c, s = math.cos(h), math.sin(h)
        dx, dy = x - px, y - py
        return c * dx + s * dy, -s * dx + c * dy

    def car_to_world(self, lx, ly):
        px, py = self.car_pos
        h = self.car_heading
        c, s = math.cos(h), math.sin(h)
        return px + c * lx - s * ly, py + s * lx + c * ly

    # ------------------------------------------------------------------ 事件
    def emit(self, kind, **info):
        ev = {"t": round(self.t, 4), "type": kind}
        ev.update(info)
        self.events.append(ev)

    # ------------------------------------------------------------------ 启动
    def start(self):
        if self.started:
            return
        self.started = True
        self.t = 0.0
        self.emit("car_start")

    # ------------------------------------------------------------------ 小车（与离线仿真共用 sim.car.LineCar 真实循线模型）
    def step_car(self, dt, speed_cm):
        """按给定线速度指令 (cm/s) 推进一步；速度规划由会话/控制器统一给出。"""
        self.car_speed_last = float(speed_cm)
        self.car_model.step(dt, self.car_speed_last)

    # ------------------------------------------------------------------ 抛投物
    def release_payload(self):
        if self.payload_state != "carried" or not self.drone_airborne:
            return False
        dc = self.cfg.drone
        j = dc.payload_jitter_xy
        jx = self.rng.gauss(0.0, j) if j > 0 else 0.0
        jy = self.rng.gauss(0.0, j) if j > 0 else 0.0
        self.payload_state = "falling"
        self.payload_x, self.payload_y, self.payload_z = self.drone_x, self.drone_y, self.drone_z
        self.payload_vx = self.drone_vx + jx
        self.payload_vy = self.drone_vy + jy
        self.payload_vz = self.drone_vz + dc.payload_eject_vz
        self.emit("release", x=round(self.payload_x, 2), y=round(self.payload_y, 2),
                  z=round(self.payload_z, 2), u=round(self.car_u, 2))
        return True

    def step_payload(self, dt):
        st = self.payload_state
        if st == "none":
            return
        if st == "carried":
            self.payload_x, self.payload_y, self.payload_z = self.drone_x, self.drone_y, self.drone_z
            return
        if st == "rest_ground":
            return
        if st == "rest_car":
            lx, ly = self._payload_offset
            self.payload_x, self.payload_y = self.car_to_world(lx, ly)
            self.payload_z = self.cfg.car.platform_top_z + 0.6
            return

        g = self.cfg.payload.gravity
        z0 = self.payload_z
        self.payload_vz -= g * dt
        self.payload_x += self.payload_vx * dt
        self.payload_y += self.payload_vy * dt
        self.payload_z += self.payload_vz * dt

        pz = self.cfg.car.platform_top_z
        if z0 > pz >= self.payload_z:
            lx, ly = self.world_to_car(self.payload_x, self.payload_y)
            half = self.cfg.car.platform_size / 2.0
            if abs(lx) <= half and abs(ly) <= half:
                self.payload_state = "rest_car"
                self._payload_offset = (lx, ly)
                self.payload_z = pz + 0.6
                d = math.hypot(lx, ly)
                self.payload_d = d
                self.emit("payload_land", d=round(d, 2), x=round(self.payload_x, 2),
                          y=round(self.payload_y, 2), u=round(self.car_u, 2))
                return
        if self.payload_z <= 0.0:
            self.payload_z = 0.0
            self.payload_state = "rest_ground"
            self.emit("payload_ground", x=round(self.payload_x, 2), y=round(self.payload_y, 2),
                      u=round(self.car_u, 2))


class BridgeSession(SimSession):
    """复用 SimSession 的 meta()/snapshot()/文本报告格式，物理由 Gazebo 推进。

    小车速度规划：
    * `controller="px4_offboard"`（默认）：飞控由节点内 PX4 OFFBOARD 状态机负责，
      小车速度使用 `controllers.base.default_car_speed`（与离线仿真同一规划）；
    * `controller="<spec>"`（如 `baseline`/`myteam`/文件路径）：加载 controllers/* 控制器，
      其 `Command.car_speed` 驱动小车，`vx/vy/vz/release` 由节点换算为 PX4 NED 速度指令与抛投。
    """

    def __init__(self, cfg: SimConfig, task="throw", perception_mode="camera",
                 controller="px4_offboard"):
        self.cfg = cfg
        self.cfg.perception.mode = "sensor" if perception_mode == "camera" else perception_mode
        self.task = task
        self.controller_spec = str(controller or "px4_offboard")
        self.external_controller = self.controller_spec not in ("px4_offboard", "offboard")
        self.controller = None
        self._controller_name = "px4_offboard"
        if self.external_controller:
            self.controller = load_controller(self.controller_spec, cfg)
            self._controller_name = getattr(self.controller, "name", self.controller_spec)
        self.perception_mode = perception_mode
        self.speed = 1.0
        self.world = GazeboWorld(cfg, has_payload=(task == "throw"))
        self.judge = make_judge(task, cfg)
        self.finished = False
        self.finish_reason = None
        self.finish_time = None
        self.paused = False
        self._cam_radius = 0.0
        self._meta = None
        self.car_cmd = Command()
        self.car_speed_cm = default_car_speed(task, 0.0)

    def reset(self, task=None):
        if task is not None:
            if task not in ("throw", "land"):
                raise ValueError("unknown task: %r" % (task,))
            self.task = task
        self.world.has_payload = (self.task == "throw")
        self.world.reset()
        self.judge = make_judge(self.task, self.cfg)
        if self.controller is not None:
            self.controller.reset()
        self.car_cmd = Command()
        self.car_speed_cm = default_car_speed(self.task, 0.0)
        self.finished = False
        self.finish_reason = None
        self.finish_time = None
        self.paused = False
        self._cam_radius = 0.0
        self._meta = None

    def make_bridge_obs(self, target_est, target_heading, car_visible):
        """为外部控制器构造与 SimSession 相同格式的 Observation。"""
        w = self.world
        target = None
        if target_est is not None:
            ex, ey, evx, evy = target_est
            target = {
                "x": float(ex), "y": float(ey),
                "vx": float(evx), "vy": float(evy),
                "speed": math.hypot(evx, evy),
                "heading": float(target_heading),
            }
        return Observation(
            task=self.task, time=w.t, dt=0.02,
            started=w.started, finished=self.finished,
            own={
                "x": w.drone_x, "y": w.drone_y, "z": w.drone_z,
                "vx": w.drone_vx, "vy": w.drone_vy, "vz": w.drone_vz,
                "yaw": w.drone_yaw, "airborne": w.drone_airborne,
                "attached": w.drone_attached, "landed_on": w.drone_landed_on,
            },
            target=target, payload=w.payload_state, car_visible=bool(car_visible),
        )

    def check_finish(self):
        w = self.world
        if self.finished:
            return
        if w.t >= self.cfg.scoring.max_task_time:
            self._finish("timeout")
        elif self.judge.crashed and w.t - self.judge.crashed_at >= 0.5:
            self._finish("crashed")
        elif self.judge.is_complete(w):
            self._finish("complete")
