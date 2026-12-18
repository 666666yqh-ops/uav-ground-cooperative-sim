"""仿真会话：封装世界 + 裁判 + 控制器 + 感知。

* 物理步长 0.005s（200Hz），控制器每 4 个物理步调用一次（50Hz）。
* 支持无界面加速运行（run.py --headless）与地面站实时驱动（sim/server.py）。
"""

import math
import random

from .config import SimConfig
from .world import World
from .judge import make_judge
from .perception import Perception
from controllers.base import Command, Observation, load_controller

DT = 0.005
CONTROL_EVERY = 4

_REASON_TEXT = {
    "complete": "任务流程完成",
    "timeout": "达到 90s 时限",
    "crashed": "触地后 5s 内未恢复，任务失败",
    "manual": "手动结束",
}


class SimSession:
    def __init__(self, task="throw", controller="baseline", perception="ideal",
                 speed=1.0, seed=2026, cfg=None):
        self.cfg = cfg or SimConfig()
        self.cfg.seed = seed
        self.cfg.perception.mode = perception
        self.cfg.controller = controller
        self.task = task
        self.controller_spec = controller
        self.perception_mode = perception
        self.speed = float(speed)
        self._init()

    # ------------------------------------------------------------------ 初始化 / 重置
    def _init(self):
        self.world = World(self.cfg)
        self.judge = make_judge(self.task, self.cfg)
        self.controller = load_controller(self.controller_spec, self.cfg)
        self.perception = Perception(self.cfg, random.Random(self.cfg.seed + 7))
        self.finished = False
        self.finish_reason = None
        self.finish_time = None
        self.paused = False
        self._acc = 0.0
        self._cmd = Command()
        self._cam_radius = 0.0
        self._controller_name = getattr(self.controller, "name", self.controller_spec)
        self._meta = None

    def reset(self, task=None):
        if task is not None:
            if task not in ("throw", "land"):
                raise ValueError("unknown task: %r" % (task,))
            self.task = task
        self._init()

    def start(self):
        if not self.finished:
            self.world.start()

    # ------------------------------------------------------------------ 观测
    def _make_obs(self):
        w = self.world
        vis = self.perception.observe(w)
        self._cam_radius = vis["cam_radius"]
        return Observation(
            task=self.task,
            time=w.t,
            dt=DT * CONTROL_EVERY,
            started=w.started,
            finished=self.finished,
            own={
                "x": w.drone_x, "y": w.drone_y, "z": w.drone_z,
                "vx": w.drone_vx, "vy": w.drone_vy, "vz": w.drone_vz,
                "yaw": w.drone_yaw,
                "airborne": w.drone_airborne,
                "attached": w.drone_attached,
                "landed_on": w.drone_landed_on,
            },
            target=vis["target"],
            payload=w.payload_state,
            car_visible=vis["visible"],
        )

    # ------------------------------------------------------------------ 推进
    def step(self, dt=DT):
        w = self.world
        if self.finished:
            return
        if not w.started:
            self._acc += dt
            if self._acc >= DT * CONTROL_EVERY - 1e-9:
                self._acc = 0.0
                self.controller.compute(self._make_obs())
            return
        self._acc += dt
        if self._acc >= DT * CONTROL_EVERY - 1e-9:
            self._acc = 0.0
            self._cmd = self.controller.compute(self._make_obs())
        w.step(dt, self._cmd)
        self.judge.update(w, dt)
        self._check_finish()

    def _check_finish(self):
        w = self.world
        if self.finished:
            return
        if w.t >= self.cfg.scoring.max_task_time:
            self._finish("timeout")
        elif self.judge.crashed and w.t - self.judge.crashed_at >= 0.5:
            self._finish("crashed")
        elif self.judge.is_complete(w):
            self._finish("complete")

    def _finish(self, reason):
        self.finished = True
        self.finish_reason = reason
        self.finish_time = self.world.t
        kind = "ok" if reason == "complete" else "warn"
        self.judge._log(self.world.t, "任务结束：%s" % _REASON_TEXT.get(reason, reason), kind)

    # ------------------------------------------------------------------ 元信息 / 快照
    def meta(self):
        if self._meta is not None:
            return self._meta
        a = self.cfg.arena
        tr = self.judge.track
        half = a.start_line_len / 2.0
        self._meta = {
            "task": self.task,
            "tasks": [
                {"id": "throw", "name": "任务一 · 抛投任务", "max": 60},
                {"id": "land", "name": "任务二 · 动态起降任务", "max": 20},
            ],
            "controller": self._controller_name,
            "controllerSpec": self.controller_spec,
            "perception": self.perception_mode,
            "arena": {
                "width": a.width, "height": a.height, "ceiling": a.ceiling_net,
                "lineWidth": a.line_width,
                "A": list(a.A), "B": list(a.B), "C": list(a.C), "D": list(a.D),
                "H": list(a.H),
                "HOuterR": a.H_outer_d / 2.0, "HInnerR": a.H_inner_d / 2.0,
                "startLine": [[a.A[0] - half, a.A[1]], [a.A[0] + half, a.A[1]]],
                "track": [[round(p[0], 2), round(p[1], 2)] for p in tr.sample(4.0)],
            },
            "car": {
                "platformSize": self.cfg.car.platform_size,
                "platformTop": self.cfg.car.platform_top_z,
                "innerR": self.cfg.car.target_inner_d / 2.0,
                "outerR": self.cfg.car.target_outer_d / 2.0,
            },
            "drone": {
                "cruiseAlt": self.cfg.drone.cruise_alt,
                "cruiseTol": self.cfg.drone.cruise_tol,
            },
            "scoring": {
                "hoverTime": self.cfg.scoring.hover_hold_time,
                "stayTime": self.cfg.scoring.task2_stay_time,
                "escortRadius": self.cfg.scoring.escort_radius,
                "hitRadius": self.cfg.scoring.hit_radius,
                "toBLimit": self.cfg.scoring.task2_toB_limit,
                "timeLimit": self.cfg.scoring.task1_time_limit,
            },
        }
        return self._meta

    def snapshot(self):
        w = self.world
        j = self.judge
        cx, cy = w.car_pos
        score = j.score_dict(w)
        return {
            "t": round(w.t, 3),
            "task": self.task,
            "started": w.started,
            "finished": self.finished,
            "finishReason": self.finish_reason,
            "paused": self.paused,
            "speed": self.speed,
            "status": j.status_text(w),
            "drone": {
                "x": round(w.drone_x, 2), "y": round(w.drone_y, 2), "z": round(w.drone_z, 2),
                "vx": round(w.drone_vx, 1), "vy": round(w.drone_vy, 1), "vz": round(w.drone_vz, 1),
                "yaw": round(w.drone_yaw, 3),
                "airborne": w.drone_airborne,
                "attached": w.drone_attached,
                "landedOn": w.drone_landed_on,
            },
            "car": {
                "x": round(cx, 2), "y": round(cy, 2),
                "heading": round(w.car_heading, 4),
                "v": round(w.car_v, 2),
                "u": round(w.car_u, 2),
                "progress": round((w.car_u + self.cfg.car.start_offset) / j.track.length * 100.0, 2),
                "lapDone": w.car_lap_done,
            },
            "payload": {
                "state": w.payload_state,
                "x": round(w.payload_x, 2), "y": round(w.payload_y, 2), "z": round(w.payload_z, 2),
                "d": None if w.payload_d is None else round(w.payload_d, 2),
            },
            "escort": bool(getattr(j, "_escort_cond", False)),
            "camRadius": round(self._cam_radius, 1),
            "extra": j.snapshot_extra(w),
            "score": score,
            "events": j.log[-60:],
        }

    # ------------------------------------------------------------------ 文本报告
    def report_text(self):
        s = self.snapshot()
        sc = s["score"]
        task_name = {"throw": "任务一 · 抛投任务", "land": "任务二 · 动态起降任务"}.get(self.task, self.task)
        lines = []
        lines.append("=" * 78)
        lines.append("2026 电赛 D 题 · 陆空协同无人机系统 · 仿真评估报告")
        lines.append("任务: %s    总分上限: %s" % (task_name, sc["max"]))
        lines.append("控制器: %s    感知模式: %s    随机种子: %d"
                     % (self._controller_name, self.perception_mode, self.cfg.seed))
        lines.append("结束方式: %s    仿真用时: %.2fs"
                     % (_REASON_TEXT.get(self.finish_reason, "-"), self.finish_time or 0.0))
        lines.append("-" * 78)
        for it in sc["items"]:
            if it["points"] >= it["max"] and it["max"] > 0:
                mark = "[OK]"
            elif it["points"] > 0:
                mark = "[~ ]"
            else:
                mark = "[  ]"
            lines.append("%s %-3s %-30s %5.1f/%-3d  %s"
                         % (mark, it["id"], it["name"], it["points"], it["max"], it["detail"]))
        lines.append("-" * 78)
        if sc["penalties"]:
            for p in sc["penalties"]:
                lines.append("[扣分] %s  -%g" % (p["name"], p["points"]))
        for n in sc["notes"]:
            lines.append("[备注] %s" % n)
        extra = s["extra"]
        nodes = []
        if extra.get("t_B") is not None:
            nodes.append("到B %.2fs" % extra["t_B"])
        if extra.get("t_D") is not None:
            nodes.append("到D %.2fs" % extra["t_D"])
        if extra.get("t_lap") is not None:
            nodes.append("小车完成 %.2fs" % extra["t_lap"])
        if extra.get("t_rel") is not None:
            nodes.append("抛投 %.2fs" % extra["t_rel"])
        if extra.get("t_land_H") is not None:
            nodes.append("降落H %.2fs" % extra["t_land_H"])
        if nodes:
            lines.append("关键节点: " + " | ".join(nodes))
        lines.append("-" * 86)
        lines.append("总分: %.2f / %s" % (sc["total"], sc["max"]))
        lines.append("=" * 78)
        lines.append("过程日志:")
        for ev in self.judge.log:
            lines.append("  [%6.2fs] %s" % (ev["t"], ev["text"]))
        return "\n".join(lines)
