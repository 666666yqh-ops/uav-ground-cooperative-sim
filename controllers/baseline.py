"""参考控制器（基准解）。

覆盖两个任务，且 ideal / sensor 两种感知模式均可工作：

抛投任务：
  1. 收到启动指令后在起降点垂直起飞，以 P 控制平滑爬升并稳定在 150cm；
  2. 在 H 上方稳定悬停 3.45s（满足“稳定悬停 3s”判据并留余量）；
  3. 巡航接近小车；根据抛投物自由落体时间 t_f = sqrt(2*(z-20)/g) 计算提前量，
     飞至平台中心“前方 v*t_f”处并保持与小车同速，满足误差条件后释放物资；
  4. 继续伴飞 1.35s（保证伴飞状态持续 ≥1s 并早于 B 点形成），随后保持 150cm 巡航返航；
  5. 到达 H 上方后两段式降落（先快后慢，触地速度 ≈20cm/s 满足“平稳”）。

动态起降任务：
  1. 起飞爬升到 150cm 后巡航搜索/接近小车（sensor 模式下沿轨迹搜索）；
  2. 到达平台上方后两段式下降（-60 → -18cm/s），水平方向带小车速度前馈跟踪平台；
  3. 稳定附着平台后停留 5.45s，再自主动起飞（跟随平台速度垂直爬升）；
  4. 恢复 150cm 巡航高度后返航至 H 上方，两段式平稳降落。

小车速度规划：`controllers.base.default_car_speed`（两套运行模式共用同一规划）。
  抛投任务：13 cm/s 匀速（到 B 约 13.9s，完成一圈约 59.5s）。
  动态起降任务：前 6.6s 以 30 cm/s 冲刺（约 6.1s 到 B）后降到 16 cm/s（约 42.7s 完成一圈）。
"""

import math

from .base import BaseController, Command, Observation, default_car_speed


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class BaselineController(BaseController):
    name = "baseline"

    def __init__(self, cfg=None):
        self.H = (112.5, 112.5)
        self.A = (150.0, 200.0)
        self.cruise = 150.0
        self.plat_top = 20.0
        self._hover_need = 3.0
        self._stay_need = 5.0
        self._track = None
        if cfg is not None:
            from sim.geometry import Track
            self.H = (float(cfg.arena.H[0]), float(cfg.arena.H[1]))
            self.A = (float(cfg.arena.A[0]), float(cfg.arena.A[1]))
            self.cruise = cfg.drone.cruise_alt
            self.plat_top = cfg.car.platform_top_z
            self._hover_need = cfg.scoring.hover_hold_time
            self._stay_need = cfg.scoring.task2_stay_time
            self._track = Track(cfg.arena)
        super().__init__(cfg)

    def reset(self):
        self.phase = "idle"
        self._est = None
        self._release_done = False
        self._hover_t = 0.0
        self._escort_t = 0.0
        self._stay_t = 0.0
        self._search_s = 25.0

    # ------------------------------------------------------------------ 主入口
    def compute(self, obs: Observation) -> Command:
        cmd = Command()
        if obs.finished:
            return cmd
        # ---- 小车速度规划（与 Gazebo 节点共用 default_car_speed） ----
        cmd.car_speed = default_car_speed(obs.task, obs.time)
        est = self._update_est(obs)
        if not obs.started:
            return cmd
        if obs.task == "throw":
            self._throw(obs, est, cmd)
        else:
            self._land(obs, est, cmd)
        # 水平指令限幅
        m = math.hypot(cmd.vx, cmd.vy)
        if m > 155.0:
            k = 155.0 / m
            cmd.vx *= k
            cmd.vy *= k
        return cmd

    # ------------------------------------------------------------------ 感知估计
    def _update_est(self, obs: Observation):
        t = obs.target
        if t is not None:
            if self._est is None:
                self._est = {"x": t["x"], "y": t["y"], "vx": t["vx"], "vy": t["vy"],
                             "h": t["heading"], "sp": t["speed"]}
            else:
                e = self._est
                a = 0.5
                e["x"] += a * (t["x"] - e["x"])
                e["y"] += a * (t["y"] - e["y"])
                e["vx"] += a * (t["vx"] - e["vx"])
                e["vy"] += a * (t["vy"] - e["vy"])
                e["sp"] += a * (t["speed"] - e["sp"])
                e["h"] += a * _wrap(t["heading"] - e["h"])
        elif self._est is not None and obs.started:
            # 目标丢失：匀速航位推算
            e = self._est
            e["x"] += e["vx"] * obs.dt
            e["y"] += e["vy"] * obs.dt
        return self._est

    # ------------------------------------------------------------------ 工具
    def _hold_alt(self, z):
        return _clamp(2.2 * (self.cruise - z), -110.0, 80.0)

    def _next_search_wp(self, own):
        if self._track is None:
            return (self.A[0], self.A[1] + 40.0)
        wp = self._track.point(self._search_s % self._track.length)
        if math.hypot(own["x"] - wp[0], own["y"] - wp[1]) <= 18.0:
            self._search_s = (self._search_s + 35.0) % self._track.length
            wp = self._track.point(self._search_s)
        return wp

    # ------------------------------------------------------------------ 抛投任务
    def _throw(self, obs: Observation, est, cmd: Command):
        own = obs.own
        x, y, z = own["x"], own["y"], own["z"]
        hx, hy = self.H
        kp = 2.2

        if self.phase == "idle":
            self.phase = "climb"

        if self.phase == "climb":
            cmd.vx = kp * (hx - x)
            cmd.vy = kp * (hy - y)
            cmd.vz = self._hold_alt(z)
            if z >= 148.5 and abs(own["vz"]) <= 12.0 \
                    and abs(own["vx"]) <= 12.0 and abs(own["vy"]) <= 12.0:
                self.phase = "hover"
                self._hover_t = 0.0

        elif self.phase == "hover":
            cmd.vx = kp * (hx - x)
            cmd.vy = kp * (hy - y)
            cmd.vz = self._hold_alt(z)
            self._hover_t += obs.dt
            if self._hover_t >= self._hover_need + 0.45:
                self.phase = "approach"

        elif self.phase == "approach":
            if est is None:
                # 视场中尚未发现小车：沿轨迹搜索
                wp = self._next_search_wp(own)
                cmd.vx = kp * (wp[0] - x)
                cmd.vy = kp * (wp[1] - y)
                cmd.vz = self._hold_alt(z)
            else:
                # 物资脱离时继承无人机（=小车）的水平速度，直接飞到平台正上方释放即可
                gx, gy = est["x"], est["y"]
                cmd.vx = est["vx"] + kp * (gx - x)
                cmd.vy = est["vy"] + kp * (gy - y)
                cmd.vz = self._hold_alt(z)
                err = math.hypot(gx - x, gy - y)
                rel = math.hypot(own["vx"] - est["vx"], own["vy"] - est["vy"])
                if (not self._release_done) and err <= 2.0 and rel <= 5.0 \
                        and abs(z - self.cruise) <= 8.0:
                    cmd.release = True
                    self._release_done = True
                    self.phase = "escort_hold"
                    self._escort_t = 0.0

        elif self.phase == "escort_hold":
            # 抛投后继续在平台正上方伴飞一小段时间
            if est is not None:
                gx, gy = est["x"], est["y"]
                cmd.vx = est["vx"] + kp * (gx - x)
                cmd.vy = est["vy"] + kp * (gy - y)
            cmd.vz = self._hold_alt(z)
            self._escort_t += obs.dt
            if self._escort_t >= 1.35:
                self.phase = "return"

        elif self.phase == "return":
            cmd.vx = kp * (hx - x)
            cmd.vy = kp * (hy - y)
            cmd.vz = self._hold_alt(z)
            if math.hypot(hx - x, hy - y) <= 5.0:
                self.phase = "descend_h"

        elif self.phase == "descend_h":
            cmd.vx = 3.0 * (hx - x)
            cmd.vy = 3.0 * (hy - y)
            cmd.vz = -55.0 if z > 60.0 else -20.0
            if (not own["airborne"]) and own["landed_on"] == "ground" and z <= 0.5:
                self.phase = "done"

        # done：输出零指令，等待小车完成一圈

    # ------------------------------------------------------------------ 动态起降任务
    def _land(self, obs: Observation, est, cmd: Command):
        own = obs.own
        x, y, z = own["x"], own["y"], own["z"]
        hx, hy = self.H
        kp = 2.2

        if self.phase == "idle":
            self.phase = "climb"

        if self.phase == "climb":
            cmd.vx = kp * (hx - x)
            cmd.vy = kp * (hy - y)
            cmd.vz = self._hold_alt(z)
            if z >= 148.5 and abs(own["vz"]) <= 12.0 \
                    and abs(own["vx"]) <= 12.0 and abs(own["vy"]) <= 12.0:
                self.phase = "seek"

        elif self.phase == "seek":
            if est is None:
                wp = self._next_search_wp(own)
                cmd.vx = kp * (wp[0] - x)
                cmd.vy = kp * (wp[1] - y)
                cmd.vz = self._hold_alt(z)
            else:
                lead = 0.15
                gx = est["x"] + est["vx"] * lead
                gy = est["y"] + est["vy"] * lead
                cmd.vx = est["vx"] + kp * (gx - x)
                cmd.vy = est["vy"] + kp * (gy - y)
                cmd.vz = self._hold_alt(z)
                d = math.hypot(est["x"] - x, est["y"] - y)
                if d <= 5.0 and abs(z - self.cruise) <= 6.0 \
                        and abs(own["vx"] - est["vx"]) <= 18.0 \
                        and abs(own["vy"] - est["vy"]) <= 18.0:
                    self.phase = "descend_car"

        elif self.phase == "descend_car":
            if est is None:
                cmd.vz = self._hold_alt(z)
            else:
                kp2 = 3.0
                cmd.vx = est["vx"] + kp2 * (est["x"] - x)
                cmd.vy = est["vy"] + kp2 * (est["y"] - y)
                cmd.vz = -60.0 if z > 70.0 else -18.0

        elif self.phase == "stay":
            # 附着在平台上：零指令，随平台移动
            cmd.vx = cmd.vy = cmd.vz = 0.0
            self._stay_t += obs.dt
            if self._stay_t >= self._stay_need + 0.45:
                self.phase = "leave"

        elif self.phase == "leave":
            # 跟随平台速度垂直爬升
            if est is not None:
                cmd.vx = est["vx"] + kp * (est["x"] - x)
                cmd.vy = est["vy"] + kp * (est["y"] - y)
            cmd.vz = self._hold_alt(z)
            if z >= 148.5 and abs(own["vz"]) <= 12.0:
                self.phase = "return"

        elif self.phase == "return":
            cmd.vx = kp * (hx - x)
            cmd.vy = kp * (hy - y)
            cmd.vz = self._hold_alt(z)
            if math.hypot(hx - x, hy - y) <= 5.0:
                self.phase = "descend_h"

        elif self.phase == "descend_h":
            cmd.vx = 3.0 * (hx - x)
            cmd.vy = 3.0 * (hy - y)
            cmd.vz = -55.0 if z > 60.0 else -20.0
            if (not own["airborne"]) and own["landed_on"] == "ground" and z <= 0.5:
                self.phase = "done"

        # 触地/附着判定放在指令之后（descend_car → stay）
        if self.phase == "descend_car" and own["attached"]:
            self.phase = "stay"
            self._stay_t = 0.0
