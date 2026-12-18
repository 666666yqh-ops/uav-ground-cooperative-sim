"""任务裁判与评分（严格依据 2026 电赛 D 题评分要求拆分）。

抛投任务 60 分：
  1.(1) 15 = 1a 垂直起飞爬升 5 + 1b 悬停 3s 5 + 1c B 点前形成伴飞 5
  1.(2) 20 = 2a 伴飞中且 D 点前抛投 5 + 2b 落点精度 15
  1.(3) 15 = 3a 巡航高度返航 5 + 3b 平稳降落 H 5 + 3c 起降点精度 5
  1.(4) 10 = 4  90s 内完成全部任务 10
  处罚：飞行期间触地每次 -1；触地 5s 未恢复 → 任务失败；小车中途停车 → 对应模块 0 分。

动态起降任务 20 分：
  2.(1) 10 = 1a 15s 内到 B 2 + 1b D 点前稳定降落平台 6 + 1c 降落用时 2
  2.(2) 10 = 2a 平台连续停留 5s 4 + 2b 自主返航并降落 H 4 + 2c 小车全程 ≤90s 2
"""

import math

from .config import SimConfig
from .geometry import Track


def _mk_item(iid, name, pts, mx, detail):
    pts = round(float(pts), 2)
    if mx > 0 and pts >= mx - 1e-9:
        level = "full"
    elif pts > 0:
        level = "partial"
    else:
        level = "none"
    return {"id": iid, "name": name, "points": pts, "max": mx, "detail": detail, "level": level}


class BaseJudge:
    task = "base"
    max_score = 0

    def __init__(self, cfg: SimConfig):
        self.cfg = cfg
        self.sc = cfg.scoring
        self.dc = cfg.drone
        self.arena = cfg.arena
        self.track = Track(cfg.arena)
        self.H = cfg.arena.H
        self.H_outer_r = cfg.arena.H_outer_d / 2.0
        self.H_inner_r = cfg.arena.H_inner_d / 2.0
        self.platform_corner_r = cfg.car.platform_size / 2.0 * math.sqrt(2.0)
        self.s_B = self.track.s_B
        self.s_D = self.track.s_D

        self.log = []
        self._seq = 0
        self.t_B = None
        self.t_D = None
        self.t_lap = None

        self.h_landing = None       # 最近一次“降落于起降点”的记录
        self.t_land_H = None        # 首次有效降落 H 的时刻

        self.ground_touches = 0
        self.penalties = []
        self.crashed = False
        self.crashed_at = None
        self._pending_touch_t = None
        self._violation_logged = False
        self._net_logged = False

    # ------------------------------------------------------------------ 日志
    def _log(self, t, text, kind="info"):
        self.log.append({"t": round(float(t), 2), "text": text, "kind": kind})

    # ------------------------------------------------------------------ 事件扫描
    def _scan_events(self, world):
        evs = world.events
        while self._seq < len(evs):
            ev = evs[self._seq]
            self._seq += 1
            self._on_event(world, ev)

    def _on_event(self, world, ev):
        et = ev["type"]
        if et == "ground_touch":
            if self._expected_h_landing(world, ev):
                self._on_land_H(world, ev)
            else:
                self.ground_touches += 1
                pen = self.sc.ground_touch_penalty
                self.penalties.append({"name": "飞行期间触地 (t=%.2fs, 离H %.1fcm)" % (world.t, ev["d_h"]),
                                       "points": pen})
                self._log(world.t, "警告：无人机触及地面（离 H 中心 %.1fcm），扣 %g 分；5s 内恢复不判失败"
                          % (ev["d_h"], pen), "bad")
                self._pending_touch_t = world.t
                self._on_unexpected_touch(world, ev)
        elif et == "net_hit":
            if not self._net_logged:
                self._net_logged = True
                self._log(world.t, "警告：无人机触碰场地安全网", "bad")

    def _on_land_H(self, world, ev):
        soft = abs(ev["vz"]) <= self.dc.soft_touch_vz
        self.h_landing = {"t": world.t, "d_h": ev["d_h"], "vz": ev["vz"], "soft": soft}
        if self.t_land_H is None:
            self.t_land_H = world.t
        ok = soft and ev["d_h"] <= self.H_outer_r
        self._log(world.t, "降落于起降点：落点偏差 %.1fcm，触地速度 %.1fcm/s（%s）"
                  % (ev["d_h"], abs(ev["vz"]), "平稳" if soft else "偏重"),
                  "ok" if ok else "warn")

    # ------------------------------------------------------------------ 每步更新
    def update(self, world, dt):
        if not world.started:
            return
        self._scan_events(world)

        if self.t_B is None and world.car_u >= self.s_B:
            self.t_B = world.t
            self._log(world.t, "小车到达 B 点", "car")
        if self.t_D is None and world.car_u >= self.s_D:
            self.t_D = world.t
            self._log(world.t, "小车到达 D 点", "car")
        if self.t_lap is None and world.car_lap_done:
            self.t_lap = world.car_t_lap
            self._log(world.t, "小车完成一圈并停在 A 点", "car")
        if world.car_stop_violation and not self._violation_logged:
            self._violation_logged = True
            self._log(world.t, "违规：小车行进途中停车（对应任务模块不得分）", "bad")

        if self._pending_touch_t is not None and not self.crashed:
            if world.drone_airborne:
                self._log(world.t, "触地后已自行恢复飞行", "warn")
                self._pending_touch_t = None
            elif world.t - self._pending_touch_t >= self.sc.recover_time_limit:
                self.crashed = True
                self.crashed_at = world.t
                self._log(world.t, "触地后 5s 内未恢复飞行，任务失败", "bad")

        self._update(world, dt)

    # ------------------------------------------------------------------ 子类钩子
    def _update(self, world, dt):
        pass

    def _on_unexpected_touch(self, world, ev):
        pass

    def _expected_h_landing(self, world, ev):
        return False

    def is_complete(self, world):
        return bool(world.car_lap_done and self.h_landing is not None
                    and not world.drone_airborne and world.t - self.h_landing["t"] >= 0.5)

    def build_items(self, world):
        return []

    def status_text(self, world):
        return ""

    def snapshot_extra(self, world):
        return {}

    # ------------------------------------------------------------------ 评分汇总
    def score_dict(self, world):
        items = self.build_items(world)
        subtotal = sum(it["points"] for it in items)
        pen_total = sum(p["points"] for p in self.penalties)
        notes = []
        total = max(0.0, subtotal - pen_total)
        if world.car_stop_violation:
            total = 0.0
            notes.append("小车行进途中停车：对应任务模块不得分")
        if self.crashed:
            notes.append("无人机触地后 5s 内未恢复飞行：任务失败（失败前完成动作仍计分）")
        if world.net_hits > 0:
            notes.append("飞行期间触碰安全网 %d 次" % world.net_hits)
        if not world.started:
            notes.append("尚未一键启动")
        return {
            "total": round(total, 2),
            "subtotal": round(subtotal, 2),
            "max": self.max_score,
            "items": items,
            "penalties": self.penalties,
            "notes": notes,
        }


# =============================================================================
# 抛投任务
# =============================================================================
class ThrowJudge(BaseJudge):
    task = "throw"
    max_score = 60

    def __init__(self, cfg: SimConfig):
        super().__init__(cfg)
        self._climb_state = None          # None 未判定 / True 合格 / False 不合格
        self._climb_max_dev = 0.0
        self._hover_acc = 0.0
        self._hover_best = 0.0
        self._hover_done = False

        self._escort_window_start = None
        self._escort_window_before_B = False
        self._escort_formed = False
        self._escort_formed_start = None
        self._escort_cond = False

        self.release_seen = False
        self.t_rel = None
        self._release_u = None
        self._release_escort_ok = False
        self._release_before_D = False

        self.payload_on_platform = False
        self.payload_d = None
        self.payload_ground = False

        self.t_above_H = None
        self._return_alt_violation = False

    # ------------------------------------------------------------------ 每步
    def _update(self, world, dt):
        sc, dc = self.sc, self.dc
        dx, dy, z = world.drone_x, world.drone_y, world.drone_z
        airborne = world.drone_airborne
        hx, hy = self.H
        dH = math.hypot(dx - hx, dy - hy)
        alt = z
        alt_ok = abs(alt - dc.cruise_alt) <= dc.cruise_tol
        hspeed = math.hypot(world.drone_vx, world.drone_vy)

        # ---- 1a 垂直起飞并爬升至 150±10cm ----
        if airborne and self._climb_state is None:
            self._climb_max_dev = max(self._climb_max_dev, dH)
            if alt >= dc.cruise_alt - dc.cruise_tol:
                ok = self._climb_max_dev <= sc.vertical_takeoff_tol
                self._climb_state = ok
                self._log(world.t, "到达 150±10cm 高度：爬升阶段最大水平偏移 %.1fcm（%s）"
                          % (self._climb_max_dev, "垂直起飞合格" if ok else "不满足垂直起飞"),
                          "ok" if ok else "bad")

        # ---- 1b 在起降点上方稳定悬停 3s ----
        if airborne and not self._hover_done:
            hover_cond = (alt_ok and dH <= sc.hover_radius
                          and hspeed <= sc.hover_speed_tol
                          and abs(world.drone_vz) <= sc.hover_speed_tol)
            if hover_cond:
                self._hover_acc += dt
                self._hover_best = max(self._hover_best, self._hover_acc)
                if self._hover_acc >= sc.hover_hold_time - 1e-9:
                    self._hover_done = True
                    self._log(world.t, "150cm 高度稳定悬停 3s 完成", "ok")
            else:
                self._hover_acc = 0.0

        # ---- 伴飞判定 ----
        car_px, car_py = world.car_pos
        car_vx, car_vy = world.car_vel()
        d_car = math.hypot(dx - car_px, dy - car_py)
        rel_v = math.hypot(world.drone_vx - car_vx, world.drone_vy - car_vy)
        cond = bool(airborne and not world.car_lap_done
                    and d_car <= sc.escort_radius and alt_ok
                    and rel_v <= sc.escort_rel_speed_tol)
        self._escort_cond = cond
        if cond:
            if self._escort_window_start is None:
                self._escort_window_start = world.t
                self._escort_window_before_B = (world.car_u < self.s_B)
            if not self._escort_formed and \
                    world.t - self._escort_window_start >= sc.escort_form_time - 1e-9:
                self._escort_formed = True
                self._escort_formed_start = self._escort_window_start
                before = self._escort_window_before_B
                self._log(world.t, "形成伴飞状态（起始 %.2fs，%s B 点）"
                          % (self._escort_window_start, "早于" if before else "晚于"),
                          "ok" if before else "warn")
        else:
            self._escort_window_start = None

        # ---- 抛投后：巡航高度返航至 H 上方 ----
        if self.release_seen and self.t_above_H is None and world.t > self.t_rel:
            if world.t >= self.t_rel + sc.return_alt_grace and airborne and not alt_ok:
                if not self._return_alt_violation:
                    self._return_alt_violation = True
                    self._log(world.t, "警告：抛投后未保持 150±10cm 巡航高度返航", "warn")
            if airborne and dH <= sc.above_h_radius:
                self.t_above_H = world.t
                self._log(world.t, "返航至起降点 H 上方", "ok")

    # ------------------------------------------------------------------ 事件
    def _on_event(self, world, ev):
        super()._on_event(world, ev)
        et = ev["type"]
        if et == "release":
            self.release_seen = True
            self.t_rel = world.t
            self._release_u = ev["u"]
            self._release_escort_ok = self._escort_cond
            self._release_before_D = ev["u"] < self.s_D
            good = self._release_escort_ok and self._release_before_D
            self._log(world.t, "抛投！物资已释放（%s，%s D 点）"
                      % ("伴飞状态下" if self._release_escort_ok else "非伴飞状态",
                         "早于" if self._release_before_D else "晚于"),
                      "ok" if good else "warn")
        elif et == "payload_land":
            d = ev["d"]
            self.payload_on_platform = True
            self.payload_d = d
            if d <= self.sc.hit_radius:
                cls = "命中内圈 Ø30"
            elif d <= self.sc.ring_radius:
                cls = "落入外圈 Ø50"
            elif d <= self.platform_corner_r:
                cls = "落在平台边缘"
            else:
                cls = "落在平台外"
            self._log(world.t, "物资落到小车平台：距平台中心 %.1fcm —— %s" % (d, cls),
                      "ok" if d <= self.sc.ring_radius else "warn")
        elif et == "payload_ground":
            self.payload_ground = True
            self._log(world.t, "物资落到场地地面，未命中平台", "bad")
        elif et == "land_car":
            self._log(world.t, "无人机降落在小车平台上", "warn")
        elif et == "land_car_hard":
            self._log(world.t, "无人机硬着陆弹跳，未能稳定停住", "bad")

    def _expected_h_landing(self, world, ev):
        return bool(self.release_seen and self.t_above_H is not None
                    and ev["d_h"] <= self.H_outer_r)

    # ------------------------------------------------------------------ 评分
    def build_items(self, world):
        sc = self.sc
        items = []

        # 1a
        pts = 5 if self._climb_state is True else 0
        if self._climb_state is None:
            det = "尚未起飞" if not world.drone_airborne else "爬升中（当前最大偏移 %.1fcm）" % self._climb_max_dev
        else:
            det = "爬升阶段最大水平偏移 %.1fcm（允许 ≤%gcm）" % (self._climb_max_dev, sc.vertical_takeoff_tol)
        items.append(_mk_item("1a", "垂直起飞并爬升至 150±10cm", pts, 5, det))

        # 1b
        pts = 5 if self._hover_done else 0
        det = ("连续稳定悬停 %.2f / %.1fs" % (min(self._hover_done and self._hover_best or self._hover_acc, sc.hover_hold_time),
                                              sc.hover_hold_time))
        items.append(_mk_item("1b", "起降点上方稳定悬停 3s", pts, 5, det))

        # 1c
        ok1c = self._escort_formed and self._escort_window_before_B
        if ok1c:
            det = "伴飞起始于 %.2fs（B 点 %.2fs）" % (self._escort_formed_start or 0.0, self.t_B or float("nan"))
        elif self._escort_formed:
            det = "形成伴飞时已晚于 B 点"
        else:
            det = "未形成伴飞（需在平台中心半径 %gcm 内同速同高持续 %gs）" % (
                sc.escort_radius, sc.escort_form_time)
        items.append(_mk_item("1c", "B 点前形成伴飞状态", 5 if ok1c else 0, 5, det))

        # 2a
        ok2a = self.release_seen and self._release_escort_ok and self._release_before_D
        if not self.release_seen:
            det = "尚未抛投"
        elif ok2a:
            det = "释放于 t=%.2fs（弧长 u=%.0f < D 点 %.0f），伴飞条件满足" % (
                self.t_rel, self._release_u, self.s_D)
        else:
            reasons = []
            if not self._release_escort_ok:
                reasons.append("释放瞬间不满足伴飞条件")
            if not self._release_before_D:
                reasons.append("已越过 D 点")
            det = "；".join(reasons)
        items.append(_mk_item("2a", "伴飞期间抛投且不晚于 D 点", 5 if ok2a else 0, 5, det))

        # 2b 落点精度
        d = self.payload_d
        if d is None:
            pts = 0
            det = "物资未落上小车平台"
        elif d <= sc.hit_radius:
            pts = 15
            det = "落点偏差 %.1fcm ≤ %gcm，命中内圈 Ø30" % (d, sc.hit_radius)
        elif d <= sc.ring_radius:
            pts = 8
            det = "落点偏差 %.1fcm，落入外圈 Ø50" % d
        elif d <= self.platform_corner_r:
            pts = 4
            det = "落点偏差 %.1fcm，落在平台边缘" % d
        else:
            pts = 0
            det = "落点偏差 %.1fcm，落在平台外" % d
        items.append(_mk_item("2b", "抛投落点精度", pts, 15, det))

        # 3a 巡航高度返航
        ok3a = self.release_seen and self.t_above_H is not None and not self._return_alt_violation
        if not self.release_seen:
            det = "尚未抛投"
        elif ok3a:
            det = "抛投后保持 150±10cm 返航，%.2fs 到达 H 上方" % self.t_above_H
        elif self._return_alt_violation:
            det = "返航途中偏离 150±10cm 巡航高度"
        else:
            det = "尚未返航至 H 上方"
        items.append(_mk_item("3a", "抛投后以巡航高度返航至 H 上方", 5 if ok3a else 0, 5, det))

        # 3b 平稳降落 H
        hl = self.h_landing
        ok3b = bool(hl and hl["soft"] and hl["d_h"] <= self.H_outer_r)
        if hl is None:
            det = "尚未降落在起降点"
        else:
            det = "触地速度 %.1fcm/s（%s），落点偏差 %.1fcm" % (
                abs(hl["vz"]), "平稳" if hl["soft"] else "偏重", hl["d_h"])
        items.append(_mk_item("3b", "平稳降落在起降点", 5 if ok3b else 0, 5, det))

        # 3c 起降点精度
        if hl is None:
            pts = 0
            det = "尚未降落在起降点"
        else:
            dd = hl["d_h"]
            if dd <= self.H_inner_r * 0.6:
                pts = 5
            elif dd <= self.H_inner_r:
                pts = 3
            elif dd <= self.H_outer_r:
                pts = 1
            else:
                pts = 0
            det = "距 H 中心 %.1fcm（≤15cm 满分 / ≤25cm 部分分）" % dd
        items.append(_mk_item("3c", "起降点落点精度", pts, 5, det))

        # 4 时限 10 分
        missing = []
        if self._climb_state is not True:
            missing.append("未垂直起飞至巡航高度")
        if not self._hover_done:
            missing.append("未完成 3s 稳定悬停")
        if not ok1c:
            missing.append("未在 B 点前形成伴飞")
        if not ok2a:
            missing.append("未在 D 点前伴飞抛投")
        if not (self.payload_d is not None and self.payload_d <= self.platform_corner_r):
            missing.append("物资未落上平台")
        if not ok3a:
            missing.append("未以巡航高度返航")
        if not ok3b:
            missing.append("未平稳降落于起降点")
        if not world.car_lap_done:
            missing.append("小车未完成一圈")
        if missing:
            ok4 = False
            det = "未达成：" + "、".join(missing)
        else:
            t_fin = max(hl["t"], self.t_lap)
            ok4 = t_fin <= sc.task1_time_limit and not world.car_stop_violation
            det = "全部动作完成于 %.2fs（时限 %gs）" % (t_fin, sc.task1_time_limit)
        items.append(_mk_item("4", "任务(1)-(3) 在 90s 内完成", 10 if ok4 else 0, 10, det))
        return items

    # ------------------------------------------------------------------ 状态文本
    def status_text(self, world):
        sc = self.sc
        if not world.started:
            return "待命 · 等待小车一键启动"
        if self.crashed:
            return "任务失败 · 触地后 5s 内未恢复飞行"
        if world.drone_attached:
            return "降落在小车平台"
        if world.drone_airborne:
            if self._climb_state is None:
                return "起飞爬升中（目标 150cm）"
            if not self._hover_done:
                return "150cm 稳定悬停中 %.1f/%.1fs" % (
                    min(self._hover_acc, sc.hover_hold_time), sc.hover_hold_time)
            if not self.release_seen:
                if self._escort_cond:
                    return "伴飞中 · 跟随小车"
                return "巡航 · 接近小车"
            if world.payload_state == "falling":
                return "抛投 · 物资下落中"
            if self.t_above_H is None:
                return "抛投完成 · 巡航返航中"
            return "下降降落至起降点"
        if self.h_landing is not None:
            if world.car_lap_done:
                return "已降落起降点 · 任务完成"
            return "已降落起降点 · 等待小车回到 A 点"
        if world.t > 0:
            return "收到启动指令 · 准备起飞"
        return "待命"

    def snapshot_extra(self, world):
        return {
            "t_B": self.t_B, "t_D": self.t_D, "t_lap": self.t_lap,
            "t_land_H": self.t_land_H, "t_rel": self.t_rel, "t_above_H": self.t_above_H,
            "hover_acc": round(min(self._hover_acc, self.sc.hover_hold_time), 2),
            "hover_need": self.sc.hover_hold_time,
            "hover_done": self._hover_done,
            "release": self.release_seen,
            "payload_d": self.payload_d,
        }


# =============================================================================
# 动态起降任务
# =============================================================================
class LandJudge(BaseJudge):
    task = "land"
    max_score = 20

    def __init__(self, cfg: SimConfig):
        super().__init__(cfg)
        self.land_info = None
        self.t_land_car = None
        self._land_before_D = False

        self.stay_acc = 0.0
        self.stay_best = 0.0
        self.stay_ok = False
        self.t_stay_done = None

        self.left_platform_t = None
        self.t_alt_after_leave = None
        self.t_above_H = None
        self._return_alt_violation = False
        self._climb_logged = False

    # ------------------------------------------------------------------ 每步
    def _update(self, world, dt):
        sc, dc = self.sc, self.dc
        dx, dy, z = world.drone_x, world.drone_y, world.drone_z
        airborne = world.drone_airborne
        hx, hy = self.H
        dH = math.hypot(dx - hx, dy - hy)
        alt_ok = abs(z - dc.cruise_alt) <= dc.cruise_tol

        if airborne and not self._climb_logged and z >= dc.cruise_alt - dc.cruise_tol:
            self._climb_logged = True
            self._log(world.t, "到达 150±10cm 巡航高度", "ok")

        # ---- 平台停留计时 ----
        if world.drone_attached:
            if not self.stay_ok:
                self.stay_acc += dt
                self.stay_best = max(self.stay_best, self.stay_acc)
                if self.stay_acc >= sc.task2_stay_time - 1e-9:
                    self.stay_ok = True
                    self.t_stay_done = world.t
                    self._log(world.t, "在移动的小车平台上连续停留 5s 达标", "ok")
        elif not self.stay_ok:
            self.stay_acc = 0.0

        # ---- 离台后的自主返航 ----
        if self.left_platform_t is not None and world.t > self.left_platform_t:
            if self.t_alt_after_leave is None and not self._return_alt_violation:
                if z >= dc.cruise_alt - dc.cruise_tol:
                    self.t_alt_after_leave = world.t
                    self._log(world.t, "自主动起飞并恢复巡航高度", "ok")
                elif world.t - self.left_platform_t > sc.climb_recover_max:
                    self._return_alt_violation = True
                    self._log(world.t, "警告：离台后未能在 3s 内恢复巡航高度", "warn")
            if self.t_above_H is None and self.t_alt_after_leave is not None and airborne:
                if not alt_ok:
                    if not self._return_alt_violation:
                        self._return_alt_violation = True
                        self._log(world.t, "警告：返航途中未保持 150±10cm 巡航高度", "warn")
                if dH <= sc.above_h_radius:
                    self.t_above_H = world.t
                    self._log(world.t, "返航至起降点 H 上方", "ok")

    # ------------------------------------------------------------------ 事件
    def _on_event(self, world, ev):
        super()._on_event(world, ev)
        et = ev["type"]
        sc = self.sc
        if et == "land_car":
            d, soft, before_D = ev["d"], ev["soft"], ev["u"] < self.s_D
            detail = "偏差 %.1fcm，触地速度 %.1fcm/s，相对水平速度 %.1fcm/s" % (
                d, abs(ev["vz"]), ev["rel"])
            stable = soft and d <= sc.platform_land_radius and before_D
            self._log(world.t, "降落至小车平台：%s（%s）" % (detail, "稳定达标" if stable else "未达标"),
                      "ok" if stable else "warn")
            if stable and self.t_land_car is None:
                self.t_land_car = world.t
                self.land_info = {"t": world.t, "d": d, "vz": ev["vz"], "rel": ev["rel"]}
        elif et == "land_car_hard":
            self._log(world.t, "硬着陆弹跳，未能稳定停留在小车平台上", "bad")
        elif et == "takeoff_from_car":
            if self.stay_ok and self.left_platform_t is None:
                self.left_platform_t = world.t
                self._log(world.t, "自主动起飞离开小车平台", "ok")

    def _expected_h_landing(self, world, ev):
        return bool(self.left_platform_t is not None and self.t_above_H is not None
                    and ev["d_h"] <= self.H_outer_r)

    # ------------------------------------------------------------------ 评分
    def build_items(self, world):
        sc = self.sc
        items = []

        # 1a 15s 内到 B
        ok1a = self.t_B is not None and self.t_B <= sc.task2_toB_limit
        if self.t_B is None:
            det = "尚未到达 B 点"
        else:
            det = "小车 %.2fs 到达 B 点（时限 %gs）" % (self.t_B, sc.task2_toB_limit)
        items.append(_mk_item("1a", "小车启动后 15s 内到达 B 点", 2 if ok1a else 0, 2, det))

        # 1b D 点前稳定降落平台
        ok1b = self.t_land_car is not None
        if ok1b:
            li = self.land_info
            det = "%.2fs 稳定降落到平台（偏差 %.1fcm，触地 %.1fcm/s），早于 D 点" % (
                li["t"], li["d"], abs(li["vz"]))
        else:
            det = "未在 D 点前（且平稳、偏差 ≤%gcm）降落到平台" % sc.platform_land_radius
        items.append(_mk_item("1b", "D 点前稳定降落至小车平台", 6 if ok1b else 0, 6, det))

        # 1c 降落用时
        if ok1b:
            t = self.t_land_car
            if t <= sc.task2_fast_land:
                pts = 2
            elif t <= sc.task2_mid_land:
                pts = 1
            else:
                pts = 0
            det = "启动至完成平台降落用时 %.2fs（≤%gs 满分，≤%gs 部分分）" % (
                t, sc.task2_fast_land, sc.task2_mid_land)
        else:
            pts = 0
            det = "尚未完成平台降落"
        items.append(_mk_item("1c", "平台降落用时", pts, 2, det))

        # 2a 平台停留 5s
        ok2a = self.stay_ok
        det = "连续停留 %.2f / %.1fs（随小车行进）" % (
            min(self.stay_acc if not self.stay_ok else self.stay_best, sc.task2_stay_time),
            sc.task2_stay_time)
        items.append(_mk_item("2a", "在移动的小车平台上停留 5s", 4 if ok2a else 0, 4, det))

        # 2b 自主返航并降落 H
        p_leave = 1 if self.left_platform_t is not None else 0
        ret_ok = (self.t_alt_after_leave is not None and not self._return_alt_violation
                  and self.t_above_H is not None)
        p_ret = 1 if ret_ok else 0
        hl = self.h_landing
        land_ok = bool(hl and hl["soft"] and hl["d_h"] <= self.H_outer_r)
        p_land = 2 if land_ok else 0
        parts = []
        parts.append("离台复飞✓" if p_leave else "未离台")
        parts.append("巡航返航✓" if p_ret else ("巡航返航✗" if self._return_alt_violation else "未巡航返航"))
        if hl is None:
            parts.append("未降落 H")
        else:
            parts.append("降落 H %s（偏差 %.1fcm，触地 %.1fcm/s）" % (
                "平稳✓" if land_ok else "未达标✗", hl["d_h"], abs(hl["vz"])))
        items.append(_mk_item("2b", "停留后自主起飞、返航并平稳降落 H", p_leave + p_ret + p_land, 4, "；".join(parts)))

        # 2c 小车全程 ≤90s
        ok2c = world.car_lap_done and self.t_lap is not None and self.t_lap <= 90.0
        if self.t_lap is None:
            det = "小车尚未完成一圈"
        else:
            det = "小车完成一圈用时 %.2fs（限 90s）" % self.t_lap
        items.append(_mk_item("2c", "小车循线一圈并停在 A 点（≤90s）", 2 if ok2c else 0, 2, det))
        return items

    # ------------------------------------------------------------------ 状态文本
    def status_text(self, world):
        sc = self.sc
        if not world.started:
            return "待命 · 等待小车一键启动"
        if self.crashed:
            return "任务失败 · 触地后 5s 内未恢复飞行"
        if world.drone_attached:
            if self.stay_ok:
                return "平台停留完成 · 准备自主动起飞"
            return "降落小车平台 · 停留中 %.1f/%.1fs" % (
                min(self.stay_acc, sc.task2_stay_time), sc.task2_stay_time)
        if world.drone_airborne:
            if self.left_platform_t is not None:
                if self.t_alt_after_leave is None:
                    return "自主动起飞 · 爬升恢复巡航高度"
                if self.t_above_H is None:
                    return "巡航返航至起降点"
                return "下降降落至起降点"
            if not self._climb_logged:
                return "起飞爬升中（目标 150cm）"
            px, py = world.car_pos
            d = math.hypot(world.drone_x - px, world.drone_y - py)
            if d <= 35.0:
                return "下降降落至小车平台"
            return "150cm 巡航 · 搜索/接近小车"
        if self.h_landing is not None:
            if world.car_lap_done:
                return "已降落起降点 · 任务完成"
            return "已降落起降点 · 等待小车回到 A 点"
        if world.t > 0:
            return "收到启动指令 · 准备起飞"
        return "待命"

    def snapshot_extra(self, world):
        return {
            "t_B": self.t_B, "t_D": self.t_D, "t_lap": self.t_lap,
            "t_land_H": self.t_land_H, "t_land_car": self.t_land_car,
            "stay_acc": round(min(self.stay_acc if not self.stay_ok else self.stay_best,
                                  self.sc.task2_stay_time), 2),
            "stay_need": self.sc.task2_stay_time,
            "stay_ok": self.stay_ok,
            "left_platform": self.left_platform_t is not None,
        }


def make_judge(task: str, cfg: SimConfig) -> BaseJudge:
    if task == "throw":
        return ThrowJudge(cfg)
    if task == "land":
        return LandJudge(cfg)
    raise ValueError("unknown task: %r" % (task,))
