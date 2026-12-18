"""循线小车物理模型（真实循线模拟）。

按实际工程 / 赛事场景建模，替代原先“平台中心沿轨迹按弧长滑动”的简化处理：

* 运动学：以平台中心为参考点的自行车模型。驱动速度 v 与转向角 δ 均有一阶执行机构
  响应，并受最大速度、加速度、最大转向角与转向角速率限制：
      ω = v · tan(δ) / L,   ẋ = v·cosψ,   ẏ = v·sinψ,   ψ̇ = ω
* 循线传感器：安装在平台中心前方 `sensor_forward` 处的单点（等价于前部线阵），
  50Hz 采样：把传感点投影到黑色轨迹线，得到横向偏差 e（传感点在轨迹左侧为正）
  与航向偏差 psi = 轨迹切线方向 - 车头航向。量测带采样周期、传输滞后与高斯噪声；
  |e| 超过传感器半宽 `sensor_span` 视为丢线。
* 车载循线控制：纯追踪（pure pursuit）。由 (e, psi) 还原轨迹线在车体系下的最近点
  （传感点在轨迹上的投影），以该点作为预瞄点：
      κ = 2·sin(α) / L_d,   δ* = atan(L·κ)
  转向指令经转向执行机构跟踪。车辆偏离轨迹后需靠前向传感点重新找到线并纠偏，
  圆弧段上传感点沿切线前伸会自然产生 f²/(2R) 的外偏几何效应，均由模型真实体现。
* 丢线保护：连续丢线超过 `line_lost_time` 小车停车不再前进。
* 完成一圈：平台中心投影弧长 u 从起点（A 点逆向 start_offset）出发单调增长；
  到达 u = L - start_offset（中心回到起始位置）后开始制动减速，停稳时视为完成一圈
  并记录 t_lap（比越线时刻略晚约 0.1~0.2s，与实车停车过程一致）。
* 停车违规：完成一圈前，实际速度连续低于 `stop_violation_speed` 达
  `stop_violation_time` 判违规（丢线停车同样会触发）。
"""

import math
import random

from .geometry import clamp, wrap_angle


class LineCar:
    """带前向循线传感器与纯追踪控制器的自行车模型小车。"""

    def __init__(self, cfg, track, emit=None, rng=None):
        self.cfg = cfg
        self.cc = cfg.car
        self.track = track
        self._emit_cb = emit
        self.rng = rng if rng is not None else random.Random(cfg.seed + 0xC0FFEE)
        self.max_steer = math.radians(self.cc.max_steer_deg)
        self.reset()

    # ------------------------------------------------------------------ 复位
    def reset(self):
        cc = self.cc
        self.time = 0.0
        s0 = -cc.start_offset
        self.x, self.y = self.track.point(s0)
        self.yaw = self.track.heading(s0)
        self.v = 0.0
        self.steer = 0.0                 # 当前前轮转角 (rad)，左转为正
        self.steer_cmd = 0.0             # 控制器给出的转向角指令 (rad)
        self.yaw_rate = 0.0
        self.u = s0                      # 平台中心在轨迹上的投影弧长（单调增长）
        self.lap_done = False
        self.t_lap = None
        self.stop_violation = False
        self._stop_timer = 0.0
        self._finish = False             # 中心已越过终点线，正在减速停车
        self._sense_acc = 0.0
        self._queue = []                 # 在途量测 (到达时刻, e, psi, 是否丢线)
        self._last_valid_t = None        # 最近一次有效量测的到达时刻
        self.line_lost = False           # 连续丢线超过阈值（停车保护中）
        self.track_err = 0.0             # 当前平台中心相对轨迹的横向偏差 (cm)
        self.max_track_err = 0.0         # 本次行驶中的最大中心横向偏差 (cm)

    # ------------------------------------------------------------------ 基本属性
    @property
    def pos(self):
        return (self.x, self.y)

    @property
    def heading(self):
        return self.yaw

    def vel(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.v * c, self.v * s

    def _emit(self, kind, **info):
        if self._emit_cb is not None:
            self._emit_cb(kind, **info)

    # ------------------------------------------------------------------ 推进
    def step(self, dt: float, speed_cmd: float):
        """推进一个物理步长；speed_cmd 为期望线速度 (cm/s)。"""
        cc = self.cc
        if self.lap_done:
            self.v = 0.0
            self.yaw_rate = 0.0
            return
        self.time += dt

        # ---- 循线传感器采样（50Hz，传感点 = 中心前方 sensor_forward）----
        self._sense_acc += dt
        if self._sense_acc >= cc.sensor_sample_dt - 1e-9:
            self._sense_acc -= cc.sensor_sample_dt
            fx = self.x + cc.sensor_forward * math.cos(self.yaw)
            fy = self.y + cc.sensor_forward * math.sin(self.yaw)
            _, s, cx, cy = self.track.project(fx, fy, self.u + cc.sensor_forward)
            tx, ty = self.track.tangent(s)
            e = (-ty) * (fx - cx) + tx * (fy - cy)
            psi = wrap_angle(math.atan2(ty, tx) - self.yaw)
            if cc.sensor_noise_e > 0.0:
                e += self.rng.gauss(0.0, cc.sensor_noise_e)
            if cc.sensor_noise_psi > 0.0:
                psi += self.rng.gauss(0.0, cc.sensor_noise_psi)
            lost = abs(e) > cc.sensor_span
            self._queue.append((self.time + cc.sensor_latency, e, psi, lost))

        # ---- 到达车载控制器的量测 -> 纯追踪转向指令 ----
        while self._queue and self._queue[0][0] <= self.time + 1e-9:
            _, e, psi, lost = self._queue.pop(0)
            if lost:
                continue                 # 丢线：保持上一拍转向指令
            self._last_valid_t = self.time
            # 轨迹线投影点在车体系下的坐标：前向 xf、左向 yf
            xf = cc.sensor_forward + e * math.sin(psi)
            yf = -e * math.cos(psi)
            ld = max(math.hypot(xf, yf), 1.0)
            alpha = math.atan2(yf, xf)
            kappa = 2.0 * math.sin(alpha) / ld
            self.steer_cmd = clamp(math.atan(cc.wheelbase * kappa),
                                   -self.max_steer, self.max_steer)

        # ---- 转向执行机构：一阶响应 + 角速率 / 最大转角限幅 ----
        dsteer = (self.steer_cmd - self.steer) * dt / max(cc.steer_tau, 1e-3)
        lim = cc.steer_rate * dt
        dsteer = clamp(dsteer, -lim, lim)
        self.steer = clamp(self.steer + dsteer, -self.max_steer, self.max_steer)

        # ---- 丢线判定 / 目标速度 ----
        last_valid = self._last_valid_t if self._last_valid_t is not None else 0.0
        self.line_lost = (self.time - last_valid) > cc.line_lost_time + 1e-9
        target_v = clamp(float(speed_cmd), 0.0, cc.max_speed)
        if self._finish or self.line_lost:
            target_v = 0.0

        # ---- 驱动速度：加速一阶响应；停车/制动按最大减速度 ----
        alim = cc.accel_max * dt
        if target_v <= 0.0:
            dv = max(-self.v, -alim)
        else:
            dv = (target_v - self.v) * dt / max(cc.speed_tau, 1e-3)
            dv = clamp(dv, -alim, alim)
        self.v = clamp(self.v + dv, 0.0, cc.max_speed)

        # ---- 自行车模型运动学积分（参考点 = 平台中心）----
        self.yaw_rate = self.v * math.tan(self.steer) / max(cc.wheelbase, 1e-3)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw = wrap_angle(self.yaw + self.yaw_rate * dt)

        # ---- 平台中心投影：弧长 u 单调增长，记录横向偏差 ----
        _, s_c, px, py = self.track.project(self.x, self.y, self.u)
        if s_c > self.u:
            self.u = s_c
        tx, ty = self.track.tangent(s_c)
        self.track_err = (-ty) * (self.x - px) + tx * (self.y - py)
        if abs(self.track_err) > self.max_track_err:
            self.max_track_err = abs(self.track_err)

        # ---- 到达终点线：开始制动，停稳后判定完成一圈 ----
        if not self._finish and self.u >= self.track.length - cc.start_offset:
            self._finish = True
        if self._finish:
            if self.v <= 0.005:
                self.v = 0.0
                self.yaw_rate = 0.0
                self.lap_done = True
                self.t_lap = self.time
                self._emit("lap_done", t_lap=round(self.time, 4))
            return

        # ---- 行进途中停车违规判定 ----
        if self.v < cc.stop_violation_speed:
            self._stop_timer += dt
            if self._stop_timer >= cc.stop_violation_time - 1e-9 and not self.stop_violation:
                self.stop_violation = True
                self._emit("car_stop_violation", u=round(self.u, 2))
        else:
            self._stop_timer = 0.0
