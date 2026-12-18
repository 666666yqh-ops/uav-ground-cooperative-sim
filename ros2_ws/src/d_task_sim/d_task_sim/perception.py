"""下视相机感知：在 Gazebo 实际渲染的 320x240 相机图像中检测小车平台的黑色同心环+十字靶标。

相机安装与投影（经真值帧回归标定，见 docs/ros2_gazebo_integration.md）：
* 相机安装在 base_link，机体系偏移 (0.05, 0, -0.03)m，光轴沿机体 -z（正下方）；
* 机体水平时：图像上方 = 机体 +x（前），图像左方 = 机体 +y（左）；
* 像距 fx≈fy≈430px（相机实际渲染视场约 41°，与 camera_info 标称 56° 不一致，以实测定标为准）；
* 对像素 (u,v) 构造机体系射线，经机体姿态旋转到世界系后与平台顶面 z=platform_top_z 求交，
  得到平台中心世界坐标（完整考虑无人机 roll/pitch/yaw 倾斜）；
* 观测链路含相机渲染/传输延迟（约 0.05s），滤波时按延迟做前向补偿；
* 位置/速度估计采用常速度卡尔曼滤波，避免差分速度放大观测噪声。

仅当平台靶标位于相机视场内且黑色图案完整可见时才会检出（丢出视场即丢失）。
"""

import math
import random

import cv2
import numpy as np


class CameraPerception:
    def __init__(self, half_fov_deg=28.0, width=320, height=240,
                 fx=430.0, fy=430.0, cx=160.0, cy=120.0,
                 latency=0.05, sigma_a=6.0, meas_std=3.5,
                 cam_offset_body=(0.05, 0.0, -0.03), platform_top_z=0.20,
                 noise_cm=0.5, seed=2026):
        self.width = int(width)
        self.height = int(height)
        self.fx = float(fx)
        self.fy = float(fy)
        self.cx = float(cx)
        self.cy = float(cy)
        self.latency = float(latency)
        self.sigma_a = float(sigma_a)
        self.meas_std = float(meas_std)
        self.cam_offset_body = tuple(float(v) for v in cam_offset_body)
        self.platform_top_z = float(platform_top_z)
        self.noise_cm = float(noise_cm)
        self.half_fov_deg = float(half_fov_deg)   # 仅保留兼容字段
        self.rng = random.Random(seed)
        self.reset()

    # ------------------------------------------------------------------ 跟踪器
    def reset(self):
        self.x = None              # 状态 [x, y, vx, vy]（cm / cm/s），位于当前时刻
        self.P = None              # 4x4 协方差
        self.state_t = None        # 状态对应时刻
        self.est = None            # 兼容旧接口的 [x,y,vx,vy] 列表
        self.last_detect_t = -1e9
        self.visible = False
        self.last_px = None
        self.last_meas = None
        self.frames = 0
        self.detections = 0

    def _set_est(self):
        self.est = None if self.x is None else [float(v) for v in self.x]

    def _kf_predict(self, dt):
        if self.x is None:
            return
        dt = max(0.0, float(dt))
        if dt <= 0.0:
            return
        F = np.eye(4)
        F[0, 2] = dt
        F[1, 3] = dt
        q = self.sigma_a * self.sigma_a
        Q = q * np.array([
            [dt ** 3 / 3.0, 0.0, dt ** 2 / 2.0, 0.0],
            [0.0, dt ** 3 / 3.0, 0.0, dt ** 2 / 2.0],
            [dt ** 2 / 2.0, 0.0, dt, 0.0],
            [0.0, dt ** 2 / 2.0, 0.0, dt],
        ])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self._set_est()

    def set_ideal(self, x_cm, y_cm, vx_cms, vy_cms, now):
        """理想感知（对照/调试）：直接给出平台真实位置与速度，忽略相机噪声与视场。"""
        self.frames += 1
        self.detections += 1
        self.visible = True
        self.last_detect_t = now
        self.last_meas = (float(x_cm), float(y_cm))
        self.x = np.array([float(x_cm), float(y_cm), float(vx_cms), float(vy_cms)])
        self.P = np.eye(4) * 0.25
        self._set_est()
        return True

    def predict(self, now, dt):
        if self.x is None:
            return
        self._kf_predict(dt)
        self.state_t = now
        if now - self.last_detect_t > 6.0:
            self.x = None
            self.P = None
            self.state_t = None
            self.est = None
            self.visible = False

    def active(self, now, max_age=1.0):
        return self.x is not None and (now - self.last_detect_t) <= max_age

    def estimate(self):
        if self.x is None:
            return None
        return (float(self.x[0]), float(self.x[1]), float(self.x[2]), float(self.x[3]))

    # ------------------------------------------------------------------ 图像检测
    def detect(self, frame_rgb):
        """返回靶标中心像素 (u, v) 或 None。frame_rgb: HxWx3 uint8。"""
        if frame_rgb is None or frame_rgb.shape[0] != self.height or frame_rgb.shape[1] != self.width:
            return None
        a = frame_rgb.astype(np.int32)          # 必须用 int32：255*256 超出 int16 上限会溢出回绕
        gray = (a[:, :, 0] * 77 + a[:, :, 1] * 150 + a[:, :, 2] * 29) >> 8
        mask = (gray < 85).astype(np.uint8)
        k3 = np.ones((3, 3), np.uint8)
        m = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k3)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k3)
        num, labels, stats, _ = cv2.connectedComponentsWithStats(m, 8)
        best = None
        best_score = -1e18
        for i in range(1, num):
            x, y, bw, bh, area = stats[i]
            if bw < 24 or bh < 24:
                continue
            # 要求靶标完整位于画面内（贴边截断时质心偏移大，不用于定位）
            if x <= 1 or y <= 1 or x + bw >= self.width - 1 or y + bh >= self.height - 1:
                continue
            aspect = bw / float(bh)
            if aspect < 0.82 or aspect > 1.22:      # 靶标（外环+十字）包围盒近似正方形
                continue
            extent = area / float(bw * bh)
            if extent < 0.16:                        # 起降点 H 双环 extent≈0.11，平台靶标≈0.24
                continue
            x0, y0 = max(0, x), max(0, y)
            x1, y1 = min(self.width, x + bw), min(self.height, y + bh)
            sub = (labels[y0:y1, x0:x1] == i) & (mask[y0:y1, x0:x1] > 0)
            ys, xs = np.nonzero(sub)
            if len(xs) < 30:
                continue
            cu = x0 + float(xs.mean())
            cv_ = y0 + float(ys.mean())
            # 中心十字判别：质心 ±12% 包围盒范围内应有十字黑线穿过（H 双环中心为白，占比≈0）
            hw = max(3, int(round(0.12 * bw)))
            hh = max(3, int(round(0.12 * bh)))
            cx0, cx1 = max(0, int(round(cu)) - hw), min(self.width, int(round(cu)) + hw + 1)
            cy0, cy1 = max(0, int(round(cv_)) - hh), min(self.height, int(round(cv_)) + hh + 1)
            csub = m[cy0:cy1, cx0:cx1]
            if csub.size == 0 or float(csub.mean()) < 0.08:
                continue
            # 越靠近图像中心、面积越大越可能是平台靶标
            score = -math.hypot(cu - self.width / 2.0, cv_ - self.height / 2.0) + 0.02 * min(area, 4000)
            if score > best_score:
                best_score = score
                best = (cu, cv_)
        return best

    # ------------------------------------------------------------------ 投影反算
    def pixel_to_platform(self, u, v, drone_x_m, drone_y_m, drone_z_m, R):
        """像素 (u,v) → 平台顶面世界坐标 (m)。R 为机体→世界的 3x3 旋转矩阵（嵌套序列）。"""
        Rm = np.asarray(R, dtype=float).reshape(3, 3)
        cam_b = np.array(self.cam_offset_body, dtype=float)
        cam_w = np.array([drone_x_m, drone_y_m, drone_z_m]) + Rm @ cam_b
        h = cam_w[2] - self.platform_top_z
        if h < 0.08:
            return None
        # 像素偏移 → 机体系射线（光轴 -z，图像右 = -y，图像下 = -x）
        su = (float(u) - self.cx) / self.fx
        sv = (float(v) - self.cy) / self.fy
        ray_b = np.array([-sv, -su, -1.0])
        ray_w = Rm @ ray_b
        if ray_w[2] >= -1e-6:
            return None
        t = (self.platform_top_z - cam_w[2]) / ray_w[2]
        if t <= 0.0:
            return None
        hit = cam_w + t * ray_w
        return float(hit[0]), float(hit[1])

    # ------------------------------------------------------------------ 主入口
    def update_from_frame(self, frame_rgb, drone_x_cm, drone_y_cm, drone_z_m, R, now):
        """处理一帧真实相机图像，更新平台中心世界坐标估计（cm）。

        drone_x_cm/drone_y_cm/drone_z_m：渲染时刻无人机 base_link 位置（cm, cm, m）
        R：机体→世界旋转矩阵 3x3（嵌套序列）
        """
        self.frames += 1
        px = self.detect(frame_rgb)
        if px is None:
            self.visible = False
            return False
        hit = self.pixel_to_platform(px[0], px[1], drone_x_cm / 100.0, drone_y_cm / 100.0, drone_z_m, R)
        if hit is None:
            self.visible = False
            return False
        mx = hit[0] * 100.0 + self.rng.gauss(0.0, self.noise_cm)
        my = hit[1] * 100.0 + self.rng.gauss(0.0, self.noise_cm)

        self.detections += 1
        self.visible = True
        self.last_px = px
        self.last_meas = (mx, my)
        if self.x is None:
            r0 = self.meas_std
            self.x = np.array([mx, my, 0.0, 0.0])
            self.P = np.diag([r0 * r0, r0 * r0, 400.0, 400.0])
        else:
            # 上一帧后已逐 tick 预测，这里合并极短的剩余 dt
            dt_rem = now - self.state_t if self.state_t is not None else 0.0
            if dt_rem > 0.0:
                self._kf_predict(dt_rem)
            # 观测对应 (now - latency) 时刻的平台位置：补偿到当前时刻
            zx = mx + self.x[2] * self.latency
            zy = my + self.x[3] * self.latency
            H = np.zeros((2, 4))
            H[0, 0] = 1.0
            H[1, 1] = 1.0
            Rm = np.eye(2) * (self.meas_std ** 2)
            S = H @ self.P @ H.T + Rm
            K = self.P @ H.T @ np.linalg.inv(S)
            inn = np.array([zx - self.x[0], zy - self.x[1]])
            self.x = self.x + K @ inn
            self.P = (np.eye(4) - K @ H) @ self.P
            sp = math.hypot(self.x[2], self.x[3])
            if sp > 40.0:
                k = 40.0 / sp
                self.x[2] *= k
                self.x[3] *= k
        self.state_t = now
        self.last_detect_t = now
        self._set_est()
        return True
