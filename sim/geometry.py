"""场地轨迹几何模型。

闭合轨迹（顺时针）：A → B → 上半圆 → C → D → 下半圆 → A
用弧长参数 s ∈ [0, L) 表示，s = 0 在 A 点，沿行进方向增加。

    s_B = 150                    (A→B 直道长度)
    s_C = 150 + 75π              (B→C 上半圆)
    s_D = 300 + 75π              (C→D 直道)
    L   = 300 + 150π ≈ 771.24    (D→A 下半圆回到 A)
"""

import math
from typing import Tuple


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def clamp_vec(x: float, y: float, vmax: float) -> Tuple[float, float]:
    m = math.hypot(x, y)
    if m > vmax and m > 1e-12:
        k = vmax / m
        return x * k, y * k
    return x, y


def dist(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(ax - bx, ay - by)


def wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class Track:
    """闭合黑色循线轨迹。"""

    def __init__(self, arena):
        self.arena = arena
        self.r = float(arena.arc_radius)
        self.cx = 0.5 * (arena.B[0] + arena.C[0])      # 半圆圆心 x = 225
        self.s_B = float(arena.B[1] - arena.A[1])      # 150
        self.s_C = self.s_B + math.pi * self.r
        self.s_D = self.s_C + float(arena.C[1] - arena.D[1])
        self.length = self.s_D + math.pi * self.r

    # ---- 弧长参数化 ----
    def point(self, s: float) -> Tuple[float, float]:
        a = self.arena
        s = s % self.length
        r = self.r
        if s < self.s_B:                               # A -> B 左侧直道
            return (a.A[0], a.A[1] + s)
        if s < self.s_C:                               # 上半圆 B -> C
            phi = math.pi - (s - self.s_B) / r
            return (self.cx + r * math.cos(phi), a.B[1] + r * math.sin(phi))
        if s < self.s_D:                               # C -> D 右侧直道
            return (a.C[0], a.C[1] - (s - self.s_C))
        phi = -(s - self.s_D) / r                      # 下半圆 D -> A
        return (self.cx + r * math.cos(phi), a.D[1] + r * math.sin(phi))

    def tangent(self, s: float) -> Tuple[float, float]:
        s = s % self.length
        if s < self.s_B:
            return (0.0, 1.0)
        if s < self.s_C:
            phi = math.pi - (s - self.s_B) / self.r
            return (math.sin(phi), -math.cos(phi))
        if s < self.s_D:
            return (0.0, -1.0)
        phi = -(s - self.s_D) / self.r
        return (math.sin(phi), -math.cos(phi))

    def heading(self, s: float) -> float:
        tx, ty = self.tangent(s)
        return math.atan2(ty, tx)

    def sample(self, ds: float = 4.0):
        """按弧长等间隔采样闭合折线（用于地面站绘图）。"""
        n = max(8, int(round(self.length / ds)))
        return [self.point(self.length * i / n) for i in range(n + 1)]

    def project(self, x: float, y: float, hint: float = 0.0) -> Tuple[float, float, float, float]:
        """把平面点投影到轨迹线上，返回 (距离, 弧长 s, 投影点 px, py)。

        弧长 s 取最接近 hint 的一圈展开值（hint ± L/2）；轨迹由两段直道与两段半圆
        组成，直道端点夹紧到 B/C/D/A 关节，因此点位于轨迹外侧时也能得到最近点。
        """
        a = self.arena
        cands = []
        # 左侧直道 A->B
        sy = y - a.A[1]
        if 0.0 <= sy <= self.s_B:
            cands.append((sy, a.A[0], a.A[1] + sy))
        # 右侧直道 C->D
        sy = a.C[1] - y
        if 0.0 <= sy <= (a.C[1] - a.D[1]):
            cands.append((self.s_C + sy, a.C[0], a.C[1] - sy))
        # 上半圆 B->C
        ang = math.atan2(y - a.B[1], x - self.cx)
        if 0.0 <= ang <= math.pi:
            s = self.s_B + self.r * (math.pi - ang)
            cands.append((s, self.cx + self.r * math.cos(ang), a.B[1] + self.r * math.sin(ang)))
        # 下半圆 D->A
        ang = math.atan2(y - a.D[1], x - self.cx)
        if -math.pi <= ang <= 0.0:
            s = self.s_D + self.r * (-ang)
            cands.append((s, self.cx + self.r * math.cos(ang), a.D[1] + self.r * math.sin(ang)))
        # 直道端点夹紧候选（越过关节或位于轨迹外侧）
        sy = clamp(y - a.A[1], 0.0, self.s_B)
        cands.append((sy, a.A[0], a.A[1] + sy))
        sy = clamp(a.C[1] - y, 0.0, a.C[1] - a.D[1])
        cands.append((self.s_C + sy, a.C[0], a.C[1] - sy))

        best = None
        half = self.length / 2.0
        for s0, px, py in cands:
            s = s0
            while s < hint - half:
                s += self.length
            while s > hint + half:
                s -= self.length
            d = math.hypot(x - px, y - py)
            if best is None or d < best[0]:
                best = (d, s, px, py)
        return best
