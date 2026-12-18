"""仿真参数配置。

坐标约定（单位：cm / s / rad）
--------------------------------
* 场地：x ∈ [0, 400]（向右），y ∈ [0, 500]（向上），z 为离地高度（向上为正）。
* 原点：场地左下角（俯视图）。
* 航向角 heading：从 +x 轴逆时针为正（数学标准）。

几何依据官方赛题《陆空协同无人机系统（D 题）》图 1 / 图 2：
* 400cm × 500cm 场地，四周及顶部安全网（顶部高度不低于 250cm）。
* A(150,200) → B(150,350) → C(300,350) → D(300,200) → A，顺时针闭合黑色轨迹线；
  左侧直道 x=150，右侧直道 x=300，上/下半圆半径均为 75cm，线宽 2cm±0.2cm。
* A 点有一根 40cm 黑色横线作为出发标识；小车前端放在 A 点横线上。
* 起降点 H 圆心 (112.5,112.5)：外圆直径 75cm（圆心到场地左、下边界距离 75cm），
  内圆直径 50cm。
* 小车平台不超过 60cm×60cm，平台中心绘制直径 50cm 与 30cm 的两个同心黑色圆环及
  十字图案，线宽 2cm。
"""

from dataclasses import dataclass, field, asdict
from typing import Tuple


@dataclass
class ArenaConfig:
    width: float = 400.0
    height: float = 500.0
    ceiling_net: float = 250.0          # 顶部安全网高度（规则：不低于 250cm）
    line_width: float = 2.0             # 轨迹线 / 圆环线宽 2cm±0.2cm

    A: Tuple[float, float] = (150.0, 200.0)
    B: Tuple[float, float] = (150.0, 350.0)
    C: Tuple[float, float] = (300.0, 350.0)
    D: Tuple[float, float] = (300.0, 200.0)
    arc_radius: float = 75.0            # 上 / 下半圆半径
    start_line_len: float = 40.0        # A 点出发标识横线长度

    H: Tuple[float, float] = (112.5, 112.5)   # 起降点圆心
    H_outer_d: float = 75.0                   # 起降点外圆直径
    H_inner_d: float = 50.0                   # 起降点内圆直径


@dataclass
class CarConfig:
    """轮式循线小车（移动起降平台）。"""
    platform_size: float = 60.0         # 平台边长（规则上限 60cm×60cm）
    body_length: float = 60.0
    platform_top_z: float = 20.0        # 平台承载面离地高度
    target_inner_d: float = 30.0        # 平台中心内圈直径
    target_outer_d: float = 50.0        # 平台中心外圈直径

    max_speed: float = 70.0             # 最大线速度
    speed_tau: float = 0.12             # 速度响应时间常数
    accel_max: float = 150.0            # 加速度上限
    start_offset: float = 30.0          # 启动时平台中心位于 A 点沿轨迹逆向的距离（=车长/2，前端对齐 A 点横线）

    # ---- 循线小车真实运动学（自行车模型 + 转向执行机构）----
    wheelbase: float = 30.0             # 轴距（平台中心为参考点）
    max_steer_deg: float = 34.0         # 最大前轮转角
    steer_rate: float = 3.0             # 转向角速率上限 (rad/s)
    steer_tau: float = 0.06             # 转向执行机构一阶时间常数 (s)

    # ---- 前向循线传感器（车体前方单点，等价于前部线阵）----
    sensor_forward: float = 18.0        # 传感点位于平台中心前方距离 (cm)
    sensor_span: float = 6.0            # 传感器半宽：|横向偏差| 超过该值判丢线 (cm)
    sensor_sample_dt: float = 0.02      # 采样周期 (s)，50Hz
    sensor_latency: float = 0.02        # 量测传输/滤波滞后 (s)
    sensor_noise_e: float = 0.12        # 横向偏差量测噪声 (1σ, cm)
    sensor_noise_psi: float = 0.006     # 航向偏差量测噪声 (1σ, rad)
    line_lost_time: float = 0.3         # 连续丢线超过该时间则停车 (s)

    # “行进过程中不得停车”违规判定
    stop_violation_speed: float = 3.0   # 速度低于该值视为停车
    stop_violation_time: float = 0.5    # 持续该时间判定违规


@dataclass
class DroneConfig:
    """多旋翼无人机模型（速度指令 + 一阶响应 + 加速度限制）。"""
    max_speed_xy: float = 160.0         # 最大水平速度 cm/s
    max_speed_z: float = 110.0          # 最大垂直速度 cm/s
    max_accel_xy: float = 340.0         # 最大水平加速度 cm/s^2
    max_accel_z: float = 260.0          # 最大垂直加速度 cm/s^2
    vel_tau: float = 0.14               # 速度响应时间常数 s
    yaw_rate_max: float = 3.0           # 最大偏航角速度 rad/s
    yaw_tau: float = 0.20

    cruise_alt: float = 150.0           # 任务巡航高度 150±10cm
    cruise_tol: float = 10.0

    detach_vz_cmd: float = 5.0          # 起飞指令：vz 指令大于该值才离地 / 脱离平台
    soft_touch_vz: float = 25.0         # |触地垂直速度| 不超过该值视为“平稳”
    soft_touch_rel_xy: float = 25.0     # 触地时相对平台的水平速度上限（平稳）
    rough_touch_vz: float = 42.0        # 超过该值视为“硬着陆”，会弹跳且无法稳定停住

    # 抛投机构模型
    payload_eject_vz: float = -12.0     # 释放瞬间机构给的向下初速 cm/s
    payload_jitter_xy: float = 1.0      # 释放水平速度随机扰动（1σ, cm/s）
    payload_gravity: float = 980.0        # 重力加速度 cm/s^2
    payload_mass_g: float = 25.0        # 标称质量（规则：25±5g 软质物体）

    ceiling_z: float = 245.0            # 高度上限（顶部安全网）


@dataclass
class PerceptionConfig:
    """无人机对小车（平台靶标）的感知模型。

    ideal  : 直接给出真实状态（适合先把任务逻辑 / 控制算法调通）。
    sensor : 下视相机模型——仅当小车平台位于相机视场内才返回带噪声的测量值；
             视场地面半径 = max(0, z - 平台高度) * tan(半视场角)。
    """
    mode: str = "ideal"                 # "ideal" | "sensor"
    cam_half_fov_deg: float = 28.0      # 下视相机半视场角
    noise_base: float = 0.3             # 位置测量噪声 (cm)
    noise_per_cm: float = 0.005         # 随高度增长的噪声系数 (cm/cm)
    heading_noise: float = 0.03         # 航向测量噪声 (rad)
    vel_noise: float = 4.0              # 速度测量噪声 (cm/s)


@dataclass
class ScoringConfig:
    """评分判定阈值（分值拆分详见 docs/rules.md）。"""
    # 抛投任务 · 第(1)项
    vertical_takeoff_tol: float = 20.0   # 垂直起飞 / 爬升阶段相对 H 的最大水平偏移
    hover_radius: float = 15.0           # 悬停时相对 H 的水平偏差
    hover_speed_tol: float = 12.0        # 悬停稳定判定的速度上限
    hover_hold_time: float = 3.0         # 稳定悬停持续时间

    # 伴飞判定
    escort_radius: float = 30.0          # 无人机与平台中心最大水平距离
    escort_rel_speed_tol: float = 15.0   # 相对平台最大速度差
    escort_form_time: float = 1.0        # 持续满足该条件视为“形成伴飞”

    # 抛投落点（相对平台中心）
    hit_radius: float = 15.0             # Ø30 内圈 → 命中
    ring_radius: float = 25.0            # Ø50 外圈
    # 平台角点半径 = platform_size/2*sqrt(2) 自动计算

    # 返航
    above_h_radius: float = 15.0         # 视为“到达起降点上方”的水平半径
    return_alt_grace: float = 0.5        # 抛投后允许的姿态过渡时间
    climb_recover_max: float = 3.0       # 从平台起飞后恢复巡航高度的时间上限

    # 任务时限
    task1_time_limit: float = 90.0
    task2_toB_limit: float = 15.0
    task2_fast_land: float = 25.0        # 平台降落用时 ≤ 该值得满分
    task2_mid_land: float = 35.0         # 平台降落用时 ≤ 该值得部分分
    task2_stay_time: float = 5.0         # 在平台上停留时间
    platform_land_radius: float = 25.0   # 平台上“稳定降落”的位置容差

    # 处罚
    ground_touch_penalty: float = 1.0    # 飞行期间触地扣分
    recover_time_limit: float = 5.0      # 触地后恢复飞行时限

    max_task_time: float = 91.0          # 仿真最长时长（90s 时限 + 少量余量）


@dataclass
class PayloadConfig:
    gravity: float = 980.0
    mass_g: float = 25.0


@dataclass
class SimConfig:
    arena: ArenaConfig = field(default_factory=ArenaConfig)
    car: CarConfig = field(default_factory=CarConfig)
    drone: DroneConfig = field(default_factory=DroneConfig)
    perception: PerceptionConfig = field(default_factory=PerceptionConfig)
    scoring: ScoringConfig = field(default_factory=ScoringConfig)
    payload: PayloadConfig = field(default_factory=PayloadConfig)
    seed: int = 2026
    controller: str = "baseline"

    def to_dict(self):
        return asdict(self)
