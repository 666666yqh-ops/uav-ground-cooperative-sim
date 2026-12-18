"""控制器扩展接口：参赛队只需实现 `compute(obs) -> Command`。"""

from dataclasses import dataclass, field
from typing import Optional


@dataclass
class Observation:
    """每个控制周期（50Hz）提供给机载控制器的观测量。"""
    task: str                 # "throw" 抛投任务 | "land" 动态起降任务
    time: float               # 自小车“一键启动”起的仿真时间 (s)，未启动时为 0
    dt: float                 # 控制周期 (s)
    started: bool             # 是否已收到小车启动指令
    finished: bool            # 任务是否已结束
    own: dict = field(default_factory=dict)
    # own 字段: x, y, z, vx, vy, vz, yaw, airborne, attached, landed_on
    target: Optional[dict] = None
    # target（对小车平台的感知结果）:
    #   x, y, vx, vy, speed, heading
    #   ideal  模式：始终为真实值
    #   sensor 模式：仅下视相机可见时给出带噪声测量，否则为 None
    payload: str = "carried"  # carried | falling | rest_car | rest_ground
    car_visible: bool = False


@dataclass
class Command:
    """控制器输出指令（世界坐标系）。"""
    vx: float = 0.0           # 期望水平速度 x (cm/s)
    vy: float = 0.0           # 期望水平速度 y (cm/s)
    vz: float = 0.0           # 期望垂直速度 (+向上, cm/s)；> 5 时从地面/平台起飞
    yaw_rate: float = 0.0     # 期望偏航角速度 (rad/s)
    car_speed: float = 0.0    # 期望小车线速度 (cm/s)，0 表示不动
    release: bool = False     # True 触发抛投（物资在机且在空中时生效一次）


class BaseController:
    name = "base"

    def __init__(self, cfg=None):
        self.cfg = cfg
        self.reset()

    def reset(self):
        """任务重开时调用，复位内部状态机。"""
        pass

    def compute(self, obs: Observation) -> Command:
        raise NotImplementedError


# --------------------------------------------------------------------------- 小车统一速度规划
# 离线仿真（run.py / SimSession）与 Gazebo 节点（BridgeSession / DTaskNode）共用同一规划：
#   任务一（throw）：匀速 13 cm/s（B 点约 13.9s，小车一圈约 59.5s，为 PX4 伴飞留时序余量）；
#   任务二（land） ：前 6.6s 冲刺 30 cm/s（B 点约 6.1s ≤ 15s），之后 16 cm/s（一圈约 42.7s）。
# 控制器可在 compute() 中通过 Command.car_speed 覆盖默认规划（Gazebo 节点同样生效）。
CAR_SPEED_TASK1 = 13.0
CAR_SPEED_TASK2_FAST_UNTIL = 6.6
CAR_SPEED_TASK2_FAST = 30.0
CAR_SPEED_TASK2_SLOW = 16.0


def default_car_speed(task, t):
    """默认小车线速度指令 (cm/s)，t 为任务启动后的时间 (s)。"""
    if task == "land":
        return CAR_SPEED_TASK2_FAST if t < CAR_SPEED_TASK2_FAST_UNTIL else CAR_SPEED_TASK2_SLOW
    return CAR_SPEED_TASK1


class IdleController(BaseController):
    """什么都不做（用于观察超时 / 0 分场景）。"""
    name = "idle"

    def compute(self, obs: Observation) -> Command:
        return Command()


# --------------------------------------------------------------------------- 加载器
import importlib
import importlib.util
import os
import sys

CONTROLLERS_DIR = os.path.dirname(os.path.abspath(__file__))


def _pick_class(mod, cls_name=None):
    if cls_name:
        return getattr(mod, cls_name)
    if hasattr(mod, "Controller"):
        return getattr(mod, "Controller")
    for v in vars(mod).values():
        if isinstance(v, type) and issubclass(v, BaseController) and v not in (BaseController, IdleController):
            return v
    raise ValueError("模块 %r 中未找到控制器类（需定义 Controller 或继承 BaseController）" % mod.__name__)


def load_controller(spec: str, cfg) -> BaseController:
    """加载控制器。

    spec 支持：
      * "baseline" / "idle"                 内置控制器
      * "myteam"                            加载 controllers/myteam.py
      * "path/to/my_controller.py"          加载任意文件
      * "...py:ClassName" 或 "myteam:ClassName"  指定类名（默认找 Controller）
    """
    spec = spec or "baseline"
    if spec == "idle":
        return IdleController(cfg)
    if spec == "baseline":
        from .baseline import BaselineController
        return BaselineController(cfg)

    cls_name = None
    target = spec
    if ":" in spec:
        head, tail = spec.rsplit(":", 1)
        # 避免把 Windows 盘符（如 C:\xxx.py）误当作 “文件:类名” 分隔
        if len(head) > 1 and ("/" not in tail and "\\" not in tail):
            target, cls_name = head, tail

    if target.endswith(".py") and os.path.isfile(target):
        modname = "custom_controller_" + str(abs(hash(os.path.abspath(target))))
        mspec = importlib.util.spec_from_file_location(modname, target)
        mod = importlib.util.module_from_spec(mspec)
        sys.modules[modname] = mod
        mspec.loader.exec_module(mod)
        return _pick_class(mod, cls_name)(cfg)

    cand = os.path.join(CONTROLLERS_DIR, target + ".py")
    if os.path.isfile(cand) and "/" not in target and "\\" not in target:
        mod = importlib.import_module("controllers." + target)
        return _pick_class(mod, cls_name)(cfg)

    mod = importlib.import_module(target)
    return _pick_class(mod, cls_name)(cfg)
