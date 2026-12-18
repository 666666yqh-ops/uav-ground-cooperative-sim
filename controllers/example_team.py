"""示例：参赛队自定义控制器骨架（演示接口，不是完整解）。

运行：
    python run.py --controller example_team --task throw
    python run.py --headless --controller example_team --task throw

行为：小车匀速 20cm/s 行进；无人机起飞并在起降点 H 上方维持 150cm 悬停
（可拿到“垂直起飞爬升”和“悬停 3s”两项分，后续伴飞 / 抛投 / 返航由你补全）。
"""

from controllers.base import BaseController, Command


class ExampleTeamController(BaseController):
    name = "example_team"

    def __init__(self, cfg=None):
        self.H = (112.5, 112.5)
        self.A = (150.0, 200.0)
        self.cruise = 150.0
        if cfg is not None:
            self.H = (float(cfg.arena.H[0]), float(cfg.arena.H[1]))
            self.A = (float(cfg.arena.A[0]), float(cfg.arena.A[1]))
            self.cruise = cfg.drone.cruise_alt
        super().__init__(cfg)

    def reset(self):
        self._hover_time = 0.0

    def compute(self, obs):
        cmd = Command()
        # 1) 小车速度规划：启动后保持匀速（每圈约 38.6s）
        if obs.started:
            cmd.car_speed = 20.0
        if not obs.started or obs.finished:
            return cmd

        own = obs.own
        x, y, z = own["x"], own["y"], own["z"]
        hx, hy = self.H

        # 2) 高度 P 控制：目标 150cm（远低于目标时自然饱和到 80cm/s 爬升）
        vz = 2.2 * (self.cruise - z)
        vz = max(-110.0, min(80.0, vz))

        # 3) 水平定点 P 控制：保持在 H 上方
        cmd.vx = 2.2 * (hx - x)
        cmd.vy = 2.2 * (hy - y)
        cmd.vz = vz

        # 4) 想继续做任务时，可用 obs.target 获取小车平台估计：
        #    tgt = obs.target            # ideal 恒有；sensor 仅相机可见时非 None
        #    if tgt is not None:
        #        # 例：飞到平台正上方并 1:1 跟随
        #        cmd.vx = tgt["vx"] + 2.2 * (tgt["x"] - x)
        #        cmd.vy = tgt["vy"] + 2.2 * (tgt["y"] - y)
        #        cmd.release = True      # 满足条件时触发一次抛投
        return cmd
