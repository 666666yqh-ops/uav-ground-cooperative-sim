#!/usr/bin/env python3
"""2026 电赛 D 题《陆空协同无人机系统》仿真环境入口。

常用：
    python run.py                          # 启动网页地面站（抛投任务，参考控制器）
    python run.py --task land              # 启动网页地面站（动态起降任务）
    python run.py --controller myteam      # 使用 controllers/myteam.py
    python run.py --perception sensor      # 打开下视相机感知模型（视场 + 噪声）
    python run.py --headless               # 无界面快速跑完并打印评分报告
    python run.py --headless --task land --perception sensor --seed 7
    python run.py --autostart              # 打开页面后立即一键启动
"""

import argparse
import sys


def main(argv=None):
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass

    ap = argparse.ArgumentParser(
        description="2026 电赛 D 题 陆空协同无人机系统 · 仿真环境",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", choices=["throw", "land"], default="throw",
                    help="throw=任务一 抛投任务(60分) / land=任务二 动态起降任务(20分)")
    ap.add_argument("--controller", default="baseline",
                    help="baseline | idle | controllers/<name>.py 的名称 | .py 文件路径[:类名]")
    ap.add_argument("--perception", choices=["ideal", "sensor"], default="ideal",
                    help="ideal=直接获得真实目标状态；sensor=下视相机视场+噪声模型")
    ap.add_argument("--headless", action="store_true", help="无界面，加速跑完并输出评分报告")
    ap.add_argument("--autostart", action="store_true", help="启动后自动“一键启动”小车")
    ap.add_argument("--speed", type=float, default=1.0, help="网页地面站实时倍速")
    ap.add_argument("--seed", type=int, default=2026, help="随机种子（抛投扰动 / 传感器噪声）")
    ap.add_argument("--port", type=int, default=8765, help="地面站端口（占用则自动顺延）")
    ap.add_argument("--no-browser", action="store_true", help="不自动打开浏览器")
    ap.add_argument("--quiet", action="store_true", help="headless 模式只输出得分行")
    args = ap.parse_args(argv)

    from sim.session import SimSession
    sess = SimSession(task=args.task, controller=args.controller, perception=args.perception,
                      speed=args.speed, seed=args.seed)

    if args.headless:
        sess.start()
        while not sess.finished:
            sess.step()
        if args.quiet:
            sc = sess.snapshot()["score"]
            print("task=%s perception=%s seed=%d total=%.2f/%s"
                  % (args.task, args.perception, args.seed, sc["total"], sc["max"]))
        else:
            print(sess.report_text())
        return 0

    from sim.server import GroundStationServer
    srv = GroundStationServer(sess, port=args.port, autostart=args.autostart)
    srv.serve(open_browser=not args.no_browser)
    return 0


if __name__ == "__main__":
    sys.exit(main())
