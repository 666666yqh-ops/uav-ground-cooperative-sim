"""把原项目根目录（含 sim/ 与 web/）加入 sys.path，供 ROS 2 包复用规则裁判与网页地面站。"""

import os
import sys
from pathlib import Path


def project_root() -> Path:
    env = os.environ.get("D_TASK_PROJECT_ROOT")
    if env:
        return Path(env)
    # .../ros2_ws/src/d_task_sim/d_task_sim/__init__.py -> 项目根 = parents[4]
    here = Path(__file__).resolve()
    for cand in (here.parents[4], Path.cwd(), Path.cwd().parent):
        if (cand / "sim" / "judge.py").is_file():
            return cand
    return here.parents[4]


_root = project_root()
if str(_root) not in sys.path:
    sys.path.insert(0, str(_root))
