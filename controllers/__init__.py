"""参赛队自定义控制器目录。

在 controllers/ 下新建 myteam.py，定义：

    from controllers.base import BaseController, Command

    class Controller(BaseController):
        def reset(self):
            ...
        def compute(self, obs):
            cmd = Command()
            ...
            return cmd

然后运行： python run.py --controller myteam
"""

from .base import BaseController, Command, Observation, IdleController, load_controller
from .baseline import BaselineController

__all__ = ["BaseController", "Command", "Observation", "IdleController",
           "BaselineController", "load_controller"]
