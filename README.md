# 陆空协同无人机系统 · 仿真环境（2026 电赛 D 题）

面向 **2026 年全国大学生电子设计竞赛赛区赛（TI 杯）D 题《陆空协同无人机系统》** 的本地仿真环境：
按官方场地图纸 1:1 还原 400×500cm 场地、顺时针循线轨迹与起降点 H；仿真多旋翼无人机、循线小车（移动起降平台）、25g 软质抛投物；实现官方“抛投任务（60 分）”与“动态起降任务（20 分）”的流程判定与实时评分；自带浏览器版**无线地面站**（2D 俯视图 + 高度剖面 + 状态文字 + 实时得分 + 事件日志）；并提供一个拿满分的**参考控制器**供对照学习。

**零第三方依赖**：仅用 Python 标准库（Python ≥ 3.9 即可；本机 3.11 测试通过）。

---

## 1. 快速开始

```bash
# 在项目根目录
python run.py                      # 启动地面站（任务一 · 抛投任务，参考控制器，1× 实时）
python run.py --task land          # 任务二 · 动态起降任务
python run.py --perception sensor  # 打开下视相机感知（视场限制 + 噪声），只靠机载传感器
python run.py --speed 2            # 2 倍速
python run.py --port 8800          # 指定端口（默认 8765，被占用会自动顺延）
python run.py --no-browser         # 不自动打开浏览器

# 无界面加速跑完并打印评分报告（用于快速回归 / 对比控制器）
python run.py --headless                          # 抛投任务 → 60 / 60
python run.py --headless --task land              # 动态起降任务 → 20 / 20
python run.py --headless --task throw --perception sensor --seed 7
python run.py --headless --task land --controller idle     # 观察 0 分 / 超时报告

# 单元测试（28 项）
python -m unittest discover -s tests
```

启动后浏览器会自动打开 `http://127.0.0.1:8765/`；点击 **「一键启动」** 开始任务（或 `--autostart` 自动启动）。

## 2. 命令行参数

| 参数 | 说明 |
|------|------|
| `--task throw\|land` | `throw` 任务一抛投（上限 60）；`land` 任务二动态起降（上限 20） |
| `--controller <spec>` | `baseline`（默认参考解）；`idle`（不动作，观察 0 分/超时）；`myteam`（加载 `controllers/myteam.py`）；任意文件路径 `path/to/x.py` 或 `path/to/x.py:ClassName` |
| `--perception ideal\|sensor` | `ideal` 直接获得真实目标状态；`sensor` 下视相机模型（视场 + 噪声，丢失时 `target=None`） |
| `--headless` | 不开界面，按 200Hz 物理步直接跑到结束并输出文本报告；`--quiet` 只输出一行得分 |
| `--autostart` | 启动会话后立即“一键启动” |
| `--speed <x>` | 网页地面站实时倍速（0.1–8，默认 1.0；界面按钮 0.5/1/2/4×） |
| `--seed <int>` | 随机种子（抛投扰动 / 传感器噪声 / 无线扰动扩展），默认 2026 |
| `--port` / `--no-browser` | 服务端口 / 不自动打开浏览器 |

`--headless` 模式下得分行：`task=throw perception=ideal seed=2026 total=60.00/60`。

## 3. 地面站界面

- **俯视图（左）**：真实比例 400×500cm 场地；黑色 2cm 轨迹线、A 点 40cm 起始横线、A/B/C/D 点、H 双圆（Ø75/Ø50）；蓝色小车平台（60×60，车头三角，Ø50/Ø30 同心环 + 十字，随航向旋转）；橙色四旋翼无人机（含高度标签 `z=…cm`、航迹、虚线相机视场圈）；红色抛投物（下落轨迹、落点标记与偏差）；伴飞时绿色虚线连接无人机与平台。
- **高度剖面（左下）**：高度刻度 0–250cm；绿色带 = 150±10cm 巡航高度；小车平台 0–20cm；无人机、物资实时高度。
- **控制区**：一键启动 / 重开 / 暂停·继续 / 任务切换（重开会重置该任务）/ 倍速。
- **状态区**：大字状态文本（待命、起飞爬升、悬停 x/3.0s、巡航接近小车、伴飞、抛投、物资下落、巡航返航、下降降落、已降落起降点…），任务计时器与关键节点胶囊（到 B、到 D、落点偏差、降落 H、小车完成、平台停留进度等）。
- **评分卡**：实时得分 / 满分、进度条、9 条（抛投）或 6 条（动态起降）子项得分与判定细节、扣分与备注。
- **遥测 & 事件日志**：无人机 / 小车 / 物资关键量；按时间倒序的事件流（绿色=达标、黄色=警告、红色=扣分/失败、蓝色=小车节点）。

## 4. 自定义控制器（参赛队算法接入）

在 `controllers/` 下新建 `myteam.py`（参考 `controllers/example_team.py`）：

```python
from controllers.base import BaseController, Command

class Controller(BaseController):
    name = "myteam"

    def reset(self):            # 重开时复位内部状态机
        self.phase = "idle"

    def compute(self, obs):     # 50Hz 调用，返回世界系速度指令
        cmd = Command()
        if obs.started:
            cmd.car_speed = 20.0            # 小车目标线速度 cm/s
        if not obs.started or obs.finished:
            return cmd
        own = obs.own                       # 无人机自身状态（自定位）
        tgt = obs.target                    # 小车平台估计：dict 或 None（sensor 丢失时）
        x, y, z = own["x"], own["y"], own["z"]
        hx, hy = 112.5, 112.5               # H 点
        # 例：起飞并悬停在 H 上方 150cm
        cmd.vx = 2.2 * (hx - x)
        cmd.vy = 2.2 * (hy - y)
        cmd.vz = max(-110.0, min(80.0, 2.2 * (150.0 - z)))   # vz>5 且在地面/平台时自动起飞
        return cmd
```

运行：`python run.py --controller myteam`；或指定文件/类名：`python run.py --controller controllers/myteam.py:Controller`。

ROS 2/Gazebo 节点同样支持（`CONTROLLER=myteam bash src/d_task_sim/scripts/run_sim.sh throw`）：控制器的 `Command` 会换算为 PX4 速度指令，`car_speed` 直接驱动同一 `LineCar` 模型；`CONTROLLER=px4_offboard`（默认）使用节点内置飞手。外部控制器需自行补偿 PX4 速度环约 0.15–0.5s 的滞后（离线参考解 `baseline` 未针对该滞后调参，Gazebo 中不保证满分）。

### `Observation`（每 0.02s 一次）

| 字段 | 类型 | 含义 |
|------|------|------|
| `task` | `"throw" \| "land"` | 当前任务 |
| `time` | float | 自“一键启动”起的仿真时间 s（未启动为 0） |
| `dt` | float | 控制周期 0.02s |
| `started` / `finished` | bool | 是否已一键启动 / 任务是否已结束 |
| `own` | dict | `x, y, z`（z 为起落架底部高度，地面 0、平台上=20）、`vx, vy, vz`、`yaw`、`airborne`、`attached`、`landed_on`（`"ground" \| "car" \| None`） |
| `target` | dict \| None | 对小车平台的感知估计：`x, y, vx, vy, speed, heading`。`ideal` 恒有；`sensor` 仅当平台位于下视相机视场内才非 None |
| `payload` | str | `carried \| falling \| rest_car \| rest_ground` |
| `car_visible` | bool | 相机是否看到平台 |

### `Command`（控制器输出）

| 字段 | 默认 | 含义 |
|------|------|------|
| `vx, vy` | 0 | 期望世界系水平速度 cm/s（实际响应受一阶滞后、加速度 ≤340cm/s²、限速 160cm/s 约束） |
| `vz` | 0 | 期望垂直速度 cm/s（+向上）；落在地面/平台上时 `vz>5` 即起飞 / 脱离平台；限速 110cm/s |
| `yaw_rate` | 0 | 期望偏航角速度 rad/s |
| `car_speed` | 0 | 期望小车线速度 cm/s（0–70；经真实循线模型：速度一阶响应 + 加速度限制，前向传感器 + 纯追踪循线，丢线停车；到终点自动制动停稳） |
| `release` | False | True 触发一次抛投（仅物资在机且无人机在空中时生效） |

**约定与提示**

- 控制器必须“非阻塞、确定性”地返回；不要直接读写 `sim` 内部状态（相当于真实机载电脑只能拿到传感器/自身状态）。
- 重开时 `reset()` 会被调用；加载时以 `cfg: SimConfig` 构造（`__init__(self, cfg=None)` 即可，参考 `example_team.py`）。
- 任务判定规则与阈值见 `docs/rules.md`。
- `sensor` 模式下目标丢失后 `obs.target` 为 `None`，需要自己航位推算或按轨迹搜索（参考 `controllers/baseline.py: _update_est / _next_search_wp`）。
- 抛投物脱离时**继承无人机水平速度**；因此与小车同速伴飞时，无人机位于平台正上方释放即可命中中心（若无人机悬停不动释放，则需按 `v_car * sqrt(2h/g)` 预先提前量，约为 150cm 高度、18cm/s 时的 9cm）。

## 5. 仿真建模

| 对象 | 模型 | 关键参数（`sim/config.py`） |
|------|------|------------------------------|
| 场地/轨迹 | 精确几何：两段 150cm 直道（x=150 / x=300）+ 上/下半圆 r=75（圆心 (225,350)/(225,200)），总长 771.24cm；弧长参数化 `Track` | `ArenaConfig` |
| 小车 | **真实循线模拟**（`sim/car.py: LineCar`）：自行车运动学（轴距 30cm，ω=v·tanδ/L）+ 前向 18cm 单点循线传感器（50Hz、20ms 滞后、高斯噪声、±6cm 线宽，丢线 >0.3s 停车）；转向执行机构一阶 τ=0.06s、角速率 3rad/s、最大转角 34°；车载纯追踪（pure pursuit）控制器按传感点投影偏差打角，圆弧/直道衔接处真实偏转与回正（稳态中心偏差约 0.4cm，圆弧前轮转角约 ±22°）；驱动速度一阶响应（τ=0.12s、加速度上限 150cm/s²、最高 70cm/s），停车按最大减速度制动；启动时中心在 A 点逆向 30cm（车头贴 A 点横线）；中心投影弧长到终点（一圈）自动减速停稳后记完成；途中 v<3cm/s 持续 0.5s 判停车违规 | `CarConfig` |
| 无人机 | 3 自由度平动 + 偏航：速度指令 → 一阶滞后（τ=0.14s）→ 加速度/速度限幅；离地起飞/离台阈值 `vz>5`；边界/高度 245cm 安全网钳位 | `DroneConfig` |
| 平台接触 | 下降穿越 z=20cm 且水平位于 60×60 平台内：`|vz|≤25 且相对平台水平速度≤25` → 平稳附着（软着陆）；`25<|vz|≤42` → 附着但非平稳；`|vz|>42` → 硬着陆弹跳 | `DroneConfig` |
| 地面接触 | z 到 0：记录触地垂直速度与距 H 距离；由裁判判定“计划内降落 H”或“飞行期间触地扣分” | `World._step_drone` |
| 抛投物 | 释放瞬间 `v = v_drone + N(0,1cm/s) 水平扰动 + (−12cm/s) 向下初速`；之后自由落体 g=980cm/s²；穿越 z=20cm 且落在平台内 → 停于平台并随平台移动，记录距中心偏差 d；否则落到地面 | `DroneConfig.payload_*` / `World._step_payload` |
| 感知 | `ideal`：真实状态；`sensor`：视场半径 = `max(0, z−20)·tan28°`（150cm 高约 69cm），位置噪声 σ=0.3+0.005z cm，速度噪声 4cm/s，航向噪声 0.03rad，不可见返回 None | `PerceptionConfig` |
| 时间步 | 物理 0.005s（200Hz），控制 0.02s（50Hz）；地面站按真实时间×倍速驱动 | `sim/session.py` |

规则打分与阈值详见 [`docs/rules.md`](docs/rules.md)。

## 6. 参考解（`controllers/baseline.py`）验证结果

| 任务 | 感知 | 种子 | 总分 | 关键时序 |
|------|------|------|------|----------|
| 抛投 60 | ideal | 2026 / 1 / 2 / 3 / 7 | **60 / 60**（全部） | 到 B 13.98s；抛投 7.82s（偏差 2.2cm）；落 H 15.48s；小车完成 59.54s |
| 抛投 60 | sensor | 2026 / 1 / 2 / 3 / 7 | **60 / 60**（全部） | 含相机视场限制与量测噪声，全部满分 |
| 动态起降 20 | ideal | 2026 / 1 / 2 / 3 / 7 | **20 / 20**（全部） | 到 B 6.15s；平台降落 8.15s（偏差 0.4cm）；停留 5s；返航落 H 23.12s；小车完成 42.70s |
| 动态起降 20 | sensor | 2026 / 1 / 2 / 3 / 7 | **20 / 20**（全部） | 含相机视场限制与量测噪声，全部满分 |
| 空控制器 idle | ideal | 2026 | 0 / 60、0 / 20 | 91s 超时结束 + 停车违规 0 分 |

参考解思路：
- 高度 P 控制 150cm（远低于目标时饱和 80cm/s 爬升，线性区自然减速，几乎无超调）；
- 抛投任务：起飞→稳定悬停 3.45s→P 控制+小车速度前馈飞至平台中心上方→满足误差释放→继续同速伴飞 1.35s（保证伴飞窗口 ≥1s 且起点早于 B）→保持 150cm 返回 H 上方→两段下降（-55 / -20cm/s）平稳落 H；
- 动态起降：起飞→（sensor 丢失时沿轨迹搜索）→追到平台上方→两段下降（-60 / -18cm/s）并在水平方向带小车速度前馈；
- 小车速度规划 `controllers.base.default_car_speed`：任务一 13cm/s 匀速（到 B 约 13.9s，一圈约 59.5s，远低于 90s 时限）；任务二前 6.6s 30cm/s（到 B 约 6.1s）后 16cm/s（一圈约 42.7s）。参考解 `baseline` 在 `compute()` 中以 `Command.car_speed` 显式写入该规划，Gazebo 内置 `px4_offboard` 路径直接调用同一函数；自定义 `controllers/*` 必须自行设置 `Command.car_speed`（默认 0，小车不动）。

**ROS 2/Gazebo 实测（2026-12-18，第 7 版，`PERCEPTION=camera`、`GUI=1`、`CONTROLLER=px4_offboard`，同一进程连续运行）**：

- 连续 8 轮全满分：`land` 3 轮（20/20，含一次 `t=6.0s` 暂停约 1.7s）与 `throw` 5 轮（60/60）；随后同进程追加 5 次 `throw`（60/60）。平台降落偏差 6.3–8.8cm、触地 14.8–15.4cm/s；H 落点偏差 0.3–3.2cm、触地 0.1–10.5cm/s；`land` 从离台到到达 H 上方约 6.4–7.8s，稳定并开始下降约 11.1–14.2s（较第 6 版 H 上方悬停收敛约 18s 缩短）。
- 抛投爬升阶段最大水平偏移 3.2–10.7cm（≤20cm），伴飞起始 12.07–12.82s（均早于 B 点约 13.94s），抛投释放 13.42–20.39s（均早于 D 点约 43.6s）。
- 10 次抛投 2b 落点偏差：1.90–9.25cm（均值 5.17、中位数 5.02、标准差 1.80），10/10 命中内圈 Ø30（≤15cm，最小余量 5.75cm）。
- `CONTROLLER=baseline` 接入验证：`/api/state` 的 `sim.controller=baseline`、`controllerSpec=baseline`、`carSpeedCmd` 全程 13.0cm/s，外部指令驱动 PX4 并成功释放（`payload_d=3.56cm`）；因离线参考解未补偿 PX4 速度环滞后，得分 39/60（1c/2a/4 失分），完整实现与实测见 `docs/ros2_gazebo_integration.md` 8.5。

**运行截图（ROS 2 + Gazebo SITL 实拍）**：`run_sim.sh` 实际运行时的画面（Gazebo Classic 3D 视图、`rqt_image_view` 下视相机 `/d_iris/down_camera/image_raw`、网页地面站 `127.0.0.1:8766`，`PERCEPTION=camera`、`CONTROLLER=px4_offboard`）。点击图片可查看原图。

| 任务一 · 抛投任务：地面站 60/60 完成 | 任务二 · 动态起降：飞行中（高度 126.4 cm） |
|:---:|:---:|
| [![任务一地面站 60/60 完成](docs/images/ground_station_task1_complete_60.png)](docs/images/ground_station_task1_complete_60.png) | [![任务二动态起降飞行中 126.4 cm](docs/images/ros2_task2_flight_126cm.png)](docs/images/ros2_task2_flight_126cm.png) |
| 任务一 · 抛投任务：物资落到小车平台（落点偏差 5.0 cm），无人机返航至 H 上方（高度 149.9 cm） | 任务一 · 抛投任务：无人机降落 H（高度 0.0 cm），物资停在平台（偏差 5.0 cm） |
| [![任务一物资落平台偏差 5.0 cm、无人机高度 149.9 cm](docs/images/ros2_task1_payload_5cm.png)](docs/images/ros2_task1_payload_5cm.png) | [![任务一无人机降落 H、高度 0.0 cm](docs/images/ros2_task1_landed_0cm.png)](docs/images/ros2_task1_landed_0cm.png) |

## 7. 目录结构

```
run.py                     入口（网页地面站 / headless）
requirements.txt           说明：仅标准库
sim/
  config.py                全部参数与默认值（场地、车辆、无人机、感知、评分）
  geometry.py              闭合轨迹弧长参数化 Track（含点到轨迹投影 project）
  car.py                   循线小车：自行车模型 + 前向循线传感器 + 纯追踪控制 + 丢线/停车保护
  world.py                 物理世界：小车/无人机/抛投物、接触与事件
  perception.py            目标感知（ideal / sensor 下视相机）
  judge.py                 任务裁判：子项得分、处罚、状态文本、事件日志
  session.py               SimSession：步进、观测、快照、文本报告
  server.py                HTTP 地面站服务（静态页 + /api/meta /api/state /api/control + 实时驱动线程）
controllers/
  base.py                  Observation / Command / BaseController / load_controller
  baseline.py              参考控制器（两任务、两种感知均满分）
  example_team.py          自定义控制器骨架示例
web/                       index.html / app.js / style.css（Canvas 地面站）
docs/
  images/                   README 运行截图（Gazebo 3D / rqt 下视相机 / 网页地面站）
  rules.md                 官方规则摘要 + 场地坐标 + 仿真评分拆分 + 与真实差异
  ros2_gazebo_integration.md  PX4 SITL + Gazebo Classic + ROS 2 集成说明（构建、运行、实测结果与限制）
tests/                     test_geometry / test_world / test_tasks（unittest，28 项）
```

## 8. API（供外部工具 / 自写前端调用）

| 方法 | 路径 | 说明 |
|------|------|------|
| GET | `/api/meta` | 静态元信息：场地、轨迹采样点、A/B/C/D/H、车/机参数、分值上限 |
| GET | `/api/state` | 当前快照：`t, started, finished, finishReason, paused, speed, status, drone, car, payload, escort, camRadius, extra, score, events` |
| POST | `/api/control` | JSON：`{"action":"start"}`、`{"action":"reset","task":"throw\|land"}`、`{"action":"pause"}`、`{"action":"resume"}`、`{"action":"speed","value":2}`、`{"action":"step"}`（暂停下单步 0.5s） |

## 9. 常见问题

- **端口被占用？** 服务会自动顺延到后续可用端口，以终端打印的地址为准。
- **想调阈值 / 任务时限？** 改 `sim/config.py` 的 `ScoringConfig`（如 `task1_time_limit`、`task2_stay_time`、`hit_radius`…）即可，无需改代码；`sim/judge.py` 顶部注释列出了分值拆分映射。
- **为什么我的控制器在 `sensor` 下失败？** 先确认是否处理 `obs.target is None`（相机视场外/太低时无测量）；先用 `--perception ideal` 验证控制逻辑，再切 `sensor` 调搜索与滤波。
- **抛投总是偏在车后？** 物资继承无人机速度：与小车同速飞行时直接在平台正上方释放；只有无人机相对地面静止释放时才需要提前量。
- **想用真实物理仿真（PX4 SITL + Gazebo Classic + ROS 2）？** 见 `docs/ros2_gazebo_integration.md`：`ros2_ws/src/d_task_sim` 复用本项目的规则裁判与网页地面站，用 Gazebo 真实渲染下视相机感知、pymavlink 直连 PX4 OFFBOARD 完成任务一（抛投，60/60）与任务二（动态起降，20/20）；纯 Python 离线仿真仍可照常使用。

## 10. 说明与边界

- 本仿真严格复现官方题目的**场地几何、流程与分值结构**，但属于简化物理模型（见 `docs/rules.md` 第 5 节）：不包含姿态动力学、风扰、视觉识别算法、通信丢包、电池等；这些都可以在现有接口上扩展。
- 大项内部子项分值拆分是仿真约定（官方只给大项分），代码与 `docs/rules.md` 已明示，可按需调整。

## 11. 许可证

本项目采用 [MIT License](LICENSE) 开源。

## 12. 致谢与第三方说明

- 仿真与集成依赖 ROS 2 Humble、Gazebo Classic 11、PX4 SITL（PX4-Autopilot）等第三方软件，它们遵循各自的上游许可证，不包含在本仓库中。
- `ros2_ws/src/d_task_sim/models/d_iris` 由 PX4 iris 模型派生并追加下视相机，使用时请保留 PX4 上游来源与许可声明。
- 赛题名称、规则摘要与评分结构引用自 2026 年电赛 D 题官方材料，版权归赛事组织方所有；本仓库不附带官方赛题 PDF。
