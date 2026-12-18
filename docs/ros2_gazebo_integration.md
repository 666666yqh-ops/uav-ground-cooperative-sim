# Gazebo Classic + PX4 SITL + ROS 2 集成说明

本文说明 `ros2_ws/src/d_task_sim` 这套「真实物理仿真」实现的结构、依赖、构建运行方式、控制/感知要点、地面站 API、已知限制与实测结果。

> 原有的纯 Python 离线仿真（`python run.py`、`sim/`、`web/`、`tests/`）**未做修改**，玩法与参数见根目录 `README.md` 和 `docs/rules.md`。本集成只是把物理推进替换为 Gazebo Classic 11 + PX4 SITL，并复用原 `sim.judge` 规则裁判与 `web/` 地面站页面。

---

## 1. 目录结构

```
ros2_ws/
  src/d_task_sim/
    package.xml / setup.py / setup.cfg
    launch/d_task.launch.py          仅启动 d_task_node（Gazebo/PX4 已就绪时用）
    scripts/
      gen_assets.py                  生成/检查世界与模型资产
      run_sim.sh                     一键启动：gzserver + d_iris + PX4 SITL + d_task_node
      stop_sim.sh                    按 PID 文件停止本次仿真进程
    worlds/d_task_arena.world        400×500cm 赛题场地（含 gazebo_ros_state 世界插件）
    models/{d_iris,car_platform,payload}/
    d_task_sim/
      node.py                        ROS 2 主节点：状态机、飞手、实体同步、HTTP 地面站
      offboard.py                    pymavlink 直连 PX4（UDP 14540），不用 MAVROS
      perception.py                  下视相机渲染图像靶标检测 + 卡尔曼滤波
      adapter.py                     GazeboWorld / BridgeSession：复用原 sim 裁判与快照
      _ensure_sim_path.py            把项目根目录（sim/、web/）加入 sys.path
  logs/                             每次运行的 node/gzserver/px4/spawn 日志与 PID 文件
```

所有新增代码与产物都在项目工作区内；调试用 CSV 通过 `D_TASK_DEBUG_CSV` 写到临时目录（不要提交到仓库）。

---

## 2. 依赖

在 WSL Ubuntu-22.04（本机 `wsl.exe -d Ubuntu-22.04`）中已验证：

- ROS 2 Humble：`rclpy`、`std_msgs`、`std_srvs`、`sensor_msgs`、`geometry_msgs`、`gazebo_msgs`、`gazebo_ros`、`gazebo_plugins`
- Gazebo Classic 11（实测 11.10.2，已 EOL，但 `gazebo_ros_pkgs` 仍可用）
- 系统包：`ros-humble-gazebo-ros-pkgs`、`ros-humble-gazebo-plugins`、`python3-opencv`、`python3-numpy`、`python3-pymavlink`（或 pip 的 `pymavlink` / `opencv-python`）
- PX4 SITL 源码与编译产物：默认 `~/sim_ws/PX4-Autopilot`，可执行文件 `build/px4_sitl_default/bin/px4`，airframe `10015`（`d_iris`，Gazebo Classic）
- Python ≥ 3.9（项目根 `sim/`、`web/` 复用）

`run_sim.sh` 会自动设置 `GAZEBO_MODEL_PATH`、`GAZEBO_PLUGIN_PATH`、`GAZEBO_RESOURCE_PATH`、`LD_LIBRARY_PATH`、`PX4_SYS_AUTOSTART=10015`、`PX4_SIM_MODEL=gazebo-classic_d_iris` 等环境变量。

---

## 3. 构建与运行

```bash
# 在 WSL 中进入工作区
cd <project>/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select d_task_sim
```

若缺少世界/模型文件，先执行：

```bash
python3 src/d_task_sim/scripts/gen_assets.py
```

启动（推荐用一键脚本，从 `ros2_ws` 目录执行）：

```bash
# 任务一：抛投任务（上限 60）
AUTO_START=1 WEB_PORT=8765 PERCEPTION=camera bash src/d_task_sim/scripts/run_sim.sh throw

# 任务二：动态起降任务（上限 20）
AUTO_START=1 WEB_PORT=8765 PERCEPTION=camera bash src/d_task_sim/scripts/run_sim.sh land

# GUI 模式（WSLg，需要 DISPLAY=:0；默认 AUTO_START=0，等待网页/API「一键启动」）
DISPLAY=:0 GUI=1 WEB_PORT=8766 PERCEPTION=camera bash src/d_task_sim/scripts/run_sim.sh throw
```

> 端口冲突：若 Windows 侧仍有旧版离线仿真 `python run.py`（或其它程序）监听 `127.0.0.1:8765`，浏览器打开 8765 会看到旧版页面而不是本次 Gazebo 节点。本次调试环境即如此（旧进程 PID 7988 未被关闭），因此 Gazebo 仿真统一用 `WEB_PORT=8766`，访问 `http://127.0.0.1:8766/`；请以 `run_sim.sh` 启动日志或 `/api/state` 实际端口为准，必要时显式指定 `WEB_PORT`。

`run_sim.sh` 可选环境变量：

| 变量 | 默认 | 说明 |
|------|------|------|
| 第 1 个位置参数 | `throw` | `throw` 或 `land` |
| `AUTO_START` | `0` | `1` 时预检通过后自动起飞/一键启动 |
| `WEB_PORT` | `8765` | 地面站端口；被占用时自动向后顺延最多 29 个端口，以日志/终端打印为准 |
| `PERCEPTION` | `camera` | `camera` 使用真实渲染下视相机；`ideal` 直接使用平台真值（仅作对照/调试） |
| `CONTROLLER` | `px4_offboard` | 控制接口选择：`px4_offboard` 为节点内置 PX4 飞手；其它值（如 `baseline`、`myteam`、`path.py`）加载 `controllers/*`，由其 `Command` 速度指令同时驱动 PX4 与小车（同离线 `SimSession`）；也兼容环境变量 `D_TASK_CONTROLLER` |
| `GUI` | `0` | `1` 时额外启动 `gzclient`（需要 WSLg/X 显示） |
| `D_TASK_DEBUG_CSV` | 空 | 设置为文件路径时逐 tick 输出 34 列调试 CSV |
| `PX4_DIR` | `~/sim_ws/PX4-Autopilot` | PX4 源码根目录 |
| `D_TASK_PROJECT_ROOT` | `ros2_ws/..` | 项目根（`sim/`、`web/` 所在目录） |
| `D_TASK_LOG_DIR` | `ros2_ws/logs` | 日志与 `d_task_sim.pids` 所在目录 |

运行日志：`ros2_ws/logs/{node,gzserver,px4,spawn}_<时间戳>.log`。

停止：

```bash
bash src/d_task_sim/scripts/stop_sim.sh
```

`run_sim.sh` 前台等待节点，Ctrl+C（SIGINT/SIGTERM）会清理本次启动的进程；若脚本被外部终止，可用 `stop_sim.sh` 按 PID 文件清理。

说明：

- 启动到 `/api/state` 可访问大约需要 **35–40s**（gzserver 加载世界约 8–10s、生成模型、PX4 启动与静止标定），期间连接被拒绝属正常；可轮询 `http://127.0.0.1:8765/api/state` 等待。
- 偶发 `gz model --spawn-file` 段错误/卡住时，`run_sim.sh` 会重试 3 次；仍失败则退出，重新执行即可。
- 仅启动节点（Gazebo 与 PX4 已由别处拉起时）：
  `ros2 launch d_task_sim d_task.launch.py task:=throw auto_start:=true web_port:=8765 perception:=camera`

---

## 4. 架构与数据流

```
gazebo (gzserver)
  ├─ /gazebo/model_states ──────────────► d_task_node（真值位姿/速度：d_iris、car_platform、payload）
  ├─ /d_iris/down_camera/image_raw ─────► CameraPerception（320×240，检测黑环靶标）
  ├─ /gazebo/set_entity_state ◄────────── 每 tick 同步 car_platform / payload 位姿与速度
  └─ /pause_physics, /unpause_physics ◄── 地面站暂停/继续
PX4 SITL (airframe 10015, Gazebo Classic)
  └─ UDP 14540 ◄─ pymavlink ─► MavlinkOffboard（HEARTBEAT / LOCAL_POSITION_NED / SET_POSITION_TARGET_LOCAL_NED）
d_task_node
  ├─ _pilot_tick 飞手状态机（takeoff → climb → … → done）
  ├─ adapter.GazeboWorld + sim.judge 规则裁判（与离线仿真同一套评分）
  └─ 内置 HTTP 服务（复用 web/ 页面与 /api/* 协议）
```

### 4.1 坐标标定

PX4 在起飞前静止于 H 时，节点采集约 25 个样本（≥1s），求平均得到 Gazebo(ENU) 与 PX4 NED 的平移映射
`(x0, y0, z_rest, n0, e0, d0)`：`n = n0 + (gy - y0)`、`e = e0 + (gx - x0)`、`d = d0 - 目标离地高度`（x 东、y 北、z 上）。

### 4.2 PX4 控制与模式

- 起飞前预位：`AUTO_START=1` 时先进入 OFFBOARD、解锁并保持原地设定点，再启动任务计时；参数 `MPC_TKO_RAMP_T=1.2` 缩短解锁后离地延迟（实测 0.5s 会失稳）。
- 手动「一键启动」（网页按钮或 `POST /api/control {"action":"start"}`）：`AUTO_START=0` 待命期间**不解锁**（仅当重开后 PX4 仍处于 OFFBOARD 解锁态时保持当前位置设定点）。点击启动置 `_start_pending=True`，节点在地面以当前 PX4 估计位置为设定点（`_hold_px4_current`）完成 OFFBOARD 切换与解锁，就绪后调用 `_start_mission_locked` 开始任务计时并清除 `_start_pending`；启动瞬间 `_anchor_calib` 用当前 Gazebo 真值与 PX4 NED 重新对齐 `x0/y0/z_rest/n0/e0/d0`。解锁等待不计入任务时间，启动前的重复 `start` 请求幂等返回 `{"ok": true}`；`reset` 会清除 `_start_pending`。
  - 背景：若在任务计时开始前就武装待命，手动启动后的解锁等待会挤占任务时间（曾出现任务一 38/60：伴飞起始 16.79s 晚于 B 点 12.95s、任务二 2b 落点 17cm）；若在地面长时间武装待命（约 1 分钟），PX4 位置估计相对静态标定锚点漂移并积分饱和，起飞爬升出现 86.9cm 水平偏移（任务一 40/60）。改为「待命不武装 + 启动时预位并重锚标定」后两者均消除（见 8.4）。
- 暂停/继续：`pause`/`resume` 通过 `/pause_physics`、`/unpause_physics` 冻结/恢复 Gazebo 物理，任务时钟 `t` 随之冻结；暂停期间节点仍每个 tick 发送 `_hold_px4_current` 并确保处于 OFFBOARD，避免 PX4 因设定点断流退出 OFFBOARD 导致恢复后漂移（实测暂停 2.5s 期间 `t` 保持 6.081 不变、`armed=True`、`modeMain=6`，继续后正常完成任务）。暂停仅在任务已启动且未结束时生效。
- 控制接口分工（第 7 版，2026-12-18）：
  - **位置模式**仅用于接近/伴飞（`approach`/`seek`/`escort_hold`）、`recover` 与 `done` 保持：`_send_field(gx, gy, alt)` 向 PX4 发送位置目标。由于 PX4 SITL 自身本地位置估计相对 Gazebo 真值存在长期漂移（实测数厘米至十几厘米），且 `nd` 新鲜（0.6s 内）时以 **PX4 当前本地估计为基准** 下发“真值期望位移”，消除标定锚点漂移造成的稳态误差/缓慢振荡：
    - `n = nd[0] + (gy_eff − y)`、`e = nd[1] + (gx_eff − x)`、`d = nd[2] − (alt_eff − 真值离地高度)`（NED：北↔y、东↔x、下为正）；NED 不新鲜时回退到静态标定映射 `calib`；
    - 真值外环：`gx_eff = gx + 1.30·ff_vx + clamp(kp·ex − 0.25·真值 vx, ±cap)`（水平比例 + 速度阻尼 + 目标速度前移，`cap` 默认 0.20m；`ff_vx/ff_vy` 为平台速度前馈估计）；
    - 高度 `_alt_outer`：`alt_m + clamp(2.5·ez + 下降积分, −0.40/−0.12, +0.60)`（`alt_m<0.95m` 允许更大负修正），目标高度 ≤0.05m 且仍在地面时不做水平外推。
  - **速度模式**用于起飞准备、垂直爬升 `climb`、悬停 `hover`、平台下降 `descend_car`、停附 `stay`、离台 `leave`、返航 `return` 与 H 降落 `descend_h`：`_send_vel_alt(vn, ve, alt_m)` 下发纯速度（NED 水平速度 + 由真值高度外环换算的垂直速度 `vd = −clamp(2.2·(alt−真值高度), −0.8, +1.0)`），并在水平分量上叠加 `_ekf_vb_n/_ekf_vb_e`（PX4 本地速度估计与真值速度之差，低通 τ≈0.45s、限幅 ±0.30m/s；`_pilot_start` 用启动瞬间 `nd[3]/nd[4]` 初始化，`_pilot_tick` 每 tick 更新，`_reset_pilot_state` 清零）作为前馈抵消落地后 EKF 速度零偏。
  - **水平闭环统一为对 Gazebo 真值误差的 PD + 积分**，抵消 PX4 速度环约 0.15–0.5s 滞后/积分引起的无阻尼摆动：
    - `climb`：`I` 增益 1.0（±0.15），PD 1.2/0.5（±0.30），到 150cm 附近转 `hover` 时清积分；`hover`：`I` 0.8（±0.15），PD 0.9/0.5（±0.25），进入 `approach` 清零；
    - `descend_car`：水平 = 平台真实速度前馈 + PD 0.9/0.5（相对平台速度阻尼，±0.25）+ `I` 0.5（±0.12），进入 `stay` 清零；
    - `return`：PD 0.9/0.5 + `I` 0.8（±0.15），速度上限 `max(0.20, min(0.75, 1.2·d_m))`；满足 `(d_H≤3cm 且 |v|≤8cm/s)` 或 `(超时>14s 且 d_H≤6cm)` 转 `descend_h`，**继承** `return` 的积分 `_land_ix/_land_iy` 以继续抵消速度零偏；
    - `descend_h`：PD 0.9/0.5 + `I` 0.8（±0.15），垂直按高度目标比例下降（近地自动减速到数厘米/秒触地）。
  - `stay`/`leave`：停附时水平速度 = 平台速度前馈；离台时仍附着保持前馈，离台后 0.60s 内线性衰减到 0（原地刹停，不依赖 PX4 水平位置环），垂直由高度外环控制，`alt_cmd≥1.50m` 且真值高度 ≥141cm 后转 `return`。原 `_waypoint_rate_limit` 已不再调用（保留为遗留辅助函数）。
  - 根因与复测见 8.5（PX4 `.ulg` 日志证实：同一 SITL 进程多次起降后 EKF 本地速度估计在地面不归零，虚假速度使位置模式反向倾斜并在离地瞬间转为横向漂移；位置估计同时缓慢漂移）。
- 注意：不要用「XY 速度 + Z 位置」的混合掩码（如 `0b111111100011`）；实测 PX4 对混合模式支持不完整，会把被忽略的 XY 位置 0 当作位置目标飞向 NED 原点。
- 外部控制器（`CONTROLLER`/`D_TASK_CONTROLLER`/ROS 参数 `controller`，默认 `px4_offboard`）：设置为 `baseline`、`myteam` 等 `controllers/*` 时，节点走与离线 `SimSession` 相同的 `BridgeSession` 路径，每 tick 由控制器 `compute()` 生成 `Command`，再由 `_apply_external_cmd` 换算为 PX4 速度指令（`ve=vx/100`、`vn=vy/100`、`vd=−vz/100`，m/s）并处理 `release`；小车速度直接使用 `Command.car_speed`（默认 0，`controllers/*` 需自行设置；参考解 `baseline` 写入 `default_car_speed(task, t)`，与离线共用同一规划；内置 `px4_offboard` 路径直接调用 `default_car_speed`）。`/api/state` 的 `sim` 字段含 `controller`、`controllerSpec`、`carSpeedCmd`。
- 结束/上锁：落地判定后 `done` 阶段冻结或停止发送设定点；仍解锁时调用 `request_disarm(now)`（强制上锁魔数 `param2=21196`；普通 disarm 会被 PX4 以 `Disarming denied: not landed` 拒绝）。上锁后不再发送设定点，避免落地后被推起漂移。

### 4.3 实体同步

节点用 `/gazebo/set_entity_state` 异步更新：

- `car_platform`：与离线仿真共用真实循线模型 `sim.car.LineCar`（自行车运动学 + 前向 18cm 单点循线传感器 50Hz/20ms 滞后/噪声/丢线停车 + 纯追踪转向控制，见 `sim/car.py`）。节点按模型输出的真实位姿 `(x, y, yaw)` 与真实速度/航向角速度 `(v·cosψ, v·sinψ, ω)` 调用 `/gazebo/set_entity_state` 同步（不再由 `Track` 切线推算，转弯时台面随真实前轮转角旋转、循线偏差约 0.3–0.4cm）。速度规划：任务一匀速 13cm/s（B 点约 13.9s，一圈约 59.5s）；任务二前 6.6s 冲刺 30cm/s（B 点约 6.1s）后 16cm/s（一圈约 42.7s）；
- `payload`：`carried` 时跟随无人机；释放后按原规则弹道积分并同步位姿/速度；落到平台或地面后贴附。

注意：`car_platform` 是动态模型（0.6×0.6m 台面有碰撞体），无人机 `d_iris` 机身碰撞盒 0.47×0.47m。无人机落在 H 时若偏离 H 中心较远，小车绕圈经过可能用台面碰撞把无人机推走（不影响已记录的落点评分，但尽量落在 H 中心附近更稳）；`payload` 模型只有视觉几何、无碰撞。

---

## 5. 相机感知与标定

`CameraPerception`（`perception.py`）：

- 相机安装在 `d_iris` 机身下方（机体系偏移 `(0.05, 0, -0.03)m`，光轴沿机体系 -z）；渲染分辨率 320×240；
- 用真值帧回归实测：**fx≈fy≈430px、cx=160、cy=120、等效视场约 41°、观测延迟约 0.05s**；`camera_info` 标称 `K≈300.9`（56°）偏大，**以实测定标为准**；
- 像素坐标经完整机体姿态（roll/pitch/yaw）旋转后与平台顶面 `z=0.20m` 求交，得到平台中心世界坐标；
- 检测：二值化黑环/十字靶标，要求外接框 `bw/bh≥24px`、面积 `≥30px`，平台靶标必须位于视场内且图案完整可见；
- 跟踪：4 状态常速度卡尔曼滤波 `[x, y, vx, vy]`（`sigma_a=6`、`meas_std=3.5`、`noise_cm=0.5`），按延迟做前向补偿；输出 `estimate()` 为当前时刻位置/速度；
- `PERCEPTION=ideal` 时直接注入平台真值（`set_ideal`），仅用于对照调试，不计入感知演示。

实测相机 20Hz 左右渲染，丢出视场即 `visible=False`；平台在下降过程中低于视场边缘后检测会丢失。任务二 `seek` 阶段锁定下降的条件为「无人机到平台估计距离 ≤10cm、相对速度 ≤13cm/s、高度在巡航带 ±8cm 内」（PX4 位置环跟随 16–30cm/s 移动目标约有 10cm 稳态滞后，阈值 4cm 时易迟迟不下降）。进入 `descend_car` 后：

- 当 `perception.active(now, 0.30)` 为真（靶标仍在视场内）时正常用 `_track_target` 跟踪；
- 当靶标已移出下视视场（低空时 `camRadius` 增大导致失活）时，不再依赖卡尔曼递推速度（其偏小会累积落点偏差，曾出现 27–28cm 超 25cm 稳定容差），而是沿平台实际速度 `w.car_vel()` 推进最后目标 `_last_tx/_last_ty`（与 `stay` 阶段前馈一致）；
- 仅当目标连续不可用超过 3s（`perception.active(now, 3.0)` 为假）才触发 `recover` 复飞重搜。`stay/leave/return` 不依赖视觉。

---

## 6. 地面站与 HTTP API

节点内置 `ThreadingHTTPServer`（默认 `127.0.0.1:8765`），复用 `web/` 页面：

| 方法 | 路径 | 说明 |
|------|------|------|
| GET | `/`、`/index.html`、`/app.js`、`/style.css` | 原网页地面站静态文件 |
| GET | `/api/meta` | 场地/轨迹/参数/分值上限等静态元信息 |
| GET | `/api/state` | 当前快照（`t, started, finished, finishReason, status, drone, car, payload, escort, score, events, extra…`），并追加 `sim` 字段：`controller`、`controllerSpec`、`carSpeedCmd`、`pilotPhase`、相机帧数/检测数/可见性/像素与估计、PX4 连接/解锁/模式/参数、Gazebo 真值位姿、`releasePred` |
| POST | `/api/control` | JSON：`{"action":"start"}`、`{"action":"reset"}`、`{"action":"pause"}`、`{"action":"resume"}`、`{"action":"speed"}`（Gazebo/PX4 为实时物理仿真，speed 固定 1×） |

`reset` 约束：无人机在空中（`drone_airborne` 或 `drone_attached`）返回 400「无人机仍在空中，无法重开；请等待降落或重启仿真」；任务进行中（已启动未结束且 `t>0.2s`）返回 400。`pause` 仅任务已启动且未结束时生效，实际通过 `/pause_physics` 暂停 Gazebo。

本次集成开发中**实际验证过的**交互（2026-12-17，`WEB_PORT=8766`、`GUI=1`、`PERCEPTION=camera`）：

- 内置浏览器打开 `http://127.0.0.1:8766/`：页面标题与任务信息正确，`/api/state` 正常轮询、无控制台报错；
- 网页控件：点击「一键启动」、任务下拉切换 `throw → land`、点击「暂停/继续」，以及任务结束后页面显示得分（「重开」按钮可用、启动按钮禁用）；
- `/api/control`：`start`、`reset`（含切换 `task`）、`pause`、`resume` 均实测（`reset` 仍受空中/进行中禁止约束）；
- `GUI=1` 的 Gazebo 3D 窗口（WSLg `DISPLAY=:0`）正常显示。

说明：本次环境 Windows 侧旧版 `python run.py` 占用 8765（页面显示的是旧版离线仿真），因此未在 8765 上验证 Gazebo 节点；旧进程未关闭，Gazebo 地面站改用 8766。

---

## 7. 调试 CSV（`D_TASK_DEBUG_CSV`）

启用后每次 tick（约 50Hz）追加一行，共 34 列（对应下载的 CSV 为 34 列）：

| 列号(1 起) | 内容 |
|------|------|
| 1–2 | 墙钟时间戳 `now`、任务相对时间 `w.t` |
| 3–8 | 无人机真值 x,y,z(cm)、vx,vy(cm/s)、yaw(rad) |
| 9–10 | 小车平台中心 x,y(cm) |
| 11 / 12 / 13 | 相机像素 `u;v` / 未滤波测量 `x;y` / 滤波估计 `x;y;vx;vy` |
| 14–16 | `alt_cmd`(m)、`camRadius`(m)、`pilot_phase` |
| 17–19 | 平台模型 Gazebo 位姿 x,y(cm)、yaw |
| 20–21 | 当前发送/跟踪目标（`_trk_x/_trk_y` 或 `_last_tx/_last_ty`，场地 m） |
| 22–24 | PX4 LOCAL_POSITION_NED x,y,z(cm)（北/东/下） |
| 25 | `escort_acc`（任务一伴飞累计秒） |
| 26 | 释放预测 `d_pred;d_car;rel_v;car_u;escort_acc`（释放前） |
| 27–30 | 无人机 Gazebo 四元数 qx,qy,qz,qw |
| 31–34 | `_s_nom_cm`（名义弧长进度 cm）、`_ff_vx*100`、`_ff_vy*100`（平台速度前馈估计 m/s→cm/s）、`car_speed_cm`（本 tick 实际下发的小车速度指令 cm/s） |

---

## 8. 实测结果（2026-12-17，WSL Ubuntu-22.04）

8.1–8.3 来自无界面（`GUI=0`）`PERCEPTION=camera`、`AUTO_START=1`、`WEB_PORT=8765` 的运行；8.4 为 GUI（`GUI=1`、`DISPLAY=:0`、`WEB_PORT=8766`、手动「一键启动」、`PERCEPTION=camera`）的复测；均运行真实 Gazebo/PX4/ROS 2，裁判复用 `sim.judge`。（文中提到的本地日志、CSV 与临时测试脚本均为调试产物，不随仓库分发；可按正文命令与参数复现。）

### 8.1 任务一 `throw`：60 / 60

最终代码（含速度阻尼）连续两次复核均 60/60。首次（`perc_cam8.csv`，日志 `ros2_ws/logs/node_20261217_052038.log`）：

| 子项 | 得分 | 实测 |
|------|------|------|
| 1a 垂直起飞爬升 150±10cm | 5/5 | 爬升阶段最大水平偏移 4.2cm |
| 1b H 上方稳定悬停 3s | 5/5 | 连续 3.00s |
| 1c B 点前形成伴飞（≥1.0s） | 5/5 | 伴飞起始 12.44s < B 点 12.96s |
| 2a 伴飞期间抛投且不晚于 D | 5/5 | 释放 16.48s，u=199.5 < D 点 536 |
| 2b 抛投落点精度 | 15/15 | 落点偏差 12.4cm ≤15cm（内圈 Ø30） |
| 3a 抛投后巡航高度返航至 H 上方 | 5/5 | 22.10s 到达，全程保持 150±10cm |
| 3b 平稳降落 H | 5/5 | 触地 17.0cm/s，落点偏差 2.1cm |
| 3c H 落点精度 | 5/5 | 2.1cm ≤15cm |
| 4 90s 内完成全部 | 10/10 | 55.18s 完成（小车一圈停 A 点） |

落地后上锁（28.08s `armed=False`），此后到 55.18s 任务结束真值位置完全静止（无二次离地）。

第二次复核（`perc_cam9.csv`，日志 `ros2_ws/logs/node_20261217_052413.log`）：同样 60/60——1a 偏移 6.3cm、1b 3.00s、1c 伴飞起始 12.34s（< B 点 12.96s）、2a 释放 16.36s（u=198）、2b 落点 11.2cm、3a 21.96s、3b 触地 16.1cm/s/偏差 2.3cm、3c 2.3cm、4 完成 55.18s；29.08s 上锁后到 55.18s 真值位置稳定在 (112.1, 110.4)cm 无漂移。

### 8.2 任务二 `land`：20 / 20

最终代码（含速度阻尼）结果（`perc_land9.csv`，日志 `ros2_ws/logs/node_20261217_052238.log`）：

| 子项 | 得分 | 实测 |
|------|------|------|
| 1a 15s 内到 B 点 | 2/2 | 小车 6.12s 到 B 点 |
| 1b D 点前稳定降落平台 | 6/6 | 11.34s 降落，偏差 19.9cm，触地 15.1cm/s，相对水平 10.3cm/s |
| 1c 平台降落用时 | 2/2 | 11.34s（≤25s 满分） |
| 2a 停留 ≥5s | 4/4 | 连续停留 5.00s（随小车行进） |
| 2b 离台复飞 + 巡航返航 + 平稳降落 H | 4/4 | 离台 17.12s，19.02s 恢复巡航高度（1.90s < 3s）；返航保持 150±10cm；H 落点偏差 1.6cm、触地 15.8cm/s |
| 2c 小车一圈停 A（≤90s） | 2/2 | 42.56s 完成 |

落地 30.04s，31.08s 上锁，此后到 42.56s 任务结束真值位置稳定在 (111.9, 111.0)cm。

### 8.3 复核记录与调试备注

- 日志与 CSV 对应：`perc_cam8.csv` ↔ `node_20261217_052038.log`（60/60）；`perc_cam9.csv` ↔ `node_20261217_052413.log`（60/60）；`perc_land9.csv` ↔ `node_20261217_052238.log`（20/20）；均使用最终代码（纯速度 stay/leave + 141cm 转返航 + `_send_field` 速度阻尼 `kd=0.25`）。
- 最终代码之前、同在 Gazebo/PX4 下已验证过的里程碑：纯速度模式（未加阻尼）`perc_land7.csv`（20/20，平台 21.7cm、H 4.5cm）与提前转返航阈值后的 `perc_land8.csv`（20/20，平台 21.3cm、H 6.4cm）；任务一无阻尼 `perc_cam7.csv` 为 45/60（1c 伴飞起始 15.66s 晚于 B 点），加阻尼后 `perc_cam8.csv`/`perc_cam9.csv` 连续 60/60。这些旧 CSV 仅作调试记录，不是最终交付结果。
- 调试过程中任务二曾出现的异常及根因：
  - 离台“水平发射”：曾用位置模式在 PX4 自身坐标系保持/前馈（PX4 位置估计相对真值偏差 20–50cm+）与“XY 速度 + Z 位置”混合速度掩码（被 PX4 当作位置目标飞向 NED 原点），两者均导致离台后高速漂移；改为**纯速度模式**后解决。
  - 下降段悬停不触地：高度外环 `max(0, …)` 截断负修正导致；已在下降段加入负误差积分。
  - `t_above_H` 未记录 / 误判非计划触地：离台后 3s 内未到 140cm 触发 `_return_alt_violation`；调整离台爬升与转返航时机后通过。
- 任务一未加阻尼时在一次运行中出现伴飞起始 15.66s 晚于 B 点（45/60）；加入 `_send_field` 速度阻尼后 `cam8`、`cam9` 两次伴飞起始分别为 12.44s、12.34s（均早于 B 点 12.96s）。
- 实测中曾观察到任务二 H 触地后小车台面经过时把无人机碰撞推移十余厘米（因落点偏离 H 中心约 30cm 且两者碰撞盒相接）；落点在 H 中心附近（如 1.6–6.4cm）时无碰撞。

### 8.4 GUI 模式与网页/API 交互复测（`GUI=1`，手动启动，2026-12-17）

运行环境：`DISPLAY=:0 GUI=1 WEB_PORT=8766 PERCEPTION=camera`，`gzclient` 窗口可见，通过内置浏览器页面或 `/api/control` 操作。

任务一 `throw`（最终代码，手动「一键启动」）：

| 子项 | 得分 | 实测 |
|------|------|------|
| 1a 爬升 150±10cm | 5/5 | 爬升阶段最大水平偏移 13.7cm（≤20cm） |
| 1b H 上方稳定悬停 3s | 5/5 | 连续 3.00s |
| 1c B 点前伴飞（≥1.0s） | 5/5 | 伴飞起始 12.49s < B 点 12.95s |
| 2a 伴飞中抛投且不晚于 D | 5/5 | 释放 16.51s，u=200 < D 点 536 |
| 2b 抛投落点精度 | 15/15 | 落点偏差 11.8cm（内圈 Ø30） |
| 3a 抛投后保持巡航高度返航 | 5/5 | 22.31s 到达 H 上方 |
| 3b 平稳降落 H | 5/5 | 触地 17.4cm/s，落点偏差 6.5cm |
| 3c H 落点精度 | 5/5 | 6.5cm ≤15cm |
| 4 90s 内完成 | 10/10 | 55.18s 完成 |
总分 **60/60**。之前手动启动修复后的一次 GUI 运行 `perc_gui4`（含约 40s 待命）同为 60/60（55.18s，1a 10.9cm，1c 12.40s，2b 8.6cm，3b 3.2cm）。

任务二 `land`（最终代码，含 10cm 锁定阈值与下降失锁航位推算修复；`/api/control` 切任务并启动）：

| 子项 | 得分 | 实测 |
|------|------|------|
| 1a 15s 内到 B 点 | 2/2 | 小车 6.12s 到 B 点 |
| 1b D 点前稳定降落平台 | 6/6 | 13.68s 降落，偏差 12.4cm，触地 15.4cm/s，相对水平 4.2cm/s |
| 1c 平台降落用时 | 2/2 | 13.68s（≤25s 满分） |
| 2a 停留 ≥5s | 4/4 | 连续停留 5.00s（随车行进） |
| 2b 离台复飞 + 巡航返航 + 平稳降落 H | 4/4 | 离台复飞✓，返航✓，H 落点偏差 8.3cm、触地 17.8cm/s |
| 2c 小车一圈停 A（≤90s） | 2/2 | 42.58s 完成 |
总分 **20/20**。过程中在 `t≈6.08s`（`seek` 阶段）执行暂停 2.5s：`t` 冻结在 6.081 不变、`paused=True`、PX4 `armed=True`/`modeMain=6`（OFFBOARD），`resume` 后正常继续并完成。本次调试 CSV：`<tmp>/perc_land_gui3.csv`（`D_TASK_DEBUG_CSV` 指向的临时文件，不随仓库分发）。

GUI 阶段发现并已修复的问题：

- 手动启动未预位 → 38/60（解锁等待计入任务时间，1c 晚于 B 点、2b 17cm）→ 启动时预位 + 重锚标定修复；
- 长时间地面武装待命 → 40/60（起飞爬升水平漂移 86.9cm）→ 待命不武装、启动时预位并重锚 `calib` 修复；
- 暂停导致 PX4 退出 OFFBOARD、恢复后漂移 → 暂停期间持续发送当前位置保持设定点修复；
- 任务二下降阶段靶标移出下视视场后卡尔曼递推速度偏小 → 落点偏差 27–28cm（12/20）→ 低空失锁期间按平台实际速度推进目标后 20/20（平台偏差 12.4cm）。其后在“开下视相机窗口 + 多次连续运行”下又出现一次任务二 12/20（硬着陆：偏差 30.6cm、触地 54.5cm/s），CSV 显示失锁推算目标本身误差仅 2–3cm，真正原因是下降段 PX4 水平跟踪稳态滞后约 20cm、外环修正 `±0.20m` 限幅饱和。已将 `descend_car` 阶段外环限幅放宽到 `±0.35m`，复测两次任务二均为 20/20（平台偏差 15.8cm / 6.0cm，触地 15.0cm/s / 15.0cm/s，H 落点 3.5cm / 8.2cm）。
- 任务二不应携带抛投物：原实现中所有任务 `payload_state` 初始均为 `carried`，节点在任务开始后会把小球同步到无人机身上。已改为 `GazeboWorld(has_payload=(task=="throw"))`（任务二 `payload_state="none"`、坐标置远场），节点在非 `throw` 任务把 `payload` 模型收至场地下方隐藏，网页遥测新增 `none → 无（任务二不携带物资）`。
- 已知时序余量问题（未解决）：同一仿真进程连续执行多次任务（如两次任务二后立即任务一）时，PX4 起飞爬升与接近速度会变慢，任务一 `1c` 伴飞形成可能从约 12.5s 推迟到 13.1s 之后（晚于 B 点 12.95s），整局得 45/60；新启动仿真后的任务一复测为 60/60（`perc_gui5.csv`）。需要时可重启仿真后运行任务一，或进一步优化起飞/接近段的控制增益与最大速度。

Gazebo 3D 显示修复（`worlds/d_task_arena.world`、`models/d_iris/d_iris.sdf`）：

- 四面 `safety_net` 的 `<transparency>0.92</transparency>` 原先误放在 `<material>` 内（不生效，呈不透明方块遮挡视线），已移到 `<visual>` 直接子节点；
- 移除顶部网罩可见几何 `net_top_vis`（保留碰撞体 `net_top_col`），不再有「屋顶」遮挡俯视；
- 世界 `gui` 增加俯视相机 `user_camera`（pose `6.5 -4.0 4.8 0 0.533 2.176`），进场即可看到场地、赛道、H 与小车平台；
- `d_iris` 的 `fan_lidar`、`front_camera` 传感器 `<visualize>` 改为 `false`，消除原蓝色扇形射线可视化（下视相机原本已为 `false`）。
- 控制未使用 `fan_lidar`/`front_camera`，其 `update_rate` 由 20Hz/10Hz 降到 1Hz 以减少 gzserver 射线/渲染负载（同时开 `rqt_image_view` 看下视相机时曾因负载导致动作时序变慢：一次复跑 1c 伴飞起始 13.08s 晚于 B 点 12.94s，仅 45/60）；同时任务一接近段 `_track_target` 提高远/中距离目标推进速度（`vmax_far=1.30`、`vmax_mid=0.85`，近段仍 0.25）以增加 B 点前伴飞余量。改动后**带下视相机窗口**复测任务一仍为 60/60（`perc_gui5.csv`：起飞 1.15s、悬停完成 6.45s、伴飞起始 12.61s < B 点 12.95s、释放 16.61s u=201、2b 13.4cm、H 落点 2.7cm、总 55.19s）；任务二路径未改动，仍以 8.4 前一次 20/20 为准。
- 下视相机实时画面可在桌面另开窗口查看：`DISPLAY=:0 ros2 run rqt_image_view rqt_image_view /d_iris/down_camera/image_raw`（无人机落地后相机略低于地面，画面为空白浅蓝属正常，升空后显示场地图案）。

### 8.5 真实循线小车模型改造与复测（2026-12-18）

原实现中 `sim/world.py` 与 `adapter.py` 都直接把小车平台中心当作“沿轨迹弧长 `u += v·dt` 滑动”，航向恒等于轨道切线，没有循线误差、转向过程、丢线风险，不符合实际工程与赛事对循线小车的要求。本次新增 `sim/car.py: LineCar`，离线仿真与 ROS 2/Gazebo 适配层共用同一模型：

- **运动学**：以平台中心为参考点的自行车模型，`ω = v·tan(δ)/L`（轴距 L=30cm），平台中心按真实航向积分 `(x, y, yaw)`；转向执行机构一阶 τ=0.06s、角速率上限 3rad/s、最大转角 34°；速度一阶 τ=0.12s、加速度上限 150cm/s²，停车/制动按最大减速度 150cm/s² 线性停稳。
- **循线传感器**：中心前方 18cm 单点（等价前部线阵），50Hz 采样，投影到轨迹折线/圆弧（`Track.project`）得到横向偏差 e（左正）与航向偏差 psi；含 20ms 量测滞后、σ_e=0.12cm / σ_ψ=0.006rad 高斯噪声；|e|>6cm 判丢线，连续丢线 >0.3s 停车（随后触发停车违规）。
- **车载控制器**：纯追踪（pure pursuit）——由 (e, psi) 还原轨迹投影点在车体系下坐标 `(f+e·sinψ, −e·cosψ)`，计算 `κ=2sinα/L_d`、`δ*=atan(L·κ)`；转向指令经执行机构跟踪。圆弧段前轮稳态转角约 ±atan(30/75)=±0.38rad，中心横向偏差常规约 0.3–0.4cm；弯道段前向传感点沿切线外偏 f²/(2R)≈2.2cm 的几何效应也会真实出现在量测中。
- **完成一圈与停车违规**：平台中心投影弧长 u 单调增长，到达 `L−start_offset`（回到起点）后制动，停稳时记录 `car_t_lap`（比越线晚约 0.12s，停在起始位置前方约 1.1cm；14cm/s 时约 0.65cm）；停车违规统计改用真实车速。
- **离线验证**：`python3 -m unittest discover -s tests` 28 项全部通过（新增真实循线曲率/回正、丢线停车、初始偏差+噪声扰动、轨迹投影等测试）；`baseline` 参考解在抛投/动态起降 × ideal/sensor × 种子 2026/1/2/3/7 全部满分（60/60、20/20）。

**ROS 2/Gazebo 界面复测（`GUI=1 WEB_PORT=8766 PERCEPTION=camera`，最终代码）**：

- 任务一 `throw`（新启动进程后的第一次，`api_throw_test.py`）：**60/60**，用时 59.51s。1a 偏移 2.4cm；1b 3.00s；1c 伴飞起始 12.55s < B 点 13.93s；2a 释放 16.57s（u=184.5 < D 点 536）；2b 落点偏差 13.0cm；3a 21.99s 到达 H 上方；3b 触地 16.2cm/s、偏差 4.8cm；3c 4.8cm；4 59.51s 完成。
- 任务二 `land`（同进程紧接任务一，`api_land_test.py` 含暂停）：**20/20**，用时 42.70s。1a 小车 6.12s 到 B 点；1b 12.29s 降落平台，偏差 17.0cm、触地 14.8cm/s；1c 12.29s；2a 连续停留 5.00s；2b 离台复飞、巡航返航、H 落点偏差 5.6cm、触地 17.1cm/s；2c 42.70s。于 `t=6.084s` 暂停 2.5s：`t` 冻结在 6.084、`paused=True`、PX4 `armed=True/modeMain=6`，恢复后正常完成。
- 任务一 `throw`（同进程第二次，位于上条任务二之后）：**60/60**，用时 59.52s。1a 偏移 10.3cm；1b 3.00s；1c 伴飞起始 13.29s < B 点 13.95s；2a 释放 15.57s（u=171.4）；2b 落点偏差 9.1cm；3a 21.04s；3b 触地 15.9cm/s、偏差 3.5cm；4 59.52s。
- Gazebo 侧校核：运行中调用 `/gazebo/get_entity_state(car_platform)`，在上圆弧处位姿 (1.746, 4.057)m、yaw≈0.735rad 与调用时刻轨迹圆弧（圆心 (225,350)、R=75）上的位置和切线方向一致（与 API 快照的差异来自 `ros2 service call` 调用耗时期间小车继续行驶约 1.2s），截图可见平台沿上圆弧行进且台面朝向随转弯旋转。
- 备注：为抵消同一仿真进程多次运行后 PX4 起飞/接近变慢（1c 伴飞起始会从约 12.55s 漂移到约 13.3s），界面适配层的任务一小车速度由 14cm/s 调整为 13cm/s（B 点 13.93s，一圈 59.5s，仍远低于 90s 时限），两次同进程任务一均保有 ≥0.66s 的 1c 余量并满分。

#### 8.5.1 第 7 版：同进程时序/漂移修复、2b 余量与统一控制接口（2026-12-18）

**根因（PX4 `.ulg` 日志与 Gazebo 真值对照，脚本 `ulg_fit.py / ulg_vel.py / ulg_err.py / ulg_sp.py`）**：

- 同一 PX4 SITL 进程多次起降后，EKF 本地水平速度估计在落地静止（真值速度 0）时不归零：各轮开始偏置约 (0.5–5, 0.5–5)cm/s，个别轮次（如第 6 版 T3 前）达到约 (20, 21)cm/s 并在 2s 内继续增长。PX4 控制器把该虚假速度当成“需要刹停的速度”，在地面反向倾斜对抗；起飞离地瞬间推力转为横向，沿偏置方向高速漂移（T3 漂移方向与 (+20,+21)cm/s 偏置同向，达约 50cm），这是第 5/6 版爬升偏移 27.5 / 54.9cm 的直接原因。
- PX4 本地位置估计相对 Gazebo 真值还随时间长期漂移（多轮后可达 10–19cm）：位置模式 `_send_field` 以静态标定锚点为目标时产生真值稳态偏移与缓慢振荡（第 6 版 L2 返航到 H 收敛约 18s、T3 返航未落）；速度模式又受 PX4 速度环约 0.15–0.5s 滞后/积分影响，纯 P 环出现无阻尼螺旋摆动，触地前横移使 H 落点偏差达 5–14cm。

**第 7 版控制改动（`node.py`）**：

- `_send_field` 位置模式（仅 `approach`/`seek`/`escort_hold`/`recover`/`done` 使用）：当 `nd` 新鲜（0.6s）时改以 **PX4 当前本地位置估计为基准**下发真值期望位移 `n=nd[0]+(gy_eff−y)`、`e=nd[1]+(gx_eff−x)`、`d=nd[2]−(alt_eff−真值高度)`，消除本地位置漂移造成的稳态误差/目标错位；`nd` 不新鲜时回退到静态 `calib` 映射。保留真值外环与目标速度前移（`FF_VEL_LEAD=1.30`，速度阻尼 0.25，限幅 0.20m）。
- 新增 `_ekf_vb_n/_ekf_vb_e`（限幅 ±0.30m/s）：`_pilot_start` 用当前 `nd[3]/nd[4]` 初始化，`_pilot_tick` 每 tick 按 `a=dt/0.45` 低通跟踪 `(nd[3]−真值 vy, nd[4]−真值 vx)`，`_reset_pilot_state` 清零；`_send_vel_alt` 下发水平速度时叠加该偏置前馈抵消虚假速度。
- 起飞准备、`climb`、`hover`、`descend_car`、`stay`、`leave`、`return`、`descend_h` 全部改为速度模式 `_send_vel_alt`（垂直由真值高度外环换算），水平改用对真值误差的 **PD + 积分**：`climb` 1.2/0.5 + I 1.0（±0.15/±0.30）；`hover` 0.9/0.5 + I 0.8（±0.15/±0.25）；`descend_car` 平台速度前馈 + 相对平台速度阻尼 PD 0.9/0.5（±0.25）+ I 0.5（±0.12）；`return` 0.9/0.5 + I 0.8（±0.15），速度上限 `max(0.20,min(0.75,1.2d))`，满足 `d_H≤3cm 且 |v|≤8cm/s` 或超时 >14s 且 `d_H≤6cm` 转 `descend_h`，并**继承** `return` 积分继续抵消速度零偏；`descend_h` 0.9/0.5 + I 0.8（±0.15）。`_waypoint_rate_limit` 不再调用。
- 统一控制接口：ROS 参数 `controller`（默认环境 `D_TASK_CONTROLLER` 或 `px4_offboard`），`CONTROLLER=baseline|myteam|path.py` 时由 `BridgeSession` 加载 `controllers/*`，`compute()` 生成的 `Command` 经 `_apply_external_cmd` 换算为 PX4 NED 速度（`vn=vy/100, ve=vx/100, vd=−vz/100`）并处理 `release`；`command.car_speed` 或默认 `default_car_speed` 驱动同一 `LineCar`。`/api/state` 的 `sim` 增 `controller/controllerSpec/carSpeedCmd`；调试 CSV 增至 34 列（31–34 为 `_s_nom_cm`、`_ff_vx*100`、`_ff_vy*100`、`car_speed_cm`）。

**第 7 版实测（同进程连续 8 轮 + 追加 5 次抛投；`PERCEPTION=camera`、`GUI=1`、`WEB_PORT=8766`、`CONTROLLER=px4_offboard`；数据 `p0_v7.csv` / `p0_v7_test.out` / `p0_v7_more.out`，节点日志 `node_20261218_093736.log`）**：

| 轮次 | 任务 | 用时/得分 | 关键结果 |
|------|------|-----------|----------|
| L1 | land | 42.70s / 20/20 | 平台偏差 6.3cm、触地 15.3cm/s、相对水平 1.8cm/s；停留 5.21s；离台 20.19s→H 上方 27.99s→开始下降 32.65s；H 落点 2.2cm、触地 7.7cm/s |
| L2（t=6.0s 暂停） | land | 42.69s / 20/20 | 暂停期间 `t` 保持 6.112、`armed=True`、`modeMain=6`（OFFBOARD），约 1.7s；平台偏差 8.8cm、触地 15.4cm/s、相对水平 2.0cm/s；停留 5.20s；H 落点 2.2cm、触地 0.1cm/s |
| L3 | land | 50.49s / 20/20 | 平台偏差 7.1cm、触地 14.8cm/s、相对水平 3.0cm/s；停留 5.22s；H 落点 1.7cm、触地 1.1cm/s |
| T1–T5 | throw | 各 59.51–59.52s / 60/60 | 爬升偏移 3.2 / 5.7 / 3.2 / 7.4 / 8.7cm；伴飞起始 12.65 / 12.82 / 12.63 / 12.54 / 12.31s（B≈13.94s）；释放 15.33 / 14.04 / 20.39 / 18.92 / 13.65s；2b 落点 5.56 / 5.20 / 9.25 / 4.84 / 4.70cm；H 落点 1.2 / 2.8 / 2.5 / 2.3 / 2.5cm，触地 3.9 / 7.1 / 0.9 / 0.8 / 1.4cm/s |
| T6–T10（追加） | throw | 各 59.51–59.52s / 60/60 | 爬升偏移 10.7 / 6.5 / 5.6 / 8.0 / 7.7cm；伴飞起始 12.18 / 12.62 / 12.53 / 12.07 / 12.32s；释放 13.42 / 14.00 / 13.72 / 13.49 / 14.08s；2b 落点 1.90 / 4.58 / 5.19 / 5.96 / 4.48cm；H 落点 1.1 / 3.2 / 0.5 / 0.3 / 2.0cm，触地 6.5 / 0.8 / 10.5 / 0.5 / 7.2cm/s |

- **2b 落点分布（10 次抛投实测 `payload_d`）**：1.90、4.48、4.58、4.70、4.84、5.19、5.20、5.56、5.96、9.25cm；均值 5.17cm、中位数 5.02cm、标准差 1.80cm，最大 9.25cm，最小余量 15−9.25=5.75cm；10/10 命中内圈 Ø30 得 15/15 分（9/10 在 6cm 内）。相较此前 GUI 轮次 2b 余量仅 1–4cm，本次同进程多轮下 2b 全部满分。
- **外部控制器接入验证（不要求满分）**：`CONTROLLER=baseline` 启动，节点日志显示“控制器=baseline”；`/api/state` 的 `sim.controller=baseline`、`controllerSpec=baseline`、`carSpeedCmd` 全程 13.0cm/s；外部 `Command` 驱动 PX4 进入 OFFBOARD/解锁并完成释放，`payload_d=3.56cm`（命中内圈），任务 `complete` 完成，得分 39/60（失分项 1c 伴飞起始 20.06s 晚于 B、2a 释放 45.18s 晚于 D、4 未达成；离线参考解未补偿 PX4 速度环滞后）。外部模式下节点在任务 `finished` 后才对已落地无人机上锁；本次 baseline 落 H 后仍持续输出零速度指令，PX4 保持解锁并在 t=53–78.23s 短暂离地/漂移，直至任务结束后才上锁——如需外部控制器在 Gazebo 完整落地并即时上锁，需按需扩展 `Command` 的降落/上锁语义（Gazebo 满分仍使用内置 `px4_offboard`）。

---

## 9. 已知限制与注意事项

- **不使用 MAVROS**：`offboard.py` 用 pymavlink 直接收发 MAVLink，UDP 14540（PX4 SITL onboard 端口）。`MPC_TKO_RAMP_T` 通过 `param_set_send` 下发，`param_id` 必须是 bytes。
- **Gazebo Classic 11 已 EOL**，PX4 为 SITL 软件在环；结果不可直接等同于真机（无风扰/磁干扰、GPS 与模型参数是仿真值）。
- **PX4 位置估计偏差**：SITL 的 EKF 位置估计在机动与平台跟随阶段与 Gazebo 真值可差 20–80cm，因此控制大量依赖 Gazebo 真值外环；这也意味着该方案面向本仿真环境，移植真机需更换为帧内/视觉定位并与 `PERCEPTION=camera` 的观测链路配合。
- **相机标定**与 `camera_info` 不一致（实测 fx≈430px/41°，标称 56°/K≈300.9）；修改相机内参/分辨率后需重新标定 `fx/fy/cx/cy` 与延迟。
- **感知延迟与姿态**：渲染+传输延迟约 0.05s；机体大幅倾斜时基于像素的几何交点误差会增大，跟踪控制已加低通/限速/阻尼抑制，但高动态下精度仍有限。
- **WSL 网络**：地面站默认绑定 `127.0.0.1`，从 Windows 访问 `http://127.0.0.1:8765/` 依赖 WSL localhost 端口转发；若外部主机需访问，需自行调整绑定地址并处理防火墙/端口转发。
- **GUI 模式**：`GUI=1`（gzclient）已在 WSLg `DISPLAY=:0` 实测通过（见 8.4）；仍需要 WSLg 或可用的 X server，且比无界面模式多占渲染资源。
- **网页与 `/api/control`**：已在 8.4 中实测（内置浏览器打开页面、一键启动、任务切换、暂停/继续、重开；`start`/`reset`/`pause`/`resume`）。`reset` 在任务空中/进行中被禁止，需等落地上锁后使用或重启仿真；若 8765 已被其它程序（如旧版 `python run.py`）占用，请用 `WEB_PORT` 指定空闲端口并访问对应地址，不要同时开两个地面站。
- **启动时间**：一键启动到 API 可用约 35–40s；偶发 `gz model --spawn-file` 段错误/卡住，脚本会重试 3 次，失败则重跑。
- **`PERCEPTION=ideal` 仅对照**：不经过相机渲染/检测/滤波，不能作为相机感知验收结果。
- **窗口/资源**：每次仿真启动 gzserver + PX4 + ROS 节点，需要清理旧进程（`stop_sim.sh` 或重启），不要并行跑多个实例（端口与 Gazebo 端口冲突）。
