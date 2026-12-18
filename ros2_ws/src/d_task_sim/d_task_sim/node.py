"""d_task_node：PX4 SITL + Gazebo Classic + ROS 2 集成仿真主节点。

功能：
* 订阅 Gazebo `/gazebo/model_states` 获取无人机/平台真实位姿（地面真值）与速度；
* 订阅 `/d_iris/down_camera/image_raw` 真实渲染画面，由 `CameraPerception` 检测平台黑环靶标并估计位置；
* 通过 pymavlink 直连 PX4 SITL（UDP 14540），流式发送 OFFBOARD 位置设定点完成整个赛题动作；
* 平台沿赛题轨迹运动（`/gazebo/set_entity_state`），抛投物按规则弹道释放并由节点同步可视化；
* 复用原项目 `sim.judge` 规则裁判，通过内置 HTTP 服务把状态提供给原网页地面站 `web/`。
"""

import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from sensor_msgs.msg import Image
from std_srvs.srv import Empty

from . import _ensure_sim_path  # noqa: F401
from ._ensure_sim_path import project_root
from .adapter import BridgeSession
from .offboard import MavlinkOffboard
from .perception import CameraPerception
from controllers.base import default_car_speed
from sim.config import SimConfig
from sim.session import DT

REST_Z = 0.055                      # iris 静止于地面时 base_link 高度（m）


def _quat_to_matrix(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]


class DTaskNode(Node):
    def __init__(self):
        super().__init__("d_task_node")
        self.declare_parameter("task", "throw")
        self.declare_parameter("web_host", "127.0.0.1")
        self.declare_parameter("web_port", 8765)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("perception", "camera")  # camera | ideal
        self.declare_parameter("controller", os.environ.get("D_TASK_CONTROLLER", "px4_offboard"))

        task = str(self.get_parameter("task").value)
        if task not in ("throw", "land"):
            raise ValueError("task must be throw|land")
        perception_mode = str(self.get_parameter("perception").value)
        controller_spec = str(self.get_parameter("controller").value or "px4_offboard")
        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.web_host = str(self.get_parameter("web_host").value)
        self.web_port = int(self.get_parameter("web_port").value)

        self.cfg = SimConfig()
        self.session = BridgeSession(self.cfg, task=task, perception_mode=perception_mode,
                                     controller=controller_spec)
        self.lock = threading.RLock()
        self.perception = CameraPerception(
            half_fov_deg=self.cfg.perception.cam_half_fov_deg,
            width=320, height=240,
            fx=430.0, fy=430.0, cx=160.0, cy=120.0,
            latency=0.05, sigma_a=6.0, meas_std=3.5,
            noise_cm=self.cfg.perception.noise_base,
            seed=self.cfg.seed + 11)

        self.mav = MavlinkOffboard("udpin:0.0.0.0:14540")
        self.gz_models = {}
        self.gz_stamp = 0.0
        self.latest_frame = None
        self.frame_seq = 0
        self.processed_seq = 0

        self.calib = None
        self.calib_samples = []
        self._calib_started = None

        # 飞手/任务状态机
        self.pilot_phase = "idle"
        self.alt_cmd = 0.0
        self.hover_acc = 0.0
        self.escort_acc = 0.0
        self.stay_acc = 0.0
        self.search_s = 25.0
        self.phase_t0 = 0.0
        self._last_tx = self.cfg.arena.H[0] / 100.0
        self._last_ty = self.cfg.arena.H[1] / 100.0
        self._liftoff_armed = False
        self._done_disarmed = False
        self._leave_anchor = None
        self._leave_vel = None
        self._leave_decay = 0.0
        self._alt_i = 0.0
        self._send_last_now = None
        self._recent_vz = []
        self._last_hard_log = -1e9
        self._last_net_log = -1e9
        self._release_pred = None
        self._trk_x = None          # 平滑后的跟踪目标（场地米）
        self._trk_y = None
        self._ff_vx = 0.0           # 平台速度前馈估计（m/s，抵消 PX4 跟随移动目标的稳态滞后）
        self._ff_vy = 0.0
        self._land_ix = 0.0         # 下降/停靠阶段水平速度偏置积分（m/s，抵消 PX4 速度环零偏）
        self._land_iy = 0.0
        # PX4 本地速度估计相对 Gazebo 真值的偏置 (NED, m/s)：落地后 EKF 速度不归零（实测
        # 5~30cm/s 且持续数秒），直接速度模式会被 PX4 反向倾斜抵消，离地瞬间横漂；前馈补偿。
        self._ekf_vb_n = 0.0
        self._ekf_vb_e = 0.0
        self._takeoff_xy = (self.cfg.arena.H[0] / 100.0, self.cfg.arena.H[1] / 100.0)
        self._s_nom_cm = -self.cfg.car.start_offset   # 按速度规划推算的小车弧长进度 (cm)

        # 实体同步
        self._entity_targets = {}
        self._entity_inflight = set()
        self._entity_err_logged = False

        # 暂停
        self._pending_pause = None
        self._gz_paused = False
        self._pause_wall = None
        self._last_tick = None
        self._finished_logged = False
        self._auto_start_logged = False
        self._start_pending = False

        # ---- 调试：逐帧感知 CSV（设 D_TASK_DEBUG_CSV 时启用） ----
        self._debug_csv = os.environ.get("D_TASK_DEBUG_CSV", "")
        self._debug_fh = open(self._debug_csv, "a", encoding="utf-8") if self._debug_csv else None

        # ---- ROS 接口 ----
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(ModelStates, "/gazebo/model_states", self._on_model_states, qos)
        self.create_subscription(Image, "/d_iris/down_camera/image_raw", self._on_image, qos)
        self.set_cli = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.pause_cli = self.create_client(Empty, "/pause_physics")
        self.resume_cli = self.create_client(Empty, "/unpause_physics")

        self.create_timer(0.02, self._on_timer)
        self.http = BridgeHttpServer(self, self.web_host, self.web_port)
        self.http.start()
        self.get_logger().info("d_task_node 已启动：任务=%s 感知=%s 控制器=%s 地面站=http://%s:%d/" % (
            task, perception_mode, self.session._controller_name, self.web_host, self.http.port))

    # ================================================================== ROS 回调
    def _on_model_states(self, msg: ModelStates):
        now = time.time()
        models = {}
        for i, name in enumerate(msg.name):
            p = msg.pose[i]
            t = msg.twist[i]
            q = p.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            models[name] = {
                "x": p.position.x, "y": p.position.y, "z": p.position.z, "yaw": yaw,
                "vx": t.linear.x, "vy": t.linear.y, "vz": t.linear.z,
                "wz": t.angular.z,
                "qx": q.x, "qy": q.y, "qz": q.z, "qw": q.w,
            }
        with self.lock:
            self.gz_models = models
            self.gz_stamp = now

    def _on_image(self, msg: Image):
        try:
            enc = msg.encoding.lower()
            if enc not in ("rgb8", "bgr8"):
                return
            arr = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.width, 3)
            if enc == "bgr8":
                arr = arr[:, :, ::-1]
            with self.lock:
                self.latest_frame = arr.copy()
                self.frame_seq += 1
        except Exception:
            pass

    # ================================================================== 日志
    def _plog(self, text, kind="info"):
        try:
            self.session.judge._log(self.session.world.t, text, kind)
        except Exception:
            pass
        self.get_logger().info(text)

    # ================================================================== 定时主循环
    def _on_timer(self):
        now = time.time()
        self.mav.poll(now)
        with self.lock:
            self._tick_locked(now)
        if not self._gz_paused:
            self._flush_entities()

    def _apply_pause(self, desired):
        if desired == self._gz_paused:
            return True
        cli = self.pause_cli if desired else self.resume_cli
        if not cli.service_is_ready():
            return False
        cli.call_async(Empty.Request())
        self._gz_paused = desired
        if desired:
            self._pause_wall = time.time()
        elif self._pause_wall is not None:
            # 暂停/恢复后补偿阶段计时基准（仿真时间冻结，阶段超时判断仍按仿真推进时长）
            try:
                self.phase_t0 += time.time() - self._pause_wall
            except Exception:
                pass
            self._pause_wall = None
        return True

    def _hold_px4_current(self, now):
        """待命预位 / 暂停保持：直接以 PX4 当前估计位置作为设定点。

        不经过静态标定映射，避免 PX4 位置估计与旧标定锚点之间的偏差在长时间地面预位时
        积累成位置控制器积分饱和（实测待命久了会导致起飞爬升出现大幅水平偏移）。
        """
        if self.mav.fresh_ned(now, 1.0):
            self.mav.send_target_ned(float(self.mav.ned[0]), float(self.mav.ned[1]),
                                     float(self.mav.ned[2]), now)
            return
        p = self.gz_models.get("d_iris")
        if p is not None and self.calib is not None:
            alt_m = max(0.0, p["z"] - REST_Z)
            self._send_field(p["x"], p["y"], alt_m, now)

    def _anchor_calib(self, now):
        """启动瞬间用当前真值与 PX4 NED 重新对齐标定锚点（起飞前一直在地面静止）。

        待命预位期间 PX4 自身位置估计相对 Gazebo 真值可能缓慢漂移，若沿用待命初期的
        静态标定，起飞/爬升目标会偏离 H 点；在启动瞬间重锚可保证起飞从当前位置平滑开始。
        """
        cal = self.calib
        p = self.gz_models.get("d_iris")
        if cal is None or p is None or not self.mav.fresh_ned(now, 1.5):
            return
        cal["x0"], cal["y0"], cal["z_rest"] = p["x"], p["y"], p["z"]
        cal["n0"], cal["e0"], cal["d0"] = (float(self.mav.ned[0]), float(self.mav.ned[1]),
                                           float(self.mav.ned[2]))

    def _tick_locked(self, now):
        sess = self.session
        w = sess.world

        if self._pending_pause is not None:
            if self._apply_pause(self._pending_pause):
                self._pending_pause = None
        if sess.paused or self._gz_paused:
            # 暂停期间 Gazebo 物理已冻结，但 PX4 仍按自身时钟运行：保持 OFFBOARD 设定点流
            # （当前位置保持）与模式，避免 PX4 因设定点断流退出 OFFBOARD/失效保护导致恢复后漂移。
            if (w.started and not sess.finished and self.calib is not None
                    and self.mav.connected):
                if not self.mav.in_offboard():
                    self.mav.request_offboard(now)
                self._hold_px4_current(now)
            self._last_tick = now
            return

        if self._last_tick is None:
            dt = DT * 4
        else:
            dt = min(0.05, max(0.001, now - self._last_tick))
        self._last_tick = now

        # ---- 预飞行：标定 PX4 NED 与 Gazebo ENU 的映射 ----
        if self.calib is None:
            self._try_calibrate(now)

        if not w.started:
            self._idle_targets(w)
            # 复位后若 PX4 仍处于 OFFBOARD 解锁态，保持当前位置设定点，避免 OFFBOARD 丢失
            if self.calib is not None and self.mav.connected and self.mav.in_offboard() and self.mav.armed:
                self._hold_px4_current(now)
            if self.auto_start and not self._auto_start_logged:
                err = self._preflight()
                if err is not None:
                    if now - getattr(self, "_last_preflight_log", -1e9) > 3.0:
                        self._last_preflight_log = now
                        self.get_logger().warn("等待预检通过：%s" % err)
                if err is None:
                    if not (self.mav.in_offboard() and self.mav.armed):
                        # 起飞前预位：在地面保持当前 PX4 估计位置设定点，先完成 OFFBOARD 切换与解锁
                        # （这段准备发生在“一键启动”之前，不计入任务计时），
                        # 启动后无人机可立即离地爬升，避免地面等待浪费任务时间。
                        self._hold_px4_current(now)
                        self.mav.request_offboard(now)
                        self.mav.request_arm(now)
                    else:
                        try:
                            self._start_mission_locked(now)
                            self._auto_start_logged = True
                        except RuntimeError:
                            pass
            elif self._start_pending:
                # 手动“一键启动”后的起飞前准备：任务计时（w.t）尚未开始、小车静止，
                # 先在地面完成 OFFBOARD 切换与解锁（保持当前 PX4 估计位置），就绪后立即
                # 开始任务并爬升，使解锁等待不占用任务时间；待命期间保持未解锁，避免
                # 长时间武装地面待命导致 PX4 水平控制器积累误差、起飞时大幅偏移。
                if self.mav.connected:
                    if not self.mav.in_offboard():
                        self._hold_px4_current(now)
                        self.mav.request_offboard(now)
                    elif not self.mav.armed:
                        self._hold_px4_current(now)
                        self.mav.request_arm(now)
                    else:
                        try:
                            self._start_mission_locked(now)
                        except RuntimeError:
                            self._start_pending = False
            return

        if sess.finished:
            if sess.external_controller:
                # 外部控制器模式：结束后保持零速度，落地后上锁
                if w.drone_airborne or w.drone_attached:
                    if self.mav.connected and self.mav.in_offboard():
                        self.mav.send_vel_ned(0.0, 0.0, 0.0, now)
                elif self.mav.connected and self.mav.armed:
                    self.mav.request_disarm(now)
                return
            # 任务结束：done 阶段（已落地）确保强制上锁并停止设定点，避免结束后又被推起；
            # 其它阶段（超时/坠毁仍可能在空中）保持当前悬停/落地位置设定点。
            p = self.gz_models.get("d_iris")
            if self.pilot_phase == "done" and not w.drone_airborne and not w.drone_attached:
                if self.mav.armed:
                    self.mav.request_disarm(now)
                elif not self._done_disarmed:
                    self._done_disarmed = True
                    self._plog("无人机已落地并上锁，保持停机状态", "ok")
            elif self.mav.connected and self.mav.in_offboard() and p is not None:
                alt_m = max(0.0, (p["z"] - REST_Z))
                self._send_field(p["x"], p["y"], alt_m, now)
            return

        w.t += dt
        if sess.external_controller:
            # 外部控制器（controllers/*）：与离线 SimSession 相同，先算指令再推进世界
            est0 = self.perception.estimate() if self.perception.active(now, 1.0) else None
            heading = 0.0
            if est0 is not None and math.hypot(est0[2], est0[3]) > 1.0:
                heading = math.atan2(est0[3], est0[2])
            sess.car_cmd = sess.controller.compute(
                sess.make_bridge_obs(est0, heading, est0 is not None))
            sess.car_speed_cm = max(0.0, min(self.cfg.car.max_speed,
                                            float(sess.car_cmd.car_speed)))
            w.step_car(dt, sess.car_speed_cm)
        else:
            # 默认 PX4 OFFBOARD 飞手：小车速度使用与离线仿真同一规划
            sess.car_speed_cm = default_car_speed(sess.task, w.t)
            w.step_car(dt, sess.car_speed_cm)

        self._update_drone_from_gz(w, dt, now)

        # ---- 下视相机感知（ideal 模式直接使用平台真值作为对照） ----
        if sess.perception_mode == "ideal":
            cvx, cvy = w.car_vel()
            self.perception.set_ideal(w.car_pos[0], w.car_pos[1], cvx, cvy, now)
        elif self.frame_seq != self.processed_seq and self.latest_frame is not None:
            p = self.gz_models.get("d_iris")
            if p is not None:
                self.processed_seq = self.frame_seq
                R = _quat_to_matrix(p.get("qx", 0.0), p.get("qy", 0.0),
                                    p.get("qz", 0.0), p.get("qw", 1.0))
                self.perception.update_from_frame(
                    self.latest_frame, p["x"] * 100.0, p["y"] * 100.0, p["z"], R, now)
        if sess.perception_mode != "ideal":
            self.perception.predict(now, dt)
        sess._cam_radius = max(
            0.0, (w.drone_z - self.cfg.car.platform_top_z) *
            math.tan(math.radians(self.cfg.perception.cam_half_fov_deg)))

        # ---- PX4 飞手状态机 / 外部控制器速度指令 ----
        if sess.external_controller:
            self._apply_external_cmd(sess.car_cmd, w, now)
        else:
            self._pilot_tick(dt, now)

        # ---- 逐 tick 调试 CSV（设 D_TASK_DEBUG_CSV 时启用） ----
        if self._debug_fh is not None:
            est = self.perception.est
            lm = self.perception.last_meas
            lp = self.perception.last_px
            cg = self.gz_models.get("car_platform")
            di = self.gz_models.get("d_iris")
            nd = self.mav.ned
            rp = self._release_pred
            self._debug_fh.write(
                "%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.2f,%.2f,%s,%s,%s,%.3f,%.3f,%s,"
                "%.2f,%.2f,%.3f,%.3f,%.3f,%.1f,%.1f,%.3f,%.2f,%s,%.5f,%.5f,%.5f,%.5f,"
                "%.2f,%.2f,%.2f,%.2f\n" % (
                    now, w.t, w.drone_x, w.drone_y, w.drone_z, w.drone_vx, w.drone_vy, w.drone_yaw,
                    w.car_pos[0], w.car_pos[1],
                    "" if lp is None else "%.1f;%.1f" % lp,
                    "" if lm is None else "%.2f;%.2f" % lm,
                    "" if est is None else "%.2f;%.2f;%.2f;%.2f" % tuple(est),
                    self.alt_cmd, sess._cam_radius, self.pilot_phase,
                    cg["x"] * 100.0 if cg else -999.0, cg["y"] * 100.0 if cg else -999.0,
                    cg["yaw"] if cg else 0.0,
                    self._trk_x if self._trk_x is not None else self._last_tx,
                    self._trk_y if self._trk_y is not None else self._last_ty,
                    0.0 if nd is None else nd[0] * 100.0,
                    0.0 if nd is None else nd[1] * 100.0,
                    0.0 if nd is None else nd[2] * 100.0,
                    self.escort_acc,
                    "%.2f;%.2f;%.2f;%.2f;%.2f" % rp if rp is not None else "",
                    0.0 if di is None else di.get("qx", 0.0),
                    0.0 if di is None else di.get("qy", 0.0),
                    0.0 if di is None else di.get("qz", 0.0),
                    1.0 if di is None else di.get("qw", 1.0),
                    self._s_nom_cm, self._ff_vx * 100.0, self._ff_vy * 100.0,
                    self.session.car_speed_cm,
                    ))
            self._debug_fh.flush()

        # ---- 抛投物 + 规则裁判 ----
        w.step_payload(dt)
        sess.judge.update(w, dt)
        sess.check_finish()
        if sess.finished and not self._finished_logged:
            self._finished_logged = True
            try:
                sc = sess.judge.score_dict(w)
                self._plog("任务结束（%s）：仿真用时 %.2fs，得分 %.2f / %d" % (
                    sess.finish_reason, w.t, sc["total"], sc["max"]),
                    "ok" if sess.finish_reason == "complete" else "warn")
            except Exception:
                pass

        self._active_targets(w)

    # ================================================================== 起飞前标定
    def _try_calibrate(self, now):
        if (not self.mav.connected) or (not self.mav.fresh_ned(now, 0.8)):
            self.calib_samples = []
            return
        p = self.gz_models.get("d_iris")
        if p is None or self.mav.armed:
            self.calib_samples = []
            return
        if abs(p["vz"]) > 0.05 or p["z"] > REST_Z + 0.05 or p["z"] < 0.02:
            self.calib_samples = []
            return
        nx, ny, nz = self.mav.ned[0], self.mav.ned[1], self.mav.ned[2]
        if self._calib_started is None:
            self._calib_started = now
        self.calib_samples.append((p["x"], p["y"], p["z"], nx, ny, nz))
        if len(self.calib_samples) >= 25 and now - self._calib_started >= 1.0:
            n = float(len(self.calib_samples))
            mx = sum(s[0] for s in self.calib_samples) / n
            my = sum(s[1] for s in self.calib_samples) / n
            mz = sum(s[2] for s in self.calib_samples) / n
            mn = sum(s[3] for s in self.calib_samples) / n
            me = sum(s[4] for s in self.calib_samples) / n
            md = sum(s[5] for s in self.calib_samples) / n
            self.calib = {"x0": mx, "y0": my, "z_rest": mz, "n0": mn, "e0": me, "d0": md}
            self.get_logger().info(
                "PX4↔Gazebo 坐标标定完成：gz_rest=(%.3f,%.3f,%.3f) ned_rest=(%.3f,%.3f,%.3f)" % (
                    mx, my, mz, mn, me, md))

    # ================================================================== PX4 目标发送
    def _alt_outer(self, alt_m, now, p):
        """高度外环：返回送给 PX4 的等效高度目标（m）。

        * 上行允许较大正向修正加速爬升/抵消 PX4 高度跟踪偏慢与常值偏差；
        * 巡航段下行限制 -0.12 保持平稳；
        * 下降段（目标高度 <0.95m）对负误差积分并允许更大负修正，抵消 PX4 本地高度
          估计的常值零偏（否则零偏为正时无人机会悬停在离地十余厘米处不触地），
          积分限幅避免触地后弹跳或下降速率过大。
        """
        if p is None:
            return alt_m
        actual_alt = max(0.0, p["z"] - REST_Z)
        ez = alt_m - actual_alt
        dt_s = 0.02 if self._send_last_now is None else max(0.0, min(0.05, now - self._send_last_now))
        self._send_last_now = now
        if alt_m >= 0.95 or actual_alt < 0.02:
            self._alt_i = 0.0
        elif ez < 0.0:
            self._alt_i = max(-0.35, min(0.0, self._alt_i + 0.8 * ez * dt_s))
        neg_lim = -0.40 if alt_m < 0.95 else -0.12
        return alt_m + max(neg_lim, min(0.60, 2.5 * ez + self._alt_i))

    FF_VEL_LEAD = 1.30     # 目标速度前馈系数（抵消 PX4 位置环对移动目标的稳态滞后 ~1.05s + 阻尼项 0.25s）

    def _send_field(self, gx_m, gy_m, alt_m, now, ff_vx=0.0, ff_vy=0.0, kp=1.0, cap=None):
        """向 PX4 发送赛题场地目标：gx/gy 为 Gazebo(ENU) 水平坐标 m，alt_m 为基准离地高度 m。

        PX4 SITL 仅靠 GPS/IMU 估计时悬停存在厘米级漂移，这里用 Gazebo 地面真值做位置外环
        修正（等效提高位置刚度），把实际位姿拉向目标；不改变 PX4 内部姿态/速度控制。
        ff_vx/ff_vy 为目标的水平速度前馈 (m/s)：PX4 位置环跟随移动目标时真值会滞后
        约等速×1.05s，按目标速度前移设定点可在不提高外环增益（避免低频振荡）的前提下
        消除稳态滞后，使伴飞相对速度与抛投预测落点更可控。
        """
        cal = self.calib
        if cal is None:
            return
        p = self.gz_models.get("d_iris")
        if p is not None:
            ex = gx_m - p["x"]
            ey = gy_m - p["y"]
            if cap is None:
                cap = 0.35 if self.pilot_phase == "descend_car" else 0.20
            # 位置误差比例 + 真值速度阻尼：抑制跟踪移动目标时的欠阻尼摆动（相对速度超限）。
            gx_eff = gx_m + self.FF_VEL_LEAD * ff_vx + max(
                -cap, min(cap, kp * ex - 0.25 * p.get("vx", 0.0)))
            gy_eff = gy_m + self.FF_VEL_LEAD * ff_vy + max(
                -cap, min(cap, kp * ey - 0.25 * p.get("vy", 0.0)))
            alt_eff = self._alt_outer(alt_m, now, p)
        else:
            gx_eff, gy_eff, alt_eff = gx_m, gy_m, alt_m
        # 若仍处于起飞前地面（目标高度接近 0），不做水平外环修正以免把静止的机推走
        if alt_m <= 0.05 and (p is not None) and p["z"] < REST_Z + 0.06:
            gx_eff, gy_eff = gx_m, gy_m
        nd = self.mav.ned
        if p is not None and nd is not None and self.mav.fresh_ned(now, 0.6):
            # 以 PX4 当前本地位置估计为基准下发“真值期望位移”：PX4 本地估计长期漂移
            # （实测数厘米至十几厘米）不会造成稳态偏差或目标映射错位；高度同理。
            truth_alt = max(0.0, p["z"] - REST_Z)
            n = float(nd[0]) + (gy_eff - p["y"])
            e = float(nd[1]) + (gx_eff - p["x"])
            d = float(nd[2]) - (alt_eff - truth_alt)
            self.mav.send_target_ned(n, e, d, now)
            return
        n = cal["n0"] + (gy_eff - cal["y0"])
        e = cal["e0"] + (gx_eff - cal["x0"])
        d = cal["d0"] - alt_eff
        self.mav.send_target_ned(n, e, d, now)

    def _update_ekf_bias(self, w, dt, now):
        """低通估计 PX4 本地速度与真值速度之差 (NED, m/s)，供速度模式前馈抵消。"""
        nd = self.mav.ned
        if nd is None or not self.mav.fresh_ned(now, 0.6):
            return
        bn = max(-0.30, min(0.30, float(nd[3]) - w.drone_vy / 100.0))
        be = max(-0.30, min(0.30, float(nd[4]) - w.drone_vx / 100.0))
        a = max(0.0, min(0.30, dt / 0.45))
        self._ekf_vb_n += a * (bn - self._ekf_vb_n)
        self._ekf_vb_e += a * (be - self._ekf_vb_e)

    def _send_vel_alt(self, vn, ve, alt_m, now):
        """水平速度 (NED, m/s) + 高度外环换算的垂直速度，纯速度模式发送（stay/leave）。"""
        cal = self.calib
        if cal is None:
            return
        p = self.gz_models.get("d_iris")
        vd = 0.0
        if p is not None:
            actual_alt = max(0.0, p["z"] - REST_Z)
            err = alt_m - actual_alt
            # 正=爬升；限幅：爬升≤1.0m/s、下降≤0.8m/s（NED 下向为正，故取负号）
            climb = max(-0.8, min(1.0, 2.2 * err))
            vd = -climb
        self.mav.send_vel_ned(vn + self._ekf_vb_n, ve + self._ekf_vb_e, vd, now)

    # ================================================================== 外部控制器指令执行
    def _apply_external_cmd(self, cmd, w, now):
        """把控制器 Command 换算为 PX4 NED 速度设定点并执行抛投。

        场地坐标 x→东(e)、y→北(n)、z 向上；PX4 NED 下向为正，故 vd = -vz。
        """
        mav = self.mav
        if not mav.connected:
            return
        if not mav.in_offboard():
            mav.request_offboard(now)
            return
        if not mav.armed:
            mav.request_arm(now)
            return
        mav.send_vel_ned(float(cmd.vy) / 100.0, float(cmd.vx) / 100.0,
                         -float(cmd.vz) / 100.0, now)
        if cmd.release:
            w.release_payload()

    # ================================================================== 盲搜航点平滑
    def _search_waypoint(self, w, dt, vmax=0.75, advance=35.0, reach=0.18):
        """无视觉目标时沿赛道平滑推进的虚拟航点（m）。

        直接把静态航点作为 PX4 位置目标会让无人机以 1m/s 以上高速冲过航点、
        发现小车后无法及时减速而大幅过冲振荡。这里把虚拟目标的速度限制在
        vmax 以内，使接近过程平滑可刹停；视觉恢复后由 `_track_target` 无缝接管。
        """
        if self._trk_x is None or self._trk_y is None:
            self._trk_x = float(self._last_tx)
            self._trk_y = float(self._last_ty)
        for _ in range(4):
            wp = w.track.point(self.search_s % w.track.length)
            wx, wy = wp[0] / 100.0, wp[1] / 100.0
            dx, dy = wx - self._trk_x, wy - self._trk_y
            dist = math.hypot(dx, dy)
            if dist <= reach:
                self.search_s = (self.search_s + advance) % w.track.length
                continue
            lim = vmax * max(dt, 0.0)
            if dist <= lim:
                self._trk_x, self._trk_y = wx, wy
                self.search_s = (self.search_s + advance) % w.track.length
            else:
                k = lim / dist
                self._trk_x += dx * k
                self._trk_y += dy * k
            break
        self._last_tx, self._last_ty = self._trk_x, self._trk_y
        return self._trk_x, self._trk_y

    def _nominal_car_xy(self, w):
        """按统一速度规划推算小车当前弧长进度与位置（cm）。"""
        speed = float(self.session.car_speed_cm)
        tau = self.cfg.car.speed_tau
        s = max(-self.cfg.car.start_offset, self._s_nom_cm - tau * speed)
        px, py = w.track.point(s % w.track.length)
        return px, py, s

    def _nominal_car_target(self, w, dt):
        """盲搜阶段：平滑跟随按速度规划推算的小车前方轨迹点（m）。

        下视相机要等平台靶标完整入画（约 20cm 内）才检出。此前按固定 0.75m/s 冲刺
        远处航点，会在小车后方高速追近：首次检出时相对速度可达 1m/s 以上，制动过冲
        30-50cm 并振荡数秒，伴飞能否在 B 点前形成受时序抖动影响（重复运行偶发失败）。
        这里改用与小车同源的速度规划推算其位置，虚拟目标以略高于小车的速度平滑跟上
        并随其同速前移，使小车在低相对速度下进入视场，检出后跟踪目标几乎无跳变。
        """
        _, _, s = self._nominal_car_xy(w)
        ax, ay = w.track.point((s + 8.0) % w.track.length)
        # 盲搜目标缓慢前移，不使用速度前馈（避免虚拟目标高速追赶时设定点过度前移）
        self._ff_vx *= 0.90
        self._ff_vy *= 0.90
        return self._waypoint_rate_limit(ax / 100.0, ay / 100.0, dt,
                                         vmax_far=0.80, vmax_mid=0.45,
                                         vmax_near=0.30, dist_mid=0.55,
                                         dist_near=0.22)

    # ================================================================== PX4 坐标系保持
    def _px4_frame_xy(self, now):
        """把 PX4 当前自身位置估计 (NED) 反算为 Gazebo 场地坐标 (m)。

        无新鲜 NED 时退回 Gazebo 真值。用于 stay/leave：以 PX4 自身坐标系中的一点作为
        保持目标，使其位置误差为零，不受 EKF 位置估计偏差影响。
        """
        cal = self.calib
        if cal is not None and self.mav.ned is not None and self.mav.fresh_ned(now, 1.0):
            n_p, e_p = self.mav.ned[0], self.mav.ned[1]
            return (cal["x0"] + (e_p - cal["e0"]),
                    cal["y0"] + (n_p - cal["n0"]))
        p = self.gz_models.get("d_iris")
        if p is not None:
            return p["x"], p["y"]
        return self._last_tx, self._last_ty

    # ================================================================== 限速虚拟目标
    def _waypoint_rate_limit(self, gx_m, gy_m, dt, vmax_far=0.75, vmax_mid=0.50,
                             vmax_near=0.20, dist_mid=0.45, dist_near=0.20):
        """把虚拟目标 `_trk_x/_trk_y` 以距离分段限速的方式平滑移向 (gx_m, gy_m)。

        用于返航到 H 等大范围转移：若直接把远端目标交给 PX4 位置环，飞机会以数 m/s
        高速冲过目标，地面真值水平外环在误差大时饱和，反而在目标两侧来回振荡；
        限速虚拟目标使接近速度逐级降低（末段 20cm/s），从而平稳落入目标上方。
        """
        if self._trk_x is None or self._trk_y is None:
            self._trk_x = float(self._last_tx)
            self._trk_y = float(self._last_ty)
        dx = gx_m - self._trk_x
        dy = gy_m - self._trk_y
        rem = math.hypot(dx, dy)
        if rem <= 1e-6:
            self._trk_x, self._trk_y = gx_m, gy_m
        else:
            if rem > dist_mid:
                vmax = vmax_far
            elif rem > dist_near:
                vmax = vmax_mid
            else:
                vmax = vmax_near
            lim = vmax * max(dt, 0.0)
            if rem <= lim:
                self._trk_x, self._trk_y = gx_m, gy_m
            else:
                k = lim / rem
                self._trk_x += dx * k
                self._trk_y += dy * k
        self._last_tx, self._last_ty = self._trk_x, self._trk_y
        return self._trk_x, self._trk_y

    # ================================================================== 跟踪目标平滑
    def _track_target(self, ex, ey, evx, evy, dt, lead=0.22, vmax_far=1.00,
                      vmax_mid=0.65, vmax_near=0.25, cvx=None, cvy=None):
        """把相机估计 (cm) 变为平滑的场地跟踪目标 (m)。

        相机画面存在渲染/传输延迟，直接用瞬时估计作设定点会激励无人机来回摆动，
        导致相对速度超标、难以满足伴飞条件。这里对目标做一阶低通 + 速度限幅：
        远距离允许较快接近，贴近平台时慢速跟踪，使估计滞后误差保持在几厘米内。

        cvx/cvy 为平台真实速度 (cm/s)。KF 估计速度在快速接近/转弯时会被延迟测量放大
        （实测 20cm/s vs 实际 13cm/s），若用作前馈会让设定点反复冲到平台前方 10-25cm，
        造成相机丢目标与伴飞形成延迟；这里前馈与速度前导改用平台真实速度。
        """
        fx = evx if cvx is None else cvx
        fy = evy if cvy is None else cvy
        raw_x = (ex + fx * lead) / 100.0
        raw_y = (ey + fy * lead) / 100.0
        if self._trk_x is None or self._trk_y is None:
            # 从当前设定点起步，避免设定点跳变
            self._trk_x = float(self._last_tx)
            self._trk_y = float(self._last_ty)
        d_far = math.hypot(raw_x - self._trk_x, raw_y - self._trk_y)
        # 一阶低通（50Hz tick 下 α=0.25 约 0.08s 时间常数）
        alpha = 0.25
        nx = self._trk_x + alpha * (raw_x - self._trk_x)
        ny = self._trk_y + alpha * (raw_y - self._trk_y)
        if d_far > 0.60:
            vmax = vmax_far
        elif d_far > 0.25:
            vmax = vmax_mid
        else:
            vmax = vmax_near
        dx = nx - self._trk_x
        dy = ny - self._trk_y
        step = math.hypot(dx, dy)
        lim = vmax * max(dt, 0.0)
        if step > lim and step > 1e-9:
            k = lim / step
            dx *= k
            dy *= k
        self._trk_x += dx
        self._trk_y += dy
        # 平滑后的平台速度前馈 (m/s)
        a_v = 0.12
        self._ff_vx += a_v * (fx / 100.0 - self._ff_vx)
        self._ff_vy += a_v * (fy / 100.0 - self._ff_vy)
        return self._trk_x, self._trk_y

    # ================================================================== 无人机状态适配
    def _touchdown_vz(self, fallback):
        recent = list(self._recent_vz[-5:]) + [fallback]
        return min(recent)

    def _update_drone_from_gz(self, w, dt, now):
        p = self.gz_models.get("d_iris")
        if p is None:
            return
        px, py = p["x"] * 100.0, p["y"] * 100.0
        z_cm = max(0.0, (p["z"] - REST_Z) * 100.0)
        vx_cm, vy_cm, vz_cm = p["vx"] * 100.0, p["vy"] * 100.0, p["vz"] * 100.0
        prev_z = w.drone_z
        top = self.cfg.car.platform_top_z
        Hx, Hy = self.cfg.arena.H

        self._recent_vz.append(vz_cm)
        if len(self._recent_vz) > 8:
            self._recent_vz.pop(0)

        # ---- 地面起飞 ----
        if (not w.drone_airborne) and (not w.drone_attached) and \
                w.drone_landed_on == "ground" and z_cm > 2.5:
            w.drone_airborne = True
            w.drone_landed_on = None
            w.emit("takeoff", x=round(px, 2), y=round(py, 2),
                   d_h=round(math.hypot(px - Hx, py - Hy), 2))
            self._plog("无人机自起降点 H 起飞离地", "ok")

        # ---- 自小车平台起飞 ----
        if w.drone_attached and self._liftoff_armed and z_cm > top + 2.0 and vz_cm > 2.0:
            w.drone_attached = False
            w.drone_airborne = True
            w.drone_landed_on = None
            self._liftoff_armed = False
            w.emit("takeoff_from_car", x=round(px, 2), y=round(py, 2), z=round(z_cm, 2))
            self._plog("无人机自主起飞离开小车平台", "ok")

        # ---- 降落接触检测 ----
        if w.drone_airborne and not w.drone_attached:
            # 平台接触：仅在下达降落阶段判定
            if self.pilot_phase == "descend_car" and z_cm <= top + 1.2 and \
                    prev_z > top - 1.5 and vz_cm <= 3.0:
                lx, ly = w.world_to_car(px, py)
                half = self.cfg.car.platform_size / 2.0
                if abs(lx) <= half + 1.0 and abs(ly) <= half + 1.0:
                    car_vx, car_vy = w.car_vel()
                    rel = math.hypot(vx_cm - car_vx, vy_cm - car_vy)
                    vz_td = self._touchdown_vz(vz_cm)
                    d_center = math.hypot(lx, ly)
                    soft = (abs(vz_td) <= self.cfg.drone.soft_touch_vz and
                            rel <= self.cfg.drone.soft_touch_rel_xy)
                    if abs(vz_td) > self.cfg.drone.rough_touch_vz:
                        if now - self._last_hard_log > 1.0:
                            self._last_hard_log = now
                            w.emit("land_car_hard", vz=round(vz_td, 2), rel=round(rel, 2),
                                   d=round(d_center, 2), x=round(px, 2), y=round(py, 2))
                            self._plog("硬着陆平台（触地 %.1fcm/s），弹跳" % abs(vz_td), "bad")
                    else:
                        w.drone_attached = True
                        w.drone_airborne = False
                        w.drone_landed_on = "car"
                        w.attached_lx, w.attached_ly = lx, ly
                        w.emit("land_car", vz=round(vz_td, 2), rel=round(rel, 2),
                               d=round(d_center, 2), soft=bool(soft),
                               x=round(px, 2), y=round(py, 2), u=round(w.car_u, 2))
                        self._plog("降落至小车平台：偏差 %.1fcm，触地 %.1fcm/s，相对水平 %.1fcm/s（%s）" % (
                            d_center, abs(vz_td), rel, "平稳" if soft else "不平稳"),
                            "ok" if soft and d_center <= self.cfg.scoring.platform_land_radius else "warn")
            # 地面接触
            if w.drone_airborne and z_cm <= 1.2 and prev_z > 1.2 and vz_cm <= 3.0:
                vz_td = self._touchdown_vz(vz_cm)
                w.drone_airborne = False
                w.drone_landed_on = "ground"
                d_h = math.hypot(px - Hx, py - Hy)
                w.emit("ground_touch", x=round(px, 2), y=round(py, 2),
                       vz=round(vz_td, 2), d_h=round(d_h, 2))
                self._plog("无人机触地：距 H 中心 %.1fcm，触地速度 %.1fcm/s" % (d_h, abs(vz_td)),
                           "ok" if d_h <= 37.5 else "bad")

        # ---- 安全网 / 高度限位 ----
        if w.drone_airborne:
            a = self.cfg.arena
            if px < 1.0 or px > a.width - 1.0 or py < 1.0 or py > a.height - 1.0 or \
                    w.drone_z > self.cfg.drone.ceiling_z:
                if now - self._last_net_log > 1.0:
                    self._last_net_log = now
                    w.net_hits += 1
                    w.emit("net_hit", x=round(px, 2), y=round(py, 2), z=round(w.drone_z, 2))
                    self._plog("警告：无人机触碰场地安全网", "bad")

        # ---- 写入裁判视角状态 ----
        w.drone_x, w.drone_y = px, py
        if w.drone_attached:
            w.drone_z = top
            w.drone_vx, w.drone_vy = w.car_vel()
            w.drone_vz = 0.0
        elif (not w.drone_airborne) and w.drone_landed_on == "ground":
            w.drone_z = 0.0
            w.drone_vx = w.drone_vy = w.drone_vz = 0.0
        else:
            w.drone_z = z_cm
            w.drone_vx, w.drone_vy, w.drone_vz = vx_cm, vy_cm, vz_cm
        w.drone_yaw = p["yaw"]

    # ================================================================== 飞手状态机
    def _reset_pilot_state(self):
        self.pilot_phase = "idle"
        self.alt_cmd = 0.0
        self.hover_acc = 0.0
        self.escort_acc = 0.0
        self.stay_acc = 0.0
        self.search_s = 25.0
        self.phase_t0 = time.time()
        self._last_tx = self.cfg.arena.H[0] / 100.0
        self._last_ty = self.cfg.arena.H[1] / 100.0
        self._liftoff_armed = False
        self._done_disarmed = False
        self._leave_anchor = None
        self._leave_vel = None
        self._leave_decay = 0.0
        self._alt_i = 0.0
        self._send_last_now = None
        self._recent_vz = []
        self._release_pred = None
        self._trk_x = None
        self._trk_y = None
        self._ff_vx = 0.0
        self._ff_vy = 0.0
        self._land_ix = 0.0
        self._land_iy = 0.0
        self._ekf_vb_n = 0.0
        self._ekf_vb_e = 0.0
        self._takeoff_xy = (self.cfg.arena.H[0] / 100.0, self.cfg.arena.H[1] / 100.0)
        self._s_nom_cm = -self.cfg.car.start_offset
        self.perception.reset()

    def _pilot_start(self, now):
        self._anchor_calib(now)
        self._reset_pilot_state()
        # 启动瞬间用 PX4 当前速度估计相对静止真值初始化偏置，起飞前即可前馈抵消
        nd = self.mav.ned
        if nd is not None and self.mav.fresh_ned(now, 0.6):
            self._ekf_vb_n = max(-0.30, min(0.30, float(nd[3])))
            self._ekf_vb_e = max(-0.30, min(0.30, float(nd[4])))
        # 记录起飞点：爬升阶段保持该点正上方垂直起飞（上一轮降落偏差不引入水平摆动），
        # 到达巡航高度后再在悬停阶段回到 H 上方。直接取启动瞬间 Gazebo 真值位置，
        # 避免标定锚点（可能因 NED 不新鲜未更新）与真值位置不一致导致爬升横漂。
        p = self.gz_models.get("d_iris")
        if p is not None:
            self._takeoff_xy = (p["x"], p["y"])
        elif self.calib is not None:
            # cal["x0"]/["y0"] 已是场地坐标 (m)
            self._takeoff_xy = (self.calib["x0"], self.calib["y0"])
        self._plog("起飞点锚定：gz=(%.3f,%.3f)m calib=(%s) ned=(%s)" % (
            self._takeoff_xy[0], self._takeoff_xy[1],
            "None" if self.calib is None else "%.3f,%.3f" % (self.calib["x0"], self.calib["y0"]),
            "None" if self.mav.ned is None else "%.1f,%.1fcm" % (
                self.mav.ned[1] * 100.0, self.mav.ned[0] * 100.0)), "info")
        self.pilot_phase = "takeoff"
        self.phase_t0 = now
        self._liftoff_armed = False

    def _pilot_tick(self, dt, now):
        w = self.session.world
        task = self.session.task
        mav = self.mav
        Hx, Hy = self.cfg.arena.H
        Hx_m, Hy_m = Hx / 100.0, Hy / 100.0
        top = self.cfg.car.platform_top_z
        cruise = self.cfg.drone.cruise_alt
        ph = self.pilot_phase

        if ph == "idle":
            return
        self._update_ekf_bias(w, dt, now)
        if ph == "done":
            # 落地后保持安全：不再对 H 做水平/高度外环修正（避免落地后又被推起漂移），
            # 仅在 PX4 仍解锁时冻结当前实际位置保持设定点流并请求上锁；
            # 上锁确认后停止发送设定点，等待小车完成一圈/任务计时。
            if w.drone_attached or w.drone_airborne:
                self._send_field(Hx_m, Hy_m, 0.0, now)
                return
            if mav.armed:
                p = self.gz_models.get("d_iris")
                if p is not None:
                    self._send_field(p["x"], p["y"], max(0.0, p["z"] - REST_Z), now)
                mav.request_disarm(now)
            elif not self._done_disarmed:
                self._done_disarmed = True
                self._plog("无人机已落地并上锁，保持停机状态", "ok")
            return

        # 按本 tick 实际下发的小车速度指令积分名义弧长进度（用于盲搜目标推算）
        self._s_nom_cm += float(self.session.car_speed_cm) * dt

        # ---- 起飞准备：OFFBOARD + 解锁（保持零水平速度与微小离地高度，避免地面滑移） ----
        if ph == "takeoff":
            self._send_vel_alt(0.0, 0.0, 0.03, now)
            if not mav.connected:
                return
            if not mav.in_offboard():
                mav.request_offboard(now)
                return
            if not mav.armed:
                mav.request_arm(now)
                return
            self.alt_cmd = 0.03
            p = self.gz_models.get("d_iris")
            if p is not None:
                # 离地瞬间以当前真值位置作为垂直爬升锚点（不受标定映射偏差影响）
                self._takeoff_xy = (p["x"], p["y"])
            self._land_ix = 0.0
            self._land_iy = 0.0
            self.pilot_phase = "climb"
            self.phase_t0 = now
            self._plog("PX4 已进入 OFFBOARD 并解锁，开始垂直起飞", "ok")
            return

        # ---- 垂直爬升至 150±10cm（速度模式 + PD 回中，前馈抵消 EKF 速度偏置） ----
        if ph == "climb":
            self.alt_cmd = min(1.50, self.alt_cmd + 0.90 * dt)
            ex = self._takeoff_xy[0] - w.drone_x / 100.0
            ey = self._takeoff_xy[1] - w.drone_y / 100.0
            self._land_ix = max(-0.15, min(0.15, self._land_ix + 1.0 * ex * dt))
            self._land_iy = max(-0.15, min(0.15, self._land_iy + 1.0 * ey * dt))
            ve = self._land_ix + max(-0.30, min(0.30, 1.2 * ex - 0.5 * w.drone_vx / 100.0))
            vn = self._land_iy + max(-0.30, min(0.30, 1.2 * ey - 0.5 * w.drone_vy / 100.0))
            self._send_vel_alt(vn, ve, self.alt_cmd, now)
            if w.drone_z >= cruise - 8.0:
                self.phase_t0 = now
                self._land_ix = 0.0
                self._land_iy = 0.0
                if task == "throw":
                    self.pilot_phase = "hover"
                    self.hover_acc = 0.0
                else:
                    self.pilot_phase = "seek"
                    self.search_s = max(0.0, w.track.s_B - 15.0)
            return

        # ---- 抛投任务：H 上方稳定悬停 3s ----
        if task == "throw" and ph == "hover":
            self.alt_cmd = 1.50
            ex_h = Hx_m - w.drone_x / 100.0
            ey_h = Hy_m - w.drone_y / 100.0
            self._land_ix = max(-0.15, min(0.15, self._land_ix + 0.8 * ex_h * dt))
            self._land_iy = max(-0.15, min(0.15, self._land_iy + 0.8 * ey_h * dt))
            ve = self._land_ix + max(-0.25, min(0.25, 0.9 * ex_h - 0.5 * w.drone_vx / 100.0))
            vn = self._land_iy + max(-0.25, min(0.25, 0.9 * ey_h - 0.5 * w.drone_vy / 100.0))
            self._send_vel_alt(vn, ve, 1.50, now)
            alt_ok = abs(w.drone_z - cruise) <= self.cfg.drone.cruise_tol
            cond = (alt_ok and math.hypot(w.drone_x - Hx, w.drone_y - Hy) <= self.cfg.scoring.hover_radius
                    and math.hypot(w.drone_vx, w.drone_vy) <= self.cfg.scoring.hover_speed_tol
                    and abs(w.drone_vz) <= self.cfg.scoring.hover_speed_tol)
            self.hover_acc = self.hover_acc + dt if cond else 0.0
            if self.hover_acc >= self.cfg.scoring.hover_hold_time + 0.04 or (now - self.phase_t0 > 16.0):
                self._plog("起降点上方稳定悬停完成（%.2fs），开始接近小车" % self.hover_acc, "ok")
                self.pilot_phase = "approach"
                self.phase_t0 = now
                self.escort_acc = 0.0
                self._ff_vx = 0.0
                self._ff_vy = 0.0
                self._land_ix = 0.0
                self._land_iy = 0.0
                self._trk_x = self._trk_y = None
                self.search_s = max(0.0, w.track.s_B - 15.0)
            return

        # ---- 抛投任务：接近并伴飞、抛投 ----
        if task == "throw" and ph == "approach":
            est = self.perception.estimate() if self.perception.active(now, 0.9) else None
            if est is None:
                tx_m, ty_m = self._nominal_car_target(w, dt)
                self._send_field(tx_m, ty_m, 1.50, now)
                self.escort_acc = 0.0
                return
            ex, ey, evx, evy = est
            car_px, car_py = w.car_pos
            car_vx, car_vy = w.car_vel()
            # 接近段略提高远/中距离目标推进速度，为 B 点前形成伴飞留出时间余量
            # （接近末段仍在 0.25m 内降速到 vmax_near，保持平稳不超相对速度限）
            tx_m, ty_m = self._track_target(ex, ey, evx, evy, dt, lead=0.22,
                                            vmax_far=1.30, vmax_mid=0.85,
                                            cvx=car_vx, cvy=car_vy)
            self._last_tx, self._last_ty = tx_m, ty_m
            self._send_field(tx_m, ty_m, 1.50, now, self._ff_vx, self._ff_vy)
            self.alt_cmd = 1.50

            d_car = math.hypot(w.drone_x - car_px, w.drone_y - car_py)
            rel_v = math.hypot(w.drone_vx - car_vx, w.drone_vy - car_vy)
            escort = (abs(w.drone_z - cruise) <= self.cfg.drone.cruise_tol
                      and d_car <= self.cfg.scoring.escort_radius - 1.0
                      and rel_v <= self.cfg.scoring.escort_rel_speed_tol - 2.0)
            self.escort_acc = self.escort_acc + dt if escort else 0.0
            t_fall = math.sqrt(2.0 * max(w.drone_z - top, 5.0) / self.cfg.payload.gravity)
            px_pred = (w.drone_x - car_px) + (w.drone_vx - car_vx) * t_fall
            py_pred = (w.drone_y - car_py) + (w.drone_vy - car_vy) * t_fall
            d_pred = math.hypot(px_pred, py_pred)
            before_D = w.car_u < w.track.s_D - 25.0
            fresh = self.perception.active(now, 0.6)
            self._release_pred = (d_pred, d_car, rel_v, w.car_u, self.escort_acc)
            common_ok = before_D and escort and fresh and abs(w.drone_z - cruise) <= 9.0
            # 分级释放：优先等待预测落点 ≤5cm（2b 余量 >10cm）；若跟踪抖动迟迟达不到，
            # 在接近 D 点或伴飞超时后依次放宽到 9cm / 14cm，保证 2a 与 2b 部分分。
            release = False
            if common_ok and self.escort_acc >= 1.15:
                if d_pred <= 5.0:
                    release = True
                elif d_pred <= 9.0 and (w.car_u > w.track.s_D - 120.0
                                        or now - self.phase_t0 > 12.0):
                    release = True
                elif d_pred <= 14.0 and (w.car_u > w.track.s_D - 60.0
                                         or now - self.phase_t0 > 18.0):
                    release = True
            if release:
                if w.release_payload():
                    self._plog("抛投释放：预测落点偏差 %.1fcm（当前距平台 %.1fcm，相对速度 %.1fcm/s，u=%.1f）" % (
                        d_pred, d_car, rel_v, w.car_u), "ok")
                    self.pilot_phase = "escort_hold"
                    self.phase_t0 = now
            return

        if task == "throw" and ph == "escort_hold":
            est = self.perception.estimate() if self.perception.active(now, 1.2) else None
            if est is not None:
                ex, ey, evx, evy = est
                car_vx, car_vy = w.car_vel()
                tx_m, ty_m = self._track_target(ex, ey, evx, evy, dt, lead=0.18,
                                                cvx=car_vx, cvy=car_vy)
                self._last_tx, self._last_ty = tx_m, ty_m
            self._send_field(self._last_tx, self._last_ty, 1.50, now,
                             self._ff_vx, self._ff_vy)
            if now - self.phase_t0 >= 1.35:
                self.pilot_phase = "return"
                self.phase_t0 = now
                self._ff_vx = 0.0
                self._ff_vy = 0.0
                self._trk_x = self._trk_y = None
                self._last_tx = w.drone_x / 100.0
                self._last_ty = w.drone_y / 100.0
            return

        # ---- 动态起降任务：搜索/伴飞接近小车平台 ----
        if task == "land" and ph == "seek":
            self.alt_cmd = 1.50
            est = self.perception.estimate() if self.perception.active(now, 0.9) else None
            if est is not None:
                ex, ey, evx, evy = est
                car_vx, car_vy = w.car_vel()
                tx_m, ty_m = self._track_target(ex, ey, evx, evy, dt, lead=0.20,
                                                cvx=car_vx, cvy=car_vy)
                self._last_tx, self._last_ty = tx_m, ty_m
                self._send_field(tx_m, ty_m, 1.50, now, self._ff_vx, self._ff_vy)
                err = math.hypot(ex - w.drone_x, ey - w.drone_y)
                rel = math.hypot(evx - w.drone_vx, evy - w.drone_vy)
                # 锁定条件：无人机已到平台上方 10cm 内、相对速度小、高度在巡航带内。
                if err <= 10.0 and rel <= 13.0 and abs(w.drone_z - cruise) <= 8.0:
                    self.pilot_phase = "descend_car"
                    self.phase_t0 = now
                    self.alt_cmd = 1.50
                    self._land_ix = 0.0
                    self._land_iy = 0.0
                    self._plog("已锁定运动平台上方（距平台 %.1fcm，相对速度 %.1fcm/s），开始下降" % (err, rel), "ok")
                return
            tx_m, ty_m = self._nominal_car_target(w, dt)
            self._send_field(tx_m, ty_m, 1.50, now)
            return

        if task == "land" and ph == "descend_car":
            est = self.perception.estimate() if self.perception.active(now, 3.0) else None
            if est is None:
                self._plog("下降过程中平台靶标丢失，复飞至 1.5m 重新搜索", "warn")
                self.pilot_phase = "recover"
                self.alt_cmd = max(0.16, w.drone_z / 100.0)
                self.phase_t0 = now
                self._land_ix = 0.0
                self._land_iy = 0.0
                return
            ex, ey, evx, evy = est
            cvx, cvy = w.car_vel()
            if self.perception.active(now, 0.30):
                tx_m, ty_m = self._track_target(ex, ey, evx, evy, dt, lead=0.16,
                                                cvx=cvx, cvy=cvy)
            else:
                # 低空时平台靶标移出下视相机视场：沿平台真实速度推进目标并同步前馈，
                # 避免 KF 外推速度误差累积落点偏差。
                self._trk_x = None
                self._trk_y = None
                tx_m = self._last_tx + (cvx / 100.0) * dt
                ty_m = self._last_ty + (cvy / 100.0) * dt
                self._ff_vx += 0.25 * (cvx / 100.0 - self._ff_vx)
                self._ff_vy += 0.25 * (cvy / 100.0 - self._ff_vy)
            self._last_tx, self._last_ty = tx_m, ty_m
            if self.alt_cmd > 0.42:
                self.alt_cmd = max(0.42, self.alt_cmd - 0.50 * dt)
            else:
                self.alt_cmd = max(0.16, self.alt_cmd - 0.15 * dt)
            # 下降贴着平台用速度模式：水平 = 平台真实速度前馈 + 真值位置误差 PD 修正
            # （相对速度阻尼抵消 PX4 速度环约 0.5s 滞后，避免落点摆动）+ 小积分偏置
            # 补偿；垂直由高度目标比例换算（近平台自动减速），避免位置模式高度环积分
            # 把设定点压到目标以下导致 45-65cm/s 硬着陆弹跳。
            ex_h = tx_m - w.drone_x / 100.0
            ey_h = ty_m - w.drone_y / 100.0
            self._land_ix = max(-0.12, min(0.12, self._land_ix + 0.5 * ex_h * dt))
            self._land_iy = max(-0.12, min(0.12, self._land_iy + 0.5 * ey_h * dt))
            dvx = w.drone_vx - cvx
            dvy = w.drone_vy - cvy
            vn = self._ff_vy + self._land_iy + max(-0.25, min(0.25, 0.9 * ey_h - 0.5 * dvy / 100.0))
            ve = self._ff_vx + self._land_ix + max(-0.25, min(0.25, 0.9 * ex_h - 0.5 * dvx / 100.0))
            self._send_vel_alt(vn, ve, self.alt_cmd, now)
            if w.drone_attached:
                self.pilot_phase = "stay"
                self.stay_acc = 0.0
                self.phase_t0 = now
                self._ff_vx = 0.0
                self._ff_vy = 0.0
                self._land_ix = 0.0
                self._land_iy = 0.0
            return

        if task == "land" and ph == "recover":
            self.alt_cmd = min(1.50, self.alt_cmd + 0.8 * dt)
            self._send_field(self._last_tx, self._last_ty, self.alt_cmd, now,
                             kp=1.5, cap=0.25)
            if w.drone_z >= 148.5:
                self.pilot_phase = "seek"
                self.phase_t0 = now
                self._ff_vx = 0.0
                self._ff_vy = 0.0
                self._trk_x = self._trk_y = None
                self._land_ix = 0.0
                self._land_iy = 0.0
            return

        if task == "land" and ph == "stay":
            # 停附于移动平台：水平直接指令速度 = 平台速度前馈（VX/VY 速度模式），
            # 高度保持 0.16m 位置目标；不经过 PX4 水平位置环，PX4 自身位置估计偏差
            # 不会变成持续倾斜/顶平台的力，无人机随平台平稳贴合。
            self._trk_x = self._trk_y = None
            cvx, cvy = w.car_vel()
            self._leave_vel = (cvy / 100.0, cvx / 100.0)
            self._leave_decay = 0.60
            self._send_vel_alt(self._leave_vel[0], self._leave_vel[1], 0.16, now)
            self.stay_acc += dt
            if self.stay_acc >= self.cfg.scoring.task2_stay_time + 0.20:
                self.pilot_phase = "leave"
                self.phase_t0 = now
                self.alt_cmd = 0.16
                self._liftoff_armed = True
                self._leave_anchor = None
                self._alt_i = 0.0
                self._plog("在小车平台连续停留 %.2fs 达标，自主起飞离台" % self.stay_acc, "ok")
            return

        if task == "land" and ph == "leave":
            # 自主离台：附着时水平速度继续前馈平台速度；离台瞬间起水平速度指令在
            # 0.60s 内线性衰减到 0（原地刹停，不依赖 PX4 水平位置环），同时垂直爬升
            # 至巡航高度后交给返航阶段。
            self._trk_x = self._trk_y = None
            cvx, cvy = w.car_vel()
            if w.drone_attached:
                self._leave_vel = (cvy / 100.0, cvx / 100.0)
                self._leave_decay = 0.60
                vn, ve = self._leave_vel
                # 仍压在平台上时只给小幅起飞目标，避免离台瞬间推力/垂直速度过大冲过 160cm
                self.alt_cmd = min(0.30, self.alt_cmd + 0.50 * dt)
            else:
                self._leave_decay = max(0.0, self._leave_decay - dt)
                f = self._leave_decay / 0.60
                lv = self._leave_vel if self._leave_vel is not None else (0.0, 0.0)
                vn, ve = lv[0] * f, lv[1] * f
                # 离台后以 0.90m/s 爬升，接近 1.50m 的最后 0.20m 逐渐减速
                if self.alt_cmd < 1.30:
                    rate = 0.90
                else:
                    rate = 0.90 * max(0.15, (1.50 - self.alt_cmd) / 0.20)
                self.alt_cmd = min(1.50, self.alt_cmd + rate * dt)
            self._last_tx = w.drone_x / 100.0
            self._last_ty = w.drone_y / 100.0
            self._send_vel_alt(vn, ve, self.alt_cmd, now)
            if self.alt_cmd >= 1.50 and w.drone_z >= 141.0:
                self.pilot_phase = "return"
                self.phase_t0 = now
                self._ff_vx = 0.0
                self._ff_vy = 0.0
                self._leave_anchor = None
                self._leave_vel = None
                self._leave_decay = 0.0
                self._trk_x = self._trk_y = None
                self._last_tx = w.drone_x / 100.0
                self._last_ty = w.drone_y / 100.0
            return

        # ---- 返航至 H 上方（速度模式 PD+积分 对准真值，不依赖 PX4 本地位置估计） ----
        if ph == "return":
            self.alt_cmd = 1.50
            ex_h = Hx_m - w.drone_x / 100.0
            ey_h = Hy_m - w.drone_y / 100.0
            d_m = math.hypot(ex_h, ey_h)
            self._land_ix = max(-0.15, min(0.15, self._land_ix + 0.8 * ex_h * dt))
            self._land_iy = max(-0.15, min(0.15, self._land_iy + 0.8 * ey_h * dt))
            vdes_e = self._land_ix + 0.9 * ex_h - 0.5 * w.drone_vx / 100.0
            vdes_n = self._land_iy + 0.9 * ey_h - 0.5 * w.drone_vy / 100.0
            vmax = max(0.20, min(0.75, 1.2 * d_m))
            vm = math.hypot(vdes_e, vdes_n)
            if vm > vmax and vm > 1e-9:
                k = vmax / vm
                vdes_e *= k
                vdes_n *= k
            self._send_vel_alt(vdes_n, vdes_e, 1.50, now)
            d_h = d_m * 100.0
            sp_h = math.hypot(w.drone_vx, w.drone_vy)
            if (d_h <= 3.0 and sp_h <= 8.0) or (now - self.phase_t0 > 14.0 and d_h <= 6.0):
                self.pilot_phase = "descend_h"
                self.phase_t0 = now
                self.alt_cmd = 1.50
                self._ff_vx = 0.0
                self._ff_vy = 0.0
                self._plog("返航至起降点 H 上方（水平速度 %.1fcm/s），开始平稳降落" % sp_h, "ok")
            return

        # ---- 在 H 平稳降落 ----
        if ph == "descend_h":
            if self.alt_cmd > 0.25:
                self.alt_cmd = max(0.25, self.alt_cmd - 0.50 * dt)
            else:
                self.alt_cmd = max(0.0, self.alt_cmd - 0.16 * dt)
            # 速度模式下降：水平真值误差 PD + 积分（配合速度估计偏置前馈，消除
            # PX4 速度环滞后/零偏引起的螺旋摆动与触地前横移），垂直按高度目标比例
            # 下降（近地自动减速到数 cm/s 触地），保证触地速度稳定低于平稳阈值。
            ex_h = Hx_m - w.drone_x / 100.0
            ey_h = Hy_m - w.drone_y / 100.0
            self._land_ix = max(-0.15, min(0.15, self._land_ix + 0.8 * ex_h * dt))
            self._land_iy = max(-0.15, min(0.15, self._land_iy + 0.8 * ey_h * dt))
            vn = self._land_iy + max(-0.25, min(0.25, 0.9 * ey_h - 0.5 * w.drone_vy / 100.0))
            ve = self._land_ix + max(-0.25, min(0.25, 0.9 * ex_h - 0.5 * w.drone_vx / 100.0))
            self._send_vel_alt(vn, ve, self.alt_cmd, now)
            if (not w.drone_airborne) and w.drone_landed_on == "ground":
                self.pilot_phase = "done"
            elif now - self.phase_t0 > 25.0:
                self._plog("警告：起降点降落超时", "warn")
            return

    # ================================================================== 实体同步
    def _idle_targets(self, w):
        # 待命/复位时小车停在初始位置（真实循线模型的初始位姿）
        cx, cy = w.car_pos
        hd = w.car_heading
        self._entity_targets["car_platform"] = ((cx / 100.0, cy / 100.0, 0.0, hd), (0.0, 0.0, 0.0, 0.0))
        self._entity_targets["payload"] = ((0.15, 4.85, -2.0, 0.0), (0.0, 0.0, 0.0, 0.0))

    def _active_targets(self, w):
        cx, cy = w.car_pos
        hd = w.car_heading
        cvx, cvy = w.car_vel()
        # 真实自行车模型的航向角速度（圆弧段 ≈ v/R，直线段 ≈ 0）
        omega = w.car_yaw_rate
        self._entity_targets["car_platform"] = (
            (cx / 100.0, cy / 100.0, 0.0, hd), (cvx / 100.0, cvy / 100.0, 0.0, omega))

        if self.session.task != "throw":
            # 动态起降任务不携带抛投物：模型收至场地下方隐藏，避免跟着无人机显示
            self._entity_targets["payload"] = ((0.15, 4.85, -2.0, 0.0), (0.0, 0.0, 0.0, 0.0))
            return

        st = w.payload_state
        if st == "carried":
            p = self.gz_models.get("d_iris")
            if p is not None:
                self._entity_targets["payload"] = (
                    (p["x"], p["y"], p["z"] - REST_Z, p["yaw"]), (0.0, 0.0, 0.0, 0.0))
        elif st == "falling":
            self._entity_targets["payload"] = (
                (w.payload_x / 100.0, w.payload_y / 100.0, w.payload_z / 100.0, 0.0),
                (w.payload_vx / 100.0, w.payload_vy / 100.0, w.payload_vz / 100.0, 0.0))
        elif st == "rest_car":
            self._entity_targets["payload"] = (
                (w.payload_x / 100.0, w.payload_y / 100.0,
                 self.cfg.car.platform_top_z / 100.0 + 0.031, hd),
                (cvx / 100.0, cvy / 100.0, 0.0, omega))
        else:  # rest_ground
            self._entity_targets["payload"] = (
                (w.payload_x / 100.0, w.payload_y / 100.0, 0.031, 0.0), (0.0, 0.0, 0.0, 0.0))

    def _flush_entities(self):
        if not self.set_cli.service_is_ready():
            return
        for name, (pose, twist) in list(self._entity_targets.items()):
            if name in self._entity_inflight:
                continue
            req = SetEntityState.Request()
            req.state.name = name
            req.state.reference_frame = "world"
            req.state.pose.position.x = float(pose[0])
            req.state.pose.position.y = float(pose[1])
            req.state.pose.position.z = float(pose[2])
            yaw = float(pose[3]) if len(pose) > 3 else 0.0
            req.state.pose.orientation.z = math.sin(yaw * 0.5)
            req.state.pose.orientation.w = math.cos(yaw * 0.5)
            req.state.twist.linear.x = float(twist[0])
            req.state.twist.linear.y = float(twist[1])
            req.state.twist.linear.z = float(twist[2])
            req.state.twist.angular.z = float(twist[3]) if len(twist) > 3 else 0.0
            self._entity_inflight.add(name)
            fut = self.set_cli.call_async(req)
            fut.add_done_callback(lambda f, n=name: self._entity_done(n, f))

    def _entity_done(self, name, fut):
        self._entity_inflight.discard(name)
        try:
            res = fut.result()
            if res is not None and not res.success and not self._entity_err_logged:
                self._entity_err_logged = True
                self.get_logger().warn("set_entity_state(%s) 失败: %s" % (name, res.status_message))
        except Exception as e:
            if not self._entity_err_logged:
                self._entity_err_logged = True
                self.get_logger().warn("set_entity_state(%s) 异常: %s" % (name, e))

    # ================================================================== 控制 API
    def _preflight(self):
        if not self.mav.connected:
            return "PX4 尚未连接（等待 MAVLink 心跳，UDP 14540）"
        if not self.gz_models or time.time() - self.gz_stamp > 1.0:
            return "Gazebo 模型状态未就绪"
        if "d_iris" not in self.gz_models:
            return "Gazebo 中未找到 d_iris 无人机模型"
        if self.calib is None:
            return "等待 PX4/Gazebo 坐标标定完成"
        if not self.mav.params_ready():
            return "等待 PX4 参数设置完成（MPC_TKO_RAMP_T）"
        if not self.set_cli.service_is_ready():
            return "Gazebo /gazebo/set_entity_state 服务未就绪"
        return None

    def _start_mission_locked(self, now):
        sess = self.session
        w = sess.world
        err = self._preflight()
        if err:
            raise RuntimeError(err)
        if w.started:
            raise RuntimeError("任务已启动")
        if sess.finished:
            raise RuntimeError("任务已结束，请先点重开")
        sess.paused = False
        self._pending_pause = False
        self._finished_logged = False
        self._auto_start_logged = True
        self._start_pending = False
        w.start()
        if sess.external_controller:
            self._reset_pilot_state()
            if sess.controller is not None:
                sess.controller.reset()
            self._anchor_calib(now)
            self.pilot_phase = "external"
        else:
            self._pilot_start(now)
        self._plog("一键启动：任务=%s，控制=%s，感知=%s" % (
            sess.task, sess._controller_name, sess.perception_mode), "ok")

    def api_control(self, body):
        action = body.get("action")
        with self.lock:
            sess = self.session
            w = sess.world
            if action == "start":
                # 手动启动：先进入起飞前准备（地面 OFFBOARD+解锁，保持当前位姿），
                # 就绪后由 tick 自动开始任务计时并爬升；期间重复点击保持幂等。
                if self._start_pending:
                    return {"ok": True}
                if w.started:
                    return {"ok": False, "error": "任务已启动"}
                if sess.finished:
                    return {"ok": False, "error": "任务已结束，请先点重开"}
                err = self._preflight()
                if err:
                    return {"ok": False, "error": err}
                self._start_pending = True
                return {"ok": True}
            if action == "reset":
                if w.drone_airborne or w.drone_attached:
                    return {"ok": False, "error": "无人机仍在空中，无法重开；请等待降落或重启仿真"}
                if w.started and not sess.finished and w.t > 0.2:
                    return {"ok": False, "error": "任务进行中，无法重开；请等待结束或重启仿真"}
                task = body.get("task") or None
                if task is not None and task not in ("throw", "land"):
                    return {"ok": False, "error": "unknown task"}
                sess.reset(task=task)
                self._reset_pilot_state()
                self._pending_pause = False
                self._start_pending = False
                self._finished_logged = False
                self._auto_start_logged = False
                self._plog("已重开：任务=%s" % sess.task, "info")
                return {"ok": True}
            if action == "pause":
                if w.started and not sess.finished:
                    sess.paused = True
                    self._pending_pause = True
                return {"ok": True}
            if action == "resume":
                sess.paused = False
                self._pending_pause = False
                return {"ok": True}
            if action == "speed":
                return {"ok": True, "applied": 1.0, "note": "Gazebo/PX4 实时物理仿真固定 1×"}
            return {"ok": False, "error": "unknown action"}

    def api_state(self):
        with self.lock:
            snap = self.session.snapshot()
            p = self.gz_models.get("d_iris")
            snap["sim"] = {
                "backend": "gazebo-classic-11 + PX4-SITL + ROS2-humble",
                "controller": self.session._controller_name,
                "controllerSpec": self.session.controller_spec,
                "pilotPhase": self.pilot_phase,
                "carSpeedCmd": round(float(self.session.car_speed_cm), 2),
                "perceptionVisible": bool(self.perception.visible),
                "perceptionFrames": int(self.perception.frames),
                "perceptionDetections": int(self.perception.detections),
                "perceptionEstimate": None if self.perception.est is None else [
                    round(self.perception.est[0], 1), round(self.perception.est[1], 1)],
                "perceptionLastPx": None if self.perception.last_px is None else [
                    round(self.perception.last_px[0], 1), round(self.perception.last_px[1], 1)],
                "releasePred": None if self._release_pred is None else [
                    round(v, 2) for v in self._release_pred],
                "px4": {
                    "connected": bool(self.mav.connected),
                    "armed": bool(self.mav.armed),
                    "modeMain": self.mav.mode_main,
                    "status": [t for _, t in self.mav.status_texts[-2:]],
                    "params": {k: round(v, 3) for k, v in self.mav.params.items()},
                },
                "droneGz": None if p is None else [round(p["x"], 3), round(p["y"], 3), round(p["z"], 3)],
            }
            return snap

    def api_meta(self):
        with self.lock:
            return self.session.meta()


# ============================================================================
# HTTP 地面站桥接（复用原项目 web/ 页面与 /api/* 协议）
# ============================================================================
_CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
}


class _Handler(BaseHTTPRequestHandler):
    server_version = "DTaskGazeboGroundStation/1.0"
    protocol_version = "HTTP/1.1"
    node: DTaskNode = None
    web_dir: Path = None

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body: bytes, ctype: str):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _json(self, obj, code=200):
        data = json.dumps(obj, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self._send(code, data, "application/json; charset=utf-8")

    def _static(self, name):
        fp = self.web_dir / name
        if not fp.is_file():
            return self._send(404, b"not found", "text/plain; charset=utf-8")
        data = fp.read_bytes()
        ctype = _CONTENT_TYPES.get(fp.suffix, "application/octet-stream")
        self._send(200, data, ctype)

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            return self._static("index.html")
        if path in ("/app.js", "/style.css"):
            return self._static(path.lstrip("/"))
        if path == "/api/meta":
            try:
                return self._json(self.node.api_meta())
            except Exception as e:
                return self._json({"error": str(e)}, 500)
        if path == "/api/state":
            try:
                return self._json(self.node.api_state())
            except Exception as e:
                return self._json({"error": str(e)}, 500)
        if path == "/favicon.ico":
            return self._send(204, b"", "image/x-icon")
        return self._send(404, b"not found", "text/plain; charset=utf-8")

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        if path != "/api/control":
            return self._send(404, b"not found", "text/plain; charset=utf-8")
        try:
            n = int(self.headers.get("Content-Length", "0") or 0)
            body = json.loads(self.rfile.read(n).decode("utf-8") or "{}")
        except Exception:
            return self._json({"ok": False, "error": "bad json"}, 400)
        try:
            res = self.node.api_control(body)
        except Exception as e:
            return self._json({"ok": False, "error": str(e)}, 500)
        code = 200 if res.get("ok") else 400
        return self._json(res, code)


class BridgeHttpServer(threading.Thread):
    def __init__(self, node: DTaskNode, host="127.0.0.1", port=8765):
        super().__init__(daemon=True, name="d_task_http")
        self.node = node
        self.web_dir = project_root() / "web"
        handler = type("BoundHandler", (_Handler,), {"node": node, "web_dir": self.web_dir})
        self.httpd = None
        last_err = None
        for p in range(port, port + 30):
            try:
                self.httpd = ThreadingHTTPServer((host, p), handler)
                self.port = p
                break
            except OSError as e:
                last_err = e
        if self.httpd is None:
            raise last_err

    def run(self):
        self.httpd.serve_forever(poll_interval=0.2)

    def stop(self):
        try:
            self.httpd.shutdown()
            self.httpd.server_close()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = DTaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.http.stop()
        except Exception:
            pass
        try:
            node.mav.close()
        except Exception:
            pass
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
