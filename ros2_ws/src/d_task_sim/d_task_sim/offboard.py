"""PX4 SITL 的 MAVLink Offboard 直连封装（pymavlink，UDP 14540）。

不需要 MAVROS：直接收发 HEARTBEAT / LOCAL_POSITION_NED / SET_POSITION_TARGET_LOCAL_NED，
完成 OFFBOARD 模式切换、解锁与位置设定点流。坐标单位：NED（北/东/下，米）。
"""

import time

from pymavlink import mavutil

OFFBOARD_MAIN = 6


class MavlinkOffboard:
    def __init__(self, udp_url="udpin:0.0.0.0:14540"):
        self.udp_url = udp_url
        self.m = None
        self.connected = False
        self.sysid = 1
        self.compid = 1
        self.armed = False
        self.custom_mode = 0
        self.mode_main = None
        self.ned = None              # (x, y, z, vx, vy, vz) 米/米每秒
        self.ned_time = 0.0
        self.last_hb_tx = -1e9
        self.last_mode_tx = -1e9
        self.last_arm_tx = -1e9
        self.last_disarm_tx = -1e9
        self.last_arm_result = None
        self.status_texts = []
        self._stream_requested = False
        # PX4 参数整定：缩短起飞斜坡时间（默认 3.0s 会导致解锁后约 3s 才离地；
        # 实测 0.5s 过激会失稳，1.2s 左右可明显加快且平稳）
        self.param_targets = {"MPC_TKO_RAMP_T": 1.2}
        self.params = {}
        self._param_confirm = {}
        self._last_param_tx = -1e9

    def params_ready(self):
        for name, val in self.param_targets.items():
            if abs(self.params.get(name, -999.0) - val) > 0.02:
                return False
        return True

    # ------------------------------------------------------------------ 连接/轮询
    def connect(self):
        try:
            self.m = mavutil.mavlink_connection(self.udp_url, source_system=255, source_component=190)
            self.m.mav.robust_parsing = True
        except Exception:
            self.m = None

    def close(self):
        if self.m is not None:
            try:
                self.m.close()
            except Exception:
                pass
        self.m = None
        self.connected = False

    def poll(self, now):
        if self.m is None:
            self.connect()
            if self.m is None:
                return
        for _ in range(80):
            try:
                msg = self.m.recv_match(blocking=False)
            except Exception:
                break
            if msg is None:
                break
            tp = msg.get_type()
            if tp == "HEARTBEAT":
                if msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID and msg.get_srcSystem() != 255:
                    self.sysid = msg.get_srcSystem()
                    self.compid = msg.get_srcComponent()
                    self.connected = True
                    self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self.custom_mode = int(msg.custom_mode)
                    self.mode_main = (self.custom_mode >> 16) & 0xFF
            elif tp == "LOCAL_POSITION_NED":
                self.ned = (float(msg.x), float(msg.y), float(msg.z),
                            float(msg.vx), float(msg.vy), float(msg.vz))
                self.ned_time = now
            elif tp == "COMMAND_ACK":
                if msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    self.last_arm_result = (now, int(msg.result))
            elif tp == "PARAM_VALUE":
                try:
                    pid = msg.param_id
                    if isinstance(pid, bytes):
                        pid = pid.decode("utf-8", errors="ignore")
                    pid = str(pid).split("\x00", 1)[0]
                    self.params[pid] = float(msg.param_value)
                except Exception:
                    pass
            elif tp == "STATUSTEXT":
                try:
                    text = msg.text.decode("utf-8", errors="ignore") if isinstance(msg.text, bytes) else str(msg.text)
                except Exception:
                    text = "?"
                low = text.lower()
                if any(k in low for k in ("offboard", "arm", "land", "failsafe", "takeoff", "denied", "reject")):
                    self.status_texts.append((now, text))
                    self.status_texts = self.status_texts[-8:]

        if self.connected and not self._stream_requested:
            try:
                self.m.mav.request_data_stream_send(
                    self.sysid, self.compid, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
                # 提高 HEARTBEAT 上报频率（默认约 1Hz），使模式/解锁状态反馈更快
                self.m.mav.command_long_send(
                    self.sysid, self.compid,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    0.0, 100000.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                self._stream_requested = True
            except Exception:
                pass

        if self.connected and not self.params_ready() and (now - self._last_param_tx) >= 0.5:
            self._last_param_tx = now
            for name, val in self.param_targets.items():
                if abs(self.params.get(name, -999.0) - val) > 0.02:
                    pid_b = name.encode("ascii")
                    try:
                        self.m.mav.param_set_send(self.sysid, self.compid, pid_b, float(val),
                                                  mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
                    except Exception:
                        pass
                    # 主动请求一次参数回读以确认生效
                    try:
                        self.m.mav.param_request_read_send(self.sysid, self.compid, pid_b, -1)
                    except Exception:
                        pass

        if now - self.last_hb_tx >= 0.4:
            try:
                self.m.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            except Exception:
                pass
            self.last_hb_tx = now

    # ------------------------------------------------------------------ 状态
    def in_offboard(self):
        return bool(self.connected and self.mode_main == OFFBOARD_MAIN)

    def fresh_ned(self, now, max_age=1.0):
        return self.ned is not None and (now - self.ned_time) <= max_age

    # ------------------------------------------------------------------ 发送
    def send_target_ned(self, n, e, d, now):
        if self.m is None:
            return
        mask = 0b0000111111111000  # 使用位置 + 偏航，忽略速度/加速度/偏航角速率
        try:
            self.m.mav.set_position_target_local_ned_send(
                int(now * 1000) & 0xFFFFFFFF, self.sysid, self.compid,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
                float(n), float(e), float(d), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        except Exception:
            pass

    def send_vel_ned(self, vn, ve, vd, now):
        """纯速度模式：仅使用 VX/VY/VZ，忽略位置/加速度/力/偏航（单位 m/s，NED）。

        用于 stay/leave：PX4 对“XY 速度 + Z 位置”的混合掩码支持不完整（实测会把
        忽略的 XY 位置 0 当作位置目标飞向 NED 原点），因此统一用纯速度模式，
        垂直速度由节点的高度外环换算。
        """
        if self.m is None:
            return
        # 忽略位置 xyz、加速度、力、偏航、偏航角速率；仅使用速度 vx/vy/vz
        mask = 0b111111000111
        try:
            self.m.mav.set_position_target_local_ned_send(
                int(now * 1000) & 0xFFFFFFFF, self.sysid, self.compid,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
                0.0, 0.0, 0.0,
                float(vn), float(ve), float(vd), 0.0, 0.0, 0.0, 0.0, 0.0)
        except Exception:
            pass

    def request_offboard(self, now, period=0.35):
        if self.m is None or (now - self.last_mode_tx) < period:
            return
        try:
            self.m.mav.set_mode_send(self.sysid, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                     OFFBOARD_MAIN << 16)
        except Exception:
            pass
        self.last_mode_tx = now

    def request_arm(self, now, period=0.40):
        if self.m is None or self.armed or (now - self.last_arm_tx) < period:
            return
        try:
            self.m.mav.command_long_send(self.sysid, self.compid,
                                         mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                         1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        except Exception:
            pass
        self.last_arm_tx = now

    def request_disarm(self, now, period=0.40):
        """强制上锁（仅在已解锁时发送）：落地后使用，防止 OFFBOARD 设定点把无人机再次推起。

        PX4 在 OFFBOARD 保持设定点时着陆检测常判为“未落地”而拒绝普通上锁
        （STATUSTEXT: Disarming denied: not landed），因此仅在 Gazebo 真值确认触地后
        调用本方法，并使用强制上锁魔数 21196（param2）。
        """
        if self.m is None or not self.armed or (now - self.last_disarm_tx) < period:
            return
        try:
            self.m.mav.command_long_send(self.sysid, self.compid,
                                         mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                         0.0, 21196.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        except Exception:
            pass
        self.last_disarm_tx = now
