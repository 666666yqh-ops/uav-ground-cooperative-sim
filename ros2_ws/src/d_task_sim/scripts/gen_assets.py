#!/usr/bin/env python3
"""生成 2026 电赛 D 题 Gazebo Classic 资产（静态文件落盘）。

生成：
  worlds/d_task_arena.world          4m x 5m 赛题场地（地面/轨迹线/起降点 H/安全网/平台/物资）
  models/car_platform/model.sdf      60x60cm 移动平台（顶面离地 20cm，Ø50/Ø30 同心环+十字）
  models/payload/model.sdf           25g 软质抛投物（示意小球）
  models/d_iris/d_iris.sdf           由 PX4 iris 模型派生，追加 56° 下视相机（ROS 2 话题）

坐标：Gazebo 世界 ENU（x=赛题场地向右/东，y=场地向上/北，z 向上），单位米。
"""
import math
import os
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
PX4_DIR = Path(os.environ.get("PX4_DIR", str(Path.home() / "sim_ws" / "PX4-Autopilot")))
IRIS_SDF = PX4_DIR / "Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf"

# ---- 赛题几何（米），与 sim/config.py 的 cm 数值一一对应 ----
W, HGT = 4.0, 5.0
A = (1.5, 2.0)
B = (1.5, 3.5)
C = (3.0, 3.5)
D = (3.0, 2.0)
H_PT = (1.125, 1.125)
ARC_R = 0.75
CX = 0.5 * (B[0] + C[0])
PLAT_SIZE = 0.6
PLAT_TOP = 0.20
CAR_START_OFFSET = 0.30


def f(v):
    return f"{v:.5f}".rstrip("0").rstrip(".")


def track_point(s):
    """s: 米，A 点 s=0，顺时针 A→B→上半圆→C→D→下半圆→A。"""
    s_B = B[1] - A[1]
    s_C = s_B + math.pi * ARC_R
    s_D = s_C + (C[1] - D[1])
    L = s_D + math.pi * ARC_R
    s %= L
    if s < s_B:
        return (A[0], A[1] + s)
    if s < s_C:
        phi = math.pi - (s - s_B) / ARC_R
        return (CX + ARC_R * math.cos(phi), B[1] + ARC_R * math.sin(phi))
    if s < s_D:
        return (C[0], C[1] - (s - s_C))
    phi = -(s - s_D) / ARC_R
    return (CX + ARC_R * math.cos(phi), D[1] + ARC_R * math.sin(phi))


def track_tangent(s):
    s_B = B[1] - A[1]
    s_C = s_B + math.pi * ARC_R
    s_D = s_C + (C[1] - D[1])
    L = s_D + math.pi * ARC_R
    s %= L
    if s < s_B:
        return (0.0, 1.0)
    if s < s_C:
        phi = math.pi - (s - s_B) / ARC_R
        return (math.sin(phi), -math.cos(phi))
    if s < s_D:
        return (0.0, -1.0)
    phi = -(s - s_D) / ARC_R
    return (math.sin(phi), -math.cos(phi))


def box_visual(name, pose, size, color, alpha=1.0):
    r, g, b = color
    yaw = pose[3] if len(pose) > 3 else 0.0
    tr = f"\n          <transparency>{f(1.0 - alpha)}</transparency>" if alpha < 1.0 else ""
    return f"""        <visual name="{name}">
          <pose>{f(pose[0])} {f(pose[1])} {f(pose[2])} 0 0 {f(yaw)}</pose>
          <geometry><box><size>{f(size[0])} {f(size[1])} {f(size[2])}</size></box></geometry>
          <material>
            <ambient>{f(r)} {f(g)} {f(b)} 1</ambient>
            <diffuse>{f(r)} {f(g)} {f(b)} 1</diffuse>{tr}
          </material>
        </visual>
"""


def ring_visuals(prefix, cx, cy, radius, z, width=0.02, thickness=0.001, n=36, color=(0.03, 0.03, 0.03)):
    out = []
    chord = 2.0 * radius * math.sin(math.pi / n) + 0.0015
    for i in range(n):
        a = 2.0 * math.pi * i / n
        x = cx + radius * math.cos(a)
        y = cy + radius * math.sin(a)
        out.append(box_visual(f"{prefix}_{i}", (x, y, z, a + math.pi / 2.0), (chord, width, thickness), color, 1.0))
    return "".join(out)


# ============================================================================
# 1. 场地世界
# ============================================================================
def build_world():
    parts = []
    parts.append("""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="d_task_arena">
    <include><uri>model://sun</uri></include>
    <scene>
      <ambient>0.62 0.62 0.62 1</ambient>
      <background>0.72 0.80 0.90 1</background>
      <shadows>true</shadows>
    </scene>
    <physics name="default_physics" default="0" type="ode">
      <ode>
        <solver><type>quick</type><iters>10</iters><sor>1.3</sor></solver>
        <constraints>
          <cfm>0</cfm><erp>0.2</erp>
          <contact_max_correcting_vel>100</contact_max_correcting_vel>
          <contact_surface_layer>0.001</contact_surface_layer>
        </constraints>
      </ode>
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros>
      <update_rate>50.0</update_rate>
    </plugin>
""")

    # ---- 地面 ----
    parts.append(f"""    <model name="arena_floor">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <pose>{f(W/2)} {f(HGT/2)} -0.01 0 0 0</pose>
          <geometry><box><size>{f(W)} {f(HGT)} 0.02</size></box></geometry>
          <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <pose>{f(W/2)} {f(HGT/2)} -0.01 0 0 0</pose>
          <geometry><box><size>{f(W)} {f(HGT)} 0.02</size></box></geometry>
          <material>
            <ambient>0.80 0.80 0.80 1</ambient>
            <diffuse>0.82 0.82 0.82 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
""")

    # ---- 安全网（四周 + 顶部，高 2.5m；半透明，带碰撞） ----
    net_color = (0.35, 0.55, 0.75)
    wall_t = 0.01
    wall_h = 2.5
    walls = [
        ("net_x0", (0.0, HGT / 2, wall_h / 2), (wall_t, HGT, wall_h)),
        ("net_xW", (W, HGT / 2, wall_h / 2), (wall_t, HGT, wall_h)),
        ("net_y0", (W / 2, 0.0, wall_h / 2), (W, wall_t, wall_h)),
        ("net_yH", (W / 2, HGT, wall_h / 2), (W, wall_t, wall_h)),
        ("net_top", (W / 2, HGT / 2, wall_h), (W, HGT, wall_t)),
    ]
    net_xml = []
    for name, (x, y, z), (sx, sy, sz) in walls:
        net_xml.append(f"""        <collision name="{name}_col">
          <pose>{f(x)} {f(y)} {f(z)} 0 0 0</pose>
          <geometry><box><size>{f(sx)} {f(sy)} {f(sz)}</size></box></geometry>
        </collision>
""")
        net_xml.append(box_visual(name + "_vis", (x, y, z, 0.0), (sx, sy, sz), net_color, alpha=0.12))
    parts.append(f"""    <model name="safety_net">
      <static>true</static>
      <link name="link">
{''.join(net_xml)}      </link>
    </model>
""")

    # ---- 循线黑色轨迹（仅视觉，宽 2cm，顺时针） ----
    visuals = []
    nseg = 110
    L = 3.0 + 2.0 * math.pi * ARC_R
    prev = track_point(0.0)
    for i in range(1, nseg + 1):
        s = L * i / nseg
        cur = track_point(s if i < nseg else 0.0)
        mx, my = 0.5 * (prev[0] + cur[0]), 0.5 * (prev[1] + cur[1])
        seg_len = math.hypot(cur[0] - prev[0], cur[1] - prev[1]) + 0.002
        yaw = math.atan2(cur[1] - prev[1], cur[0] - prev[0])
        visuals.append(box_visual(f"track_{i}", (mx, my, 0.0015, yaw), (seg_len, 0.02, 0.001), (0.03, 0.03, 0.03)))
        prev = cur
    # A 点 40cm 出发横线（垂直于轨迹）
    visuals.append(box_visual("start_line_A", (A[0], A[1], 0.0016), (0.40, 0.02, 0.001), (0.03, 0.03, 0.03)))
    parts.append(f"""    <model name="track_lines">
      <static>true</static>
      <link name="link">
{''.join(visuals)}      </link>
    </model>
""")

    # ---- 起降点 H：外圆 Ø75 / 内圆 Ø50（仅视觉） ----
    h_xml = ring_visuals("H_outer", H_PT[0], H_PT[1], 0.375, 0.0016, n=40)
    h_xml += ring_visuals("H_inner", H_PT[0], H_PT[1], 0.25, 0.0016, n=32)
    parts.append(f"""    <model name="landing_mark_H">
      <static>true</static>
      <link name="link">
{h_xml}      </link>
    </model>
""")

    # ---- 移动小车平台（初始位于 A 点沿轨迹逆向 30cm，前端对齐 A 点横线） ----
    s0 = (-CAR_START_OFFSET) % L
    c0 = track_point(s0)
    t0 = track_tangent(s0)
    yaw0 = math.atan2(t0[1], t0[0])
    parts.append(f"""    <include>
      <uri>model://car_platform</uri>
      <name>car_platform</name>
      <pose>{f(c0[0])} {f(c0[1])} 0 0 0 {f(yaw0)}</pose>
    </include>
""")

    # ---- 抛投物（预置在场地外下方隐藏，释放时由节点搬到机腹） ----
    parts.append("""    <include>
      <uri>model://payload</uri>
      <name>payload</name>
      <pose>0.15 4.85 -2.0 0 0 0</pose>
    </include>
""")
    parts.append("""  </world>
</sdf>
""")
    return "".join(parts)


# ============================================================================
# 2. 小车平台模型
# ============================================================================
def build_car_model():
    vis = []
    col = []
    # 顶板（承载面 z=0.20）
    vis.append(box_visual("plate", (0, 0, 0.19), (PLAT_SIZE, PLAT_SIZE, 0.02), (0.86, 0.86, 0.84)))
    col.append(f"""        <collision name="plate_collision">
          <pose>0 0 0.19 0 0 0</pose>
          <geometry><box><size>{f(PLAT_SIZE)} {f(PLAT_SIZE)} 0.02</size></box></geometry>
          <surface>
            <friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>
            <contact><ode><kp>1e6</kp><kd>100</kd><max_vel>0.01</max_vel><min_depth>0.001</min_depth></ode></contact>
          </surface>
        </collision>
""")
    # 车体
    vis.append(box_visual("body", (0, 0, 0.095), (0.46, 0.36, 0.13), (0.18, 0.20, 0.24)))
    col.append("""        <collision name="body_collision">
          <pose>0 0 0.105 0 0 0</pose>
          <geometry><box><size>0.46 0.36 0.10</size></box></geometry>
        </collision>
""")
    # 四个车轮（圆柱，轴线沿 y）
    wheel_xml = []
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        wheel_xml.append(f"""        <visual name="wheel_{i}">
          <pose>{f(0.19*sx)} {f(0.215*sy)} 0.045 1.5708 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>0.035</length></cylinder></geometry>
          <material><ambient>0.08 0.08 0.08 1</ambient><diffuse>0.08 0.08 0.08 1</diffuse></material>
        </visual>
""")
    # 平台顶面图案：Ø50 外环、Ø30 内环、十字（黑色，线宽 2cm）
    ring_xml = ring_visuals("plat_ring_outer", 0, 0, 0.25, 0.2008, width=0.02, thickness=0.0012, n=36)
    ring_xml += ring_visuals("plat_ring_inner", 0, 0, 0.15, 0.2008, width=0.02, thickness=0.0012, n=28)
    ring_xml += box_visual("plat_cross_x", (0, 0, 0.2007), (0.50, 0.02, 0.0012), (0.03, 0.03, 0.03))
    ring_xml += box_visual("plat_cross_y", (0, 0, 0.2007), (0.02, 0.50, 0.0012), (0.03, 0.03, 0.03))
    return f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="car_platform">
    <static>false</static>
    <allow_auto_disable>false</allow_auto_disable>
    <link name="base_link">
      <gravity>false</gravity>
      <inertial>
        <pose>0 0 0.15 0 0 0</pose>
        <mass>6.0</mass>
        <inertia><ixx>0.18</ixx><iyy>0.18</iyy><izz>0.30</izz></inertia>
      </inertial>
{''.join(col)}{''.join(vis)}{''.join(wheel_xml)}{ring_xml}    </link>
  </model>
</sdf>
"""


# ============================================================================
# 3. 抛投物模型
# ============================================================================
def build_payload_model():
    return """<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="payload">
    <static>false</static>
    <allow_auto_disable>false</allow_auto_disable>
    <link name="base_link">
      <gravity>false</gravity>
      <inertial>
        <pose>0 0 0 0 0 0</pose>
        <mass>0.025</mass>
        <inertia><ixx>0.00001</ixx><iyy>0.00001</iyy><izz>0.00001</izz></inertia>
      </inertial>
      <visual name="ball">
        <pose>0 0 0 0 0 0</pose>
        <geometry><sphere><radius>0.03</radius></sphere></geometry>
        <material><ambient>1.0 0.40 0.08 1</ambient><diffuse>1.0 0.40 0.08 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
"""


# ============================================================================
# 4. PX4 iris 派生模型（追加下视相机）
# ============================================================================
DOWN_CAM_SENSOR = """      <sensor name='down_camera' type='camera'>
        <pose>0.05 0 -0.03 0 1.5708 0</pose>
        <always_on>true</always_on>
        <update_rate>15</update_rate>
        <visualize>false</visualize>
        <camera name='down_camera'>
          <horizontal_fov>0.9773843811</horizontal_fov>
          <image>
            <width>320</width>
            <height>240</height>
            <format>R8G8B8</format>
          </image>
          <clip>
            <near>0.05</near>
            <far>20.0</far>
          </clip>
        </camera>
        <plugin name='gazebo_ros_down_camera' filename='libgazebo_ros_camera.so'>
          <ros>
            <namespace>/d_iris</namespace>
            <remapping>~/image_raw:=image_raw</remapping>
            <remapping>~/camera_info:=camera_info</remapping>
          </ros>
          <camera_name>down_camera</camera_name>
          <frame_name>d_iris/down_camera</frame_name>
        </plugin>
      </sensor>
"""


def build_d_iris():
    if not IRIS_SDF.is_file():
        raise SystemExit(f"找不到 PX4 iris 模型: {IRIS_SDF}（可设 PX4_DIR）")
    text = IRIS_SDF.read_text(encoding="utf-8")
    if "<model name='iris'>" not in text:
        raise SystemExit("iris.sdf 中未找到 <model name='iris'>")
    text = text.replace("<model name='iris'>", "<model name='d_iris'>", 1)
    marker = "      </sensor>\n    </link>\n    <link name='/imu_link'>"
    if marker not in text:
        raise SystemExit("iris.sdf 中未找到前视相机传感器后的插入点")
    text = text.replace(
        marker,
        "      </sensor>\n" + DOWN_CAM_SENSOR + "    </link>\n    <link name='/imu_link'>",
        1)
    return text


def main():
    (PKG / "worlds").mkdir(parents=True, exist_ok=True)
    for m in ("car_platform", "payload", "d_iris"):
        (PKG / "models" / m).mkdir(parents=True, exist_ok=True)

    (PKG / "worlds" / "d_task_arena.world").write_text(build_world(), encoding="utf-8")

    (PKG / "models" / "car_platform" / "model.sdf").write_text(build_car_model(), encoding="utf-8")
    (PKG / "models" / "car_platform" / "model.config").write_text(
        '<?xml version="1.0"?>\n<model>\n  <name>car_platform</name>\n  <version>1.0</version>\n'
        '  <sdf version="1.6">model.sdf</sdf>\n  <description>60x60cm moving landing platform for NUEDC D task</description>\n</model>\n',
        encoding="utf-8")

    (PKG / "models" / "payload" / "model.sdf").write_text(build_payload_model(), encoding="utf-8")
    (PKG / "models" / "payload" / "model.config").write_text(
        '<?xml version="1.0"?>\n<model>\n  <name>payload</name>\n  <version>1.0</version>\n'
        '  <sdf version="1.6">model.sdf</sdf>\n  <description>25g soft payload visual model</description>\n</model>\n',
        encoding="utf-8")

    (PKG / "models" / "d_iris" / "d_iris.sdf").write_text(build_d_iris(), encoding="utf-8")
    (PKG / "models" / "d_iris" / "model.config").write_text(
        '<?xml version="1.0"?>\n<model>\n  <name>d_iris</name>\n  <version>1.0</version>\n'
        "  <sdf version='1.6'>d_iris.sdf</sdf>\n"
        '  <description>PX4 iris derived model with downward 56deg perception camera</description>\n</model>\n',
        encoding="utf-8")

    print("assets generated under", PKG)
    for p in ("worlds/d_task_arena.world", "models/car_platform/model.sdf", "models/payload/model.sdf", "models/d_iris/d_iris.sdf"):
        print("  ", p, (PKG / p).stat().st_size, "bytes")


if __name__ == "__main__":
    main()
