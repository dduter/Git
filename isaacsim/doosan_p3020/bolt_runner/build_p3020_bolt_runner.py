"""Doosan P3020 with an impact bolt runner on its tool flange, as a ROS 2 description package:

  ../assets/p3020_bolt_runner_description/
    meshes/                          the tool (generated here; STL, metres)
    xacro/bolt_runner.xacro          the tool as a macro: <xacro:bolt_runner parent="link_6"/>
    xacro/p3020_bolt_runner.urdf.xacro   Doosan's own p3020.urdf.xacro (driver, ros2_control) + the tool
    urdf/p3020_bolt_runner.urdf      plain URDF: Doosan's official p3020.urdf + the tool (no ROS needed)
    config/bolt_runner.json          TCP, weight and centre of gravity for the Doosan controller, joint names,
                                     camera frames

No public URDF of an impact wrench or nut runner exists (GitHub, Gazebo Fuel and the tool vendors were
searched), so the tool is modelled here: an in-line spindle on the flange axis, which is how a bolt runner is
fixtured on a robot. The robot part is Doosan's file, unmodified (cache_doosan_p3020.py).

  link_6 --fixed--> bolt_runner_base --prismatic bolt_runner_slide--> bolt_runner_quill
         --continuous bolt_runner_spindle--> bolt_runner_socket          bolt_runner_base --fixed--> bolt_runner_tcp
  bolt_runner_base --fixed--> d455_bracket --fixed--> camera_link --> camera_{depth,color}_optical_frame

An Intel RealSense D455 sits on a bracket on the adapter plate, beside the housing, looking along the spindle:
the arrangement of the M0609 lesson robot (isaacpjt/M0609/robot/m0609_rg2_d455.usd: camera on the flange
bracket, 45 mm off the axis, looking along +Z with image-up = +Y), moved out to clear the wider housing.
The URDF holds the bracket, the camera's weight and its frames; the camera model itself is NVIDIA's rsd455.usd,
added to the USD by import_p3020_bolt_runner.py.

Tool frame = flange frame: origin on the flange face, +Z out of the flange along the spindle.
bolt_runner_slide is the spring travel that keeps the socket on the bolt head while the bolt goes down;
bolt_runner_spindle is the motor (positive = clockwise seen from behind the tool = tightens).

usage: python build_p3020_bolt_runner.py [ROBOT_DIR]        (default: isaacsim/doosan_p3020)
Needs numpy, trimesh, manifold3d and usd-core: the venv of isaacsim/scene (requirements.txt there).
"""
import argparse
import json
import math
import os
import sys
import xml.dom.minidom

import numpy as np
import trimesh

ROBOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(ROBOT_DIR), "scene", "tools"))     # container_parts.py
from container_parts import diff, revolve  # noqa: E402

PKG = "p3020_bolt_runner_description"
DOOSAN = "assets/doosan_robot2/dsr_description2/urdf/p3020.urdf"       # below isaacsim/doosan_p3020
MM = 1e-3

# ---- tool geometry (m, tool frame) --------------------------------------------------------------
PLATE_R, PLATE_T = 0.050, 0.012        # adapter plate on the flange
BODY_R, BODY_Z1 = 0.038, 0.150         # motor housing
CASE_Z1, NOSE_R, NOSE_Z1 = 0.185, 0.024, 0.215     # hammer case taper, nose
SPINDLE_Z = 0.240                      # quill / socket frame origin on the axis, slide at 0
STROKE = 0.040                         # spring travel
BAR_R, SOCKET_R = 0.009, 0.017
SOCKET_Z0, SOCKET_Z1 = 0.010, 0.040    # socket body in its own frame
HEAD_H = 0.010                         # M16 bolt head
POCKET = 0.009                         # hex pocket depth: 1 mm less than the head, so the socket never rubs the lid
SOCKET_AF = 0.0246                     # 24 mm head + 0.3 mm clearance per flat
LEAD_IN = 0.002                        # chamfer at the pocket mouth
MASS = dict(base=3.2, quill=0.15, socket=0.25)
SPRING_K, SPRING_C = 1000.0, 20.0      # N/m, N s/m  (URDF cannot hold a spring: the simulator sets it)
MAX_TORQUE, MAX_RPM = 60.0, 300.0

# ---- wrist camera (m, tool frame) ---------------------------------------------------------------
# NVIDIA's rsd455.usd: origin at the centre of the front glass, +X the viewing direction, +Y left, +Z up,
# body 26 x 124 x 29 mm behind the origin; colour camera 11.5 mm right of the centre, left imager 47.5 mm left.
BRACKET_T = 0.006                      # plate on the front face of the adapter plate, around the housing
CAM_BODY = (0.124, 0.029, 0.026)       # width (tool X), height (tool Y), depth (tool Z)
CAM_Y = 0.065                          # camera centre off the spindle axis: body clears the cooling fins by 9 mm
CAM_Z = PLATE_T + BRACKET_T + CAM_BODY[2]          # front glass; the camera's back is on the bracket
CAM_LEFT, CAM_COLOR = 0.0475, -0.0115  # imagers along the camera's +Y (left) = tool +X
CAM_MASS, BRACKET_DENSITY = 0.103, 2700.0          # camera mass as in NVIDIA's asset; aluminium bracket
CAM_USD = "scene/assets/sensors/nvidia_realsense/Isaac/Sensors/Intel/RealSense/rsd455.usd"   # below isaacsim/
# camera body axes in the tool frame: forward = +Z, left = +X, up = +Y  (the tool is low in the image)
CAM_RPY = (-math.pi / 2, -math.pi / 2, 0.0)
OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)    # ROS optical frame (z forward, x right, y down) in a body frame


def cyl(r, z0, z1, sections=48):
    c = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=sections)
    c.apply_translation([0, 0, (z0 + z1) / 2])
    return c


def housing_mesh():
    mm = 1000.0
    prof = [(0, 0), (PLATE_R * mm - 1, 0), (PLATE_R * mm, 1), (PLATE_R * mm, PLATE_T * mm), (BODY_R * mm, PLATE_T * mm)]
    for z in (0.045, 0.060, 0.075, 0.090):                              # cooling fins
        prof += [(BODY_R * mm, z * mm - 4), (BODY_R * mm + 3, z * mm - 3), (BODY_R * mm + 3, z * mm + 3),
                 (BODY_R * mm, z * mm + 4)]
    prof += [(BODY_R * mm, BODY_Z1 * mm), (NOSE_R * mm + 4, CASE_Z1 * mm), (NOSE_R * mm, CASE_Z1 * mm + 3),
             (NOSE_R * mm, NOSE_Z1 * mm - 2), (NOSE_R * mm - 2, NOSE_Z1 * mm), (0, NOSE_Z1 * mm)]
    body = revolve(prof, sections=64)
    box = trimesh.creation.box(extents=[0.030, 0.044, 0.050])           # connector box for cable and air line
    box.apply_translation([BODY_R + 0.010, 0, 0.125])
    gland = trimesh.creation.cylinder(radius=0.009, height=0.030, sections=24)
    gland.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
    gland.apply_translation([BODY_R + 0.035, 0, 0.125])
    out = trimesh.boolean.union([body, box, gland], engine="manifold")
    assert out.is_watertight
    return out


def bracket_mesh():
    z0, z1 = PLATE_T, PLATE_T + BRACKET_T
    ring = cyl(PLATE_R, z0, z1, 64)
    top = CAM_Y + CAM_BODY[1] / 2 + 0.003
    tab = trimesh.creation.box(extents=[0.100, top - 0.030, BRACKET_T])
    tab.apply_translation([0, (top + 0.030) / 2, (z0 + z1) / 2])
    out = diff(trimesh.boolean.union([ring, tab], engine="manifold"), [cyl(BODY_R + 0.0005, z0 - 0.01, z1 + 0.01, 64)])
    assert out.is_watertight
    return out


def camera_box():
    box = trimesh.creation.box(extents=list(CAM_BODY))
    box.apply_translation([0, CAM_Y, CAM_Z - CAM_BODY[2] / 2])
    return box


def bracket_inertial(bracket):
    """Bracket and camera as one body: mass, centre of mass, inertia about it (tool frame)."""
    b, c = bracket.copy(), camera_box()
    b.density = BRACKET_DENSITY
    c.density = CAM_MASS / c.volume
    mass = b.mass + c.mass
    com = (b.mass * b.center_mass + c.mass * c.center_mass) / mass
    inertia = np.zeros((3, 3))
    for m in (b, c):
        d = m.center_mass - com
        inertia += m.moment_inertia + m.mass * (d @ d * np.eye(3) - np.outer(d, d))
    i = inertia
    return (f'<inertial><origin xyz="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" rpy="0 0 0"/><mass value="{mass:.4f}"/>'
            f'<inertia ixx="{i[0, 0]:.3e}" ixy="{i[0, 1]:.3e}" ixz="{i[0, 2]:.3e}" iyy="{i[1, 1]:.3e}" '
            f'iyz="{i[1, 2]:.3e}" izz="{i[2, 2]:.3e}"/></inertial>'), com, mass


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def socket_mesh():
    pocket_z0 = SOCKET_Z1 - POCKET
    body = trimesh.boolean.union([cyl(0.011, 0.0, SOCKET_Z0 + 0.001), cyl(SOCKET_R, SOCKET_Z0, SOCKET_Z1)],
                                 engine="manifold")
    hexagon = trimesh.creation.cylinder(radius=SOCKET_AF / math.sqrt(3), height=0.04, sections=6)
    hexagon.apply_translation([0, 0, pocket_z0 + 0.02])
    r0, r1 = SOCKET_AF / math.sqrt(3), (SOCKET_AF / 2 + LEAD_IN) / math.cos(math.radians(30))
    ring = [(r * math.cos(math.radians(60 * k)), r * math.sin(math.radians(60 * k)), z)
            for r, z in ((r0, SOCKET_Z1 - LEAD_IN), (r1, SOCKET_Z1 + 1e-4)) for k in range(6)]
    out = diff(body, [hexagon, trimesh.convex.convex_hull(np.array(ring))])
    assert out.is_watertight
    return out


def socket_walls():
    """Six convex pieces between the hex pocket and the outside of the socket (the pocket has to stay open)."""
    pocket_z0 = SOCKET_Z1 - POCKET
    corner = SOCKET_AF / math.sqrt(3)
    wide = corner + LEAD_IN / math.cos(math.radians(30))
    walls = []
    for k in range(6):
        a0, a1 = math.radians(60 * k), math.radians(60 * k + 60)
        pts = [(corner * math.cos(a), corner * math.sin(a), z) for a in (a0, a1) for z in (pocket_z0, SOCKET_Z1 - LEAD_IN)]
        pts += [(wide * math.cos(a), wide * math.sin(a), SOCKET_Z1) for a in (a0, a1)]
        pts += [(SOCKET_R * math.cos(a), SOCKET_R * math.sin(a), z)
                for a in np.linspace(a0, a1, 4) for z in (pocket_z0, SOCKET_Z1)]
        walls.append(trimesh.convex.convex_hull(np.array(pts)))
    return walls


def inertial(mesh, mass):
    m = mesh.copy()
    m.density = mass / m.volume
    c, i = m.center_mass, m.moment_inertia
    return (f'<inertial><origin xyz="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" rpy="0 0 0"/><mass value="{mass}"/>'
            f'<inertia ixx="{i[0, 0]:.3e}" ixy="{i[0, 1]:.3e}" ixz="{i[0, 2]:.3e}" iyy="{i[1, 1]:.3e}" '
            f'iyz="{i[1, 2]:.3e}" izz="{i[2, 2]:.3e}"/></inertial>'), c


def camera_xml(p, meshes, optical):
    """Bracket with the camera's weight, and the camera frames named as realsense-ros names them."""
    mesh = f"package://{PKG}/meshes"
    top = CAM_Y + CAM_BODY[1] / 2 + 0.003
    rpy = " ".join(f"{v:.7f}" for v in CAM_RPY)
    opt = " ".join(f"{v:.7f}" for v in OPTICAL_RPY)
    frames = f"""
  <link name="{p}camera_depth_optical_frame"/>
  <link name="{p}camera_color_optical_frame"/>
  <joint name="{p}camera_depth_optical_joint" type="fixed">
    <parent link="{p}camera_link"/><child link="{p}camera_depth_optical_frame"/>
    <origin xyz="0 0 0" rpy="{opt}"/>
  </joint>
  <joint name="{p}camera_color_optical_joint" type="fixed">
    <parent link="{p}camera_link"/><child link="{p}camera_color_optical_frame"/>
    <origin xyz="0 {CAM_COLOR - CAM_LEFT:.4f} 0" rpy="{opt}"/>
  </joint>""" if optical else ""
    return f"""
  <link name="{p}d455_bracket">
    {meshes['bracket'][0]}
    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="{mesh}/d455_bracket.stl"/></geometry>
      <material name="{p}bolt_runner_steel"/></visual>
    <collision><origin xyz="0 {(top + 0.030) / 2:.4f} {PLATE_T + BRACKET_T / 2:.4f}" rpy="0 0 0"/><geometry>
      <box size="0.100 {top - 0.030:.4f} {BRACKET_T}"/></geometry></collision>
    <collision><origin xyz="0 {CAM_Y} {CAM_Z - CAM_BODY[2] / 2:.4f}" rpy="0 0 0"/><geometry>
      <box size="{CAM_BODY[0]} {CAM_BODY[1]} {CAM_BODY[2]}"/></geometry></collision>
  </link>
  <link name="{p}camera_link"/>
  <joint name="{p}d455_bracket_mount" type="fixed">
    <parent link="{p}bolt_runner_base"/><child link="{p}d455_bracket"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <joint name="{p}camera_joint" type="fixed">
    <parent link="{p}d455_bracket"/><child link="{p}camera_link"/>
    <origin xyz="{CAM_LEFT} {CAM_Y} {CAM_Z:.4f}" rpy="{rpy}"/>
  </joint>{frames}"""


def tool_xml(p, fixed, meshes):
    """Links and joints of the tool. p: name prefix (a string, may hold ${prefix}), fixed: both tool joints rigid."""
    mesh = f"package://{PKG}/meshes"
    pocket_z0 = SOCKET_Z1 - POCKET

    def cylinder(r, z0, z1):
        return (f'<collision><origin xyz="0 0 {(z0 + z1) / 2:.4f}" rpy="0 0 0"/><geometry>'
                f'<cylinder radius="{r}" length="{z1 - z0:.4f}"/></geometry></collision>')

    # colours are robot-level materials: Isaac Sim's importer ignores a colour written inside a <visual>
    colours = dict(bolt_runner_housing='0.16 0.17 0.19 1', bolt_runner_steel='0.62 0.63 0.65 1',
                   bolt_runner_black='0.07 0.07 0.08 1')
    materials = "".join(f'\n  <material name="{p}{name}"><color rgba="{rgba}"/></material>'
                        for name, rgba in colours.items())

    def visual(name, material):
        return (f'<visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="{mesh}/{name}.stl"/></geometry>'
                f'<material name="{p}{material}"/></visual>')

    walls = "".join(f'<collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry>'
                    f'<mesh filename="{mesh}/bolt_runner_socket_wall_{k}.stl"/></geometry></collision>' for k in range(6))
    slide = ('type="fixed"' if fixed else 'type="prismatic"')
    spin = ('type="fixed"' if fixed else 'type="continuous"')
    slide_extra = "" if fixed else (f'<axis xyz="0 0 1"/><limit lower="0" upper="{STROKE}" effort="200" velocity="0.5"/>'
                                    f'<dynamics damping="{SPRING_C}" friction="0"/>')
    spin_extra = "" if fixed else (f'<axis xyz="0 0 1"/><limit effort="{MAX_TORQUE}" velocity="{MAX_RPM * math.pi / 30:.3f}"/>'
                                   f'<dynamics damping="0" friction="0"/>')
    # with fixed joints the socket is drawn where it works: spring half compressed
    slide_z = SPINDLE_Z + (STROKE / 2 if fixed else 0.0)
    return materials + f"""
  <link name="{p}bolt_runner_base">
    {meshes['base'][0]}
    {visual('bolt_runner_housing', 'bolt_runner_housing')}
    {cylinder(PLATE_R, 0.0, PLATE_T)}
    {cylinder(BODY_R + 0.003, PLATE_T, BODY_Z1)}
    {cylinder(NOSE_R + 0.004, BODY_Z1, NOSE_Z1)}
  </link>
  <link name="{p}bolt_runner_quill">
    {meshes['quill'][0]}
    {visual('bolt_runner_quill', 'bolt_runner_steel')}
  </link>
  <link name="{p}bolt_runner_socket">
    {meshes['socket'][0]}
    {visual('bolt_runner_socket', 'bolt_runner_black')}
    {cylinder(SOCKET_R, SOCKET_Z0, pocket_z0)}
    {walls}
  </link>
  <link name="{p}bolt_runner_tcp"/>
  <joint name="{p}bolt_runner_slide" {slide}>
    <parent link="{p}bolt_runner_base"/><child link="{p}bolt_runner_quill"/>
    <origin xyz="0 0 {slide_z:.4f}" rpy="0 0 0"/>{slide_extra}
  </joint>
  <joint name="{p}bolt_runner_spindle" {spin}>
    <parent link="{p}bolt_runner_quill"/><child link="{p}bolt_runner_socket"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>{spin_extra}
  </joint>
  <joint name="{p}bolt_runner_tcp_fixed" type="fixed">
    <parent link="{p}bolt_runner_base"/><child link="{p}bolt_runner_tcp"/>
    <origin xyz="0 0 {SPINDLE_Z + SOCKET_Z1 + STROKE:.4f}" rpy="0 0 0"/>
  </joint>"""


def mount_xml(p, parent):
    return f"""
  <joint name="{p}bolt_runner_mount" type="fixed">
    <parent link="{parent}"/><child link="{p}bolt_runner_base"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>"""


def pretty(xml_text):
    lines = xml.dom.minidom.parseString(xml_text).toprettyxml(indent="  ").splitlines()
    return "\n".join(line for line in lines if line.strip()) + "\n"


def build(package_root):
    out = os.path.join(package_root, "assets", PKG)
    for d in ("meshes", "xacro", "urdf", "config"):
        os.makedirs(os.path.join(out, d), exist_ok=True)
    parts = dict(base=housing_mesh(), quill=cyl(BAR_R, -0.070, 0.0, 32), socket=socket_mesh())
    files = dict(base="bolt_runner_housing", quill="bolt_runner_quill", socket="bolt_runner_socket")
    meshes = {}
    for key, mesh in parts.items():
        mesh.export(os.path.join(out, "meshes", files[key] + ".stl"))
        meshes[key] = inertial(mesh, MASS[key])
    for k, wall in enumerate(socket_walls()):
        wall.export(os.path.join(out, "meshes", f"bolt_runner_socket_wall_{k}.stl"))
    bracket = bracket_mesh()
    bracket.export(os.path.join(out, "meshes", "d455_bracket.stl"))
    meshes['bracket'] = bracket_inertial(bracket)
    body = rpy_matrix(CAM_RPY)                       # columns: camera forward, left, up in the tool frame
    assert np.allclose(body, [[0, 1, 0], [0, 0, 1], [1, 0, 0]], atol=1e-9)
    optical = body @ rpy_matrix(OPTICAL_RPY)         # columns: image right, image down, viewing direction
    assert np.allclose(optical, [[-1, 0, 0], [0, -1, 0], [0, 0, 1]], atol=1e-9)

    # ---- xacro macro -------------------------------------------------------------------------------
    macro = f"""<?xml version="1.0"?>
<!-- Generated by isaacsim/doosan_p3020/bolt_runner/build_p3020_bolt_runner.py: edit the numbers there. -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <!-- parent: the flange link (link_6 on a Doosan robot). fixed: true makes the two tool joints rigid,
       for a robot_state_publisher that gets joint states from the robot driver only. -->
  <xacro:macro name="bolt_runner" params="parent prefix:='' fixed:=false camera:=true optical_frames:=true">
    <xacro:if value="${{fixed}}">{tool_xml('${prefix}', True, meshes)}
    </xacro:if>
    <xacro:unless value="${{fixed}}">{tool_xml('${prefix}', False, meshes)}
    </xacro:unless>{mount_xml('${prefix}', '${parent}')}
    <!-- RealSense D455 on its bracket. optical_frames:=false when the realsense2_camera node publishes the
         frames below camera_link itself. -->
    <xacro:if value="${{camera}}">
      <xacro:if value="${{optical_frames}}">{camera_xml('${prefix}', meshes, True)}
      </xacro:if>
      <xacro:unless value="${{optical_frames}}">{camera_xml('${prefix}', meshes, False)}
      </xacro:unless>
    </xacro:if>
  </xacro:macro>
</robot>
"""
    with open(os.path.join(out, "xacro", "bolt_runner.xacro"), "w") as f:
        f.write(macro)
    top = f"""<?xml version="1.0"?>
<!-- Doosan P3020 with the bolt runner, for the doosan-robot2 driver: everything Doosan's own
     p3020.urdf.xacro defines (robot, ros2_control, its arguments) plus the tool on link_6.
     tool_joints:=fixed (default) for the real robot, tool_joints:=active when something publishes
     bolt_runner_slide and bolt_runner_spindle.
     camera_optical_frames:=false when the realsense2_camera node publishes its own frames under camera_link. -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="p3020">
  <xacro:arg name="tool_joints" default="fixed"/>
  <xacro:arg name="camera_optical_frames" default="true"/>
  <xacro:include filename="$(find dsr_description2)/xacro/p3020.urdf.xacro"/>
  <xacro:include filename="$(find {PKG})/xacro/bolt_runner.xacro"/>
  <xacro:bolt_runner parent="link_6" fixed="${{'$(arg tool_joints)' == 'fixed'}}"
                     optical_frames="$(arg camera_optical_frames)"/>
</robot>
"""
    with open(os.path.join(out, "xacro", "p3020_bolt_runner.urdf.xacro"), "w") as f:
        f.write(top)

    # ---- plain URDF: the official file with the tool appended ----------------------------------------
    src = os.path.join(package_root, DOOSAN)
    if not os.path.isfile(src):
        raise SystemExit(f"missing {src}: run python3 cache_doosan_p3020.py first")
    robot = open(src).read()
    end = robot.rindex("</robot>")
    robot = (robot[:end] + tool_xml("", False, meshes) + mount_xml("", "link_6") + camera_xml("", meshes, True)
             + "\n</robot>\n")
    robot = robot.replace('<robot name="p3020"', '<robot name="p3020_bolt_runner"', 1)
    header = ("<?xml version=\"1.0\"?>\n<!-- Generated by isaacsim/doosan_p3020/bolt_runner/build_p3020_bolt_runner.py:\n"
              "     Doosan Robotics' dsr_description2/urdf/p3020.urdf (Apache-2.0), unmodified, plus the bolt runner\n"
              "     and its RealSense D455 bracket and frames. -->\n")
    with open(os.path.join(out, "urdf", "p3020_bolt_runner.urdf"), "w") as f:
        f.write(header + pretty(robot).split("\n", 1)[1])

    # ---- numbers for the robot controller ----------------------------------------------------------
    cam_com, cam_mass = meshes['bracket'][1], meshes['bracket'][2]
    total = sum(MASS.values()) + cam_mass
    cog = (sum(MASS[k] * (meshes[k][1] + np.array([0, 0, 0 if k == "base" else SPINDLE_Z + STROKE / 2]))
               for k in MASS) + cam_mass * cam_com) / total
    tcp_z = SPINDLE_Z + SOCKET_Z1 + STROKE
    half_h = math.degrees(math.atan(3.896 / 2 / 1.93))        # focal length and aperture of the asset's cameras
    half_v = math.degrees(math.atan(2.453 / 2 / 1.93))
    info = dict(
        units="m, kg", flange_link="link_6", tool_frame="origin on the flange face, +Z out of the flange",
        tcp=dict(link="bolt_runner_tcp", xyz_m=[0.0, 0.0, round(SPINDLE_Z + SOCKET_Z1 + STROKE, 4)],
                 rpy_deg=[0.0, 0.0, 0.0], meaning="socket mouth with the spring relaxed",
                 doosan_set_tcp_mm_deg=[0.0, 0.0, round(1000 * (SPINDLE_Z + SOCKET_Z1 + STROKE), 1), 0.0, 0.0, 0.0]),
        tool_weight_kg=round(total, 3), tool_cog_m=[round(float(v), 4) for v in cog],
        joints=dict(slide="bolt_runner_slide", spindle="bolt_runner_spindle"),
        slide=dict(stroke=STROKE, spring_n_per_m=SPRING_K, damping_n_s_per_m=SPRING_C,
                   socket_mouth_z_retracted=round(SPINDLE_Z + SOCKET_Z1, 4),
                   socket_mouth_z_extended=round(SPINDLE_Z + SOCKET_Z1 + STROKE, 4)),
        spindle=dict(positive="clockwise seen from behind the tool: tightens a right-hand bolt",
                     max_torque_nm=MAX_TORQUE, max_rpm=MAX_RPM),
        socket=dict(across_flats=SOCKET_AF, pocket_depth=POCKET, outer_radius=SOCKET_R, fits="M16 hex head, 24 mm"),
        camera=dict(
            model="Intel RealSense D455", usd=CAM_USD, link="d455_bracket",
            usd_mount=dict(prim="realsense_d455", translate=[0.0, CAM_Y, round(CAM_Z, 4)], rotateZYX_deg=[-90.0, 0.0, -90.0],
                           note="as on the M0609 lesson robot: RSD455 rigid body API removed, Imu_Sensor inactive"),
            mass_kg=CAM_MASS, bracket_and_camera_kg=round(float(cam_mass), 4),
            view="along the spindle (+Z of the tool frame); image up = +Y, image right = -X of the tool frame",
            field_of_view_deg=[round(2 * half_h, 1), round(2 * half_v, 1)],
            frames=dict(
                camera_link=dict(xyz_m=[CAM_LEFT, CAM_Y, round(CAM_Z, 4)], axes="x forward, y left, z up",
                                 prim="RSD455/Camera_OmniVision_OV9782_Left"),
                camera_depth_optical_frame=dict(xyz_m=[CAM_LEFT, CAM_Y, round(CAM_Z, 4)],
                                                prim="RSD455/Camera_OmniVision_OV9782_Left"),
                camera_color_optical_frame=dict(xyz_m=[CAM_COLOR, CAM_Y, round(CAM_Z, 4)],
                                                prim="RSD455/Camera_OmniVision_OV9782_Color")),
            pseudo_depth_prim=dict(prim="RSD455/Camera_Pseudo_Depth", xyz_m=[0.0, CAM_Y, round(CAM_Z, 4)],
                                   note="body centre: 47.5 mm from camera_depth_optical_frame"),
            color_optical_to_tcp_m=[CAM_COLOR, CAM_Y, round(tcp_z - CAM_Z, 4)],
            color_optical_to_tcp_meaning="the TCP seen in camera_color_optical_frame (x right, y down, z forward)"),
    )
    with open(os.path.join(out, "config", "bolt_runner.json"), "w") as f:
        json.dump(info, f, indent=1)

    with open(os.path.join(out, "package.xml"), "w") as f:
        f.write(f"""<?xml version="1.0"?>
<package format="3">
  <name>{PKG}</name>
  <version>0.1.0</version>
  <description>Doosan P3020 with an impact bolt runner (M16 hex socket) on the tool flange: URDF, xacro, meshes.</description>
  <maintainer email="user@example.com">maintainer</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>dsr_description2</exec_depend>
  <exec_depend>xacro</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <!-- the camera frames are named as realsense2_camera names them (camera_link, camera_*_optical_frame) -->
  <export><build_type>ament_cmake</build_type></export>
</package>
""")
    with open(os.path.join(out, "CMakeLists.txt"), "w") as f:
        f.write(f"""cmake_minimum_required(VERSION 3.8)
project({PKG})
find_package(ament_cmake REQUIRED)
install(DIRECTORY meshes xacro urdf config DESTINATION share/${{PROJECT_NAME}})
ament_package()
""")
    print(f"  bolt runner: {total:.2f} kg, socket mouth {1000 * (SPINDLE_Z + SOCKET_Z1):.0f}..."
          f"{1000 * (SPINDLE_Z + SOCKET_Z1 + STROKE):.0f} mm from the flange, AF {1000 * SOCKET_AF:.1f} x "
          f"{1000 * POCKET:.0f} mm pocket, housing {len(parts['base'].faces)} faces\n"
          f"  D455: glass centre at (0, {1000 * CAM_Y:.0f}, {1000 * CAM_Z:.0f}) mm, bracket + camera {cam_mass:.3f} kg, "
          f"tool cog {[round(float(v), 4) for v in cog]}\n  wrote {os.path.relpath(out)}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("root", nargs="?", default=ROBOT_DIR)
    np.seterr(all="ignore")
    build(os.path.abspath(ap.parse_args().root))
