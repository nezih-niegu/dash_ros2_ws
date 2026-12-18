#!/usr/bin/env python3
"""Convert the 'Guayabera' person URDF (14 links / 13 joints, STL meshes) into an
articulated, physically plausible 91 kg PASSENGER for the Dashgo B1 (Session 5).

What it does
  1. Mass distribution: the original masses (105 kg, 47 % in the arms+legs is
     wrong) are replaced by Winter's anthropometric segment fractions scaled to
     the requested body mass (default 91 kg).
  2. Inertia and centre of mass of every segment are computed from the convex
     hull of that segment's own STL meshes, with the segment mass.
  3. All joints become PASSIVE spring-dampers (muscle tone): legs nearly locked,
     arms swing, head turns, wrists flop.
  4. Two virtual joints are added between the robot's top plate and the body:
     passenger_sway_pitch / passenger_sway_roll ("ankle strategy"): torsional
     spring K = k * m g h plus a damper, pre-loaded so that standing upright is
     an equilibrium (the body COM is a few cm in front of the ankles).
     NERVOUS PASSENGER (Session 5): k_pitch = 0.85 < 1, so the person alone is
     an UNSTABLE inverted pendulum (intrinsic ankle stiffness of real people is
     ~90 % of m g h; they need active control, which this person has lost).
     Sideways the feet are apart, k_roll = 3.0 > 1: stable.
  4b. T-pose: the shoulders are rotated 90 deg so the arms are horizontal and
     swing about vertical axes (soft springs): the person "flails".
  4c. Gazebo ApplyJointForce systems on the sway joints and shoulders so a ROS
     node can inject the nervous pushes and fidgeting (see nervous_passenger).
  5. Writes urdf/passenger.urdf.xacro (a xacro macro) and copies the meshes to
     meshes/passenger/ in dashgo_description.

Usage:  python3 tools/build_passenger.py <Guayabera folder> <dashgo_description folder> [mass]
"""
import math
import os
import shutil
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

# Winter (2009), Biomechanics and Motor Control of Human Movement, table 4.1
WINTER = {"head": 0.081, "torso": 0.497, "arm": 0.028, "forearm": 0.016, "hand": 0.006,
          "thigh": 0.100, "shin": 0.0465, "foot": 0.0145}

# passive joint behaviour: (stiffness N m/rad, damping N m s/rad, spring reference rad)
PASSIVE = {"head_joint": (25.0, 2.0, 0.0),
           "arm_joint": (8.0, 1.0, 0.0),         # T-pose shoulder, vertical axis: arms flail
           "forearm_joint": (10.0, 0.8, -0.15),  # elbow slightly bent
           "hand_joint": (3.0, 0.15, 0.0),
           "thigh_joint": (3000.0, 80.0, 0.0),   # standing: legs practically locked
           "shin_joint": (3000.0, 80.0, 0.02),
           "foot_joint": (1500.0, 40.0, 0.0)}


def segment(link):
    for k in ("forearm", "arm", "hand", "thigh", "shin", "foot", "head", "torso"):
        if k in link:
            return k
    raise ValueError(link)


def passive_params(joint):
    for k, v in PASSIVE.items():
        if joint.endswith(k) and (k != "arm_joint" or "forearm" not in joint):
            return v
    raise ValueError(joint)


def fmt(v):
    return " ".join(f"{x:.6g}" for x in v)


def main():
    src, desc = sys.argv[1], sys.argv[2]
    body_mass = float(sys.argv[3]) if len(sys.argv) > 3 else 91.0
    k_ratio_pitch = float(sys.argv[4]) if len(sys.argv) > 4 else 0.85
    k_ratio_roll = 3.0
    tpose = {"left_arm_joint": "1.5708 0 0", "right_arm_joint": "-1.5708 0 0"}
    root = ET.parse(os.path.join(src, "person.urdf")).getroot()
    mesh_out = os.path.join(desc, "meshes", "passenger")
    os.makedirs(mesh_out, exist_ok=True)

    links, joints = {}, []
    for ln in root.findall("link"):
        name = ln.get("name")
        visuals = []
        verts = []
        for vis in ln.findall("visual"):
            fn = vis.find("geometry/mesh").get("filename")
            base = os.path.basename(fn)
            shutil.copy(os.path.join(src, fn), os.path.join(mesh_out, base))
            col = vis.find("material/color").get("rgba")
            visuals.append((base, col))
            verts.append(trimesh.load(os.path.join(src, fn)).vertices)
        hull = trimesh.Trimesh(np.vstack(verts)).convex_hull
        m = WINTER[segment(name)] * body_mass
        hull.density = m / hull.volume
        links[name] = dict(visuals=visuals, mass=m, com=hull.center_mass,
                           I=hull.moment_inertia, hull=hull)
    for jt in root.findall("joint"):
        lim = jt.find("limit")
        joints.append(dict(name=jt.get("name"), parent=jt.find("parent").get("link"),
                           child=jt.find("child").get("link"),
                           xyz=[float(q) for q in jt.find("origin").get("xyz").split()],
                           axis=jt.find("axis").get("xyz"),
                           lower=float(lim.get("lower")), upper=float(lim.get("upper"))))

    # whole-body COM height and inertia about the floor point (zero pose, torso frame)
    def rot_x(a):
        c, s_ = math.cos(a), math.sin(a)
        return np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]])

    pose = {"torso": (np.zeros(3), np.eye(3))}
    for _ in range(6):
        for j in joints:
            if j["parent"] in pose and j["child"] not in pose:
                p0, R0 = pose[j["parent"]]
                R = R0 @ (rot_x(float(tpose[j["name"]].split()[0])) if j["name"] in tpose else np.eye(3))
                pose[j["child"]] = (p0 + R0 @ np.array(j["xyz"]), R)
    M = sum(L["mass"] for L in links.values())
    wcom = {n: pose[n][0] + pose[n][1] @ L["com"] for n, L in links.items()}
    com = sum(L["mass"] * wcom[n] for n, L in links.items()) / M

    def inertia_about_floor(axis):
        tot = 0.0
        for n, L in links.items():
            Iw = pose[n][1] @ L["I"] @ pose[n][1].T
            r = wcom[n]
            d2 = (r[0] ** 2 + r[2] ** 2) if axis == 1 else (r[1] ** 2 + r[2] ** 2)
            tot += Iw[axis, axis] + L["mass"] * d2
        return tot
    I_pitch, I_roll = inertia_about_floor(1), inertia_about_floor(0)
    h = com[2]
    mgh = M * 9.81 * h
    k_pitch, k_roll = k_ratio_pitch * mgh, k_ratio_roll * mgh
    c_pitch = 0.4 * math.sqrt(mgh * I_pitch)          # passive damping only (unstable if k < 1)
    c_roll = 2 * 0.5 * math.sqrt((k_roll - mgh) * I_roll)
    # pre-load: gravity torque of the COM offset is balanced at zero lean
    ref_pitch = -M * 9.81 * com[0] / k_pitch
    ref_roll = M * 9.81 * com[1] / k_roll
    feet_z = min(L["hull"].bounds[0][2] + pose[n][0][2] for n, L in links.items())
    print(f"mass {M:.1f} kg, COM ({com[0]:.3f}, {com[1]:.3f}, {h:.3f}) m, "
          f"I_pitch {I_pitch:.1f} I_roll {I_roll:.1f} kg m^2, m g h {mgh:.0f} N m/rad")
    print(f"sway pitch K={k_pitch:.0f} ({k_ratio_pitch} mgh) c={c_pitch:.0f} ref={ref_pitch:.4f} | "
          f"roll K={k_roll:.0f} c={c_roll:.0f} ref={ref_roll:.4f}")

    P = "passenger_"
    out = ['<?xml version="1.0"?>',
           "<!-- GENERATED by tools/build_passenger.py from the Guayabera person model.",
           f"     {M:.0f} kg standing passenger, COM {h:.2f} m above the soles, 14 links,",
           "     13 passive body joints + 2 virtual sway joints (ankle strategy).",
           "     Masses: Winter segment fractions. Inertias: convex hull of each segment.",
           "     Do not edit by hand: re-run the script instead. -->",
           '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">',
           '  <xacro:macro name="passenger" params="parent x z">',
           '    <!-- sway: K = 1.5 m g h (pitch), 3.0 m g h (roll, feet apart) -->',
           f'    <joint name="{P}mount" type="fixed">',
           '      <parent link="${parent}"/>', f'      <child link="{P}sway_link"/>',
           '      <origin xyz="${x} 0 ${z}" rpy="0 0 0"/>', "    </joint>",
           f'    <link name="{P}sway_link">',
           '      <inertial><mass value="0.01"/><inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/></inertial>',
           "    </link>"]

    def sway(name, parent, child, axis, K, c, ref):
        return [f'    <joint name="{P}{name}" type="revolute">',
                f'      <parent link="{parent}"/>', f'      <child link="{child}"/>',
                f'      <origin xyz="0 0 {-feet_z:.4f}" rpy="0 0 0"/>' if name == "sway_roll" else
                '      <origin xyz="0 0 0" rpy="0 0 0"/>',
                f'      <axis xyz="{axis}"/>',
                '      <limit lower="-0.6" upper="0.6" effort="2000" velocity="10"/>',
                f'      <dynamics damping="{c:.1f}" friction="0.0"/>', "    </joint>",
                f'    <gazebo reference="{P}{name}">',
                f"      <springStiffness>{K:.1f}</springStiffness>",
                f"      <springReference>{ref:.5f}</springReference>", "    </gazebo>"]

    out += [f'    <link name="{P}roll_link">',
            '      <inertial><mass value="0.01"/><inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/></inertial>',
            "    </link>"]
    out += sway("sway_roll", f"{P}sway_link", f"{P}roll_link", "1 0 0", k_roll, c_roll, ref_roll)
    out += sway("sway_pitch", f"{P}roll_link", f"{P}torso", "0 1 0", k_pitch, c_pitch, ref_pitch)

    for n, L in links.items():
        I = L["I"]
        out.append(f'    <link name="{P}{n}">')
        for base, col in L["visuals"]:
            out += ["      <visual>",
                    f'        <geometry><mesh filename="package://dashgo_description/meshes/passenger/{base}"/></geometry>',
                    f'        <material name="{P}{base[:-4]}"><color rgba="{col}"/></material>',
                    "      </visual>"]
        out += ["      <inertial>", f'        <origin xyz="{fmt(L["com"])}" rpy="0 0 0"/>',
                f'        <mass value="{L["mass"]:.4f}"/>',
                f'        <inertia ixx="{I[0,0]:.5g}" ixy="{I[0,1]:.5g}" ixz="{I[0,2]:.5g}" '
                f'iyy="{I[1,1]:.5g}" iyz="{I[1,2]:.5g}" izz="{I[2,2]:.5g}"/>',
                "      </inertial>", "    </link>"]
    for j in joints:
        K, c, ref = passive_params(j["name"])
        out += [f'    <joint name="{P}{j["name"]}" type="revolute">',
                f'      <parent link="{P}{j["parent"]}"/>', f'      <child link="{P}{j["child"]}"/>',
                f'      <origin xyz="{fmt(j["xyz"])}" rpy="{tpose.get(j["name"], "0 0 0")}"/>',
                f'      <axis xyz="{j["axis"]}"/>',
                f'      <limit lower="{j["lower"]}" upper="{j["upper"]}" effort="300" velocity="5"/>',
                f'      <dynamics damping="{c}" friction="0.0"/>', "    </joint>",
                f'    <gazebo reference="{P}{j["name"]}">',
                f"      <springStiffness>{K}</springStiffness>",
                f"      <springReference>{ref}</springReference>", "    </gazebo>"]
    # Gazebo: joint-force inputs for the nervous person (bridged from ROS)
    out.append("    <gazebo>")
    for jn in ("sway_pitch", "sway_roll", "left_arm_joint", "right_arm_joint"):
        out += ['      <plugin filename="gz-sim-apply-joint-force-system" name="gz::sim::systems::ApplyJointForce">',
                f"        <joint_name>{P}{jn}</joint_name>", "      </plugin>"]
    out.append("    </gazebo>")
    out += ["  </xacro:macro>", "</robot>", ""]
    path = os.path.join(desc, "urdf", "passenger.urdf.xacro")
    open(path, "w").write("\n".join(out))
    print("wrote", path)
    # numbers the simulators and the guide need
    print(f"PASSENGER = dict(mass={M:.2f}, h={h:.4f}, I={I_pitch:.2f}, I_roll={I_roll:.2f}, "
          f"k_pitch={k_pitch:.1f}, c_pitch={c_pitch:.1f}, k_roll={k_roll:.1f}, c_roll={c_roll:.1f}, "
          f"mount_x=-0.110026)")


if __name__ == "__main__":
    main()
