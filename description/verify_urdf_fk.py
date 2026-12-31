#!/usr/bin/env python3
"""Verify uarm_scene.urdf forward kinematics matches uArm firmware getXYZFromAngle formula.

Runs 501 random joint configurations (seed fixed) and compares the level_link position
and suction_cup_link vertical orientation against the firmware parallelogram equations:
    stretch = LA*cos(left) + UA*cos(right) + L2 + FO
    height  = LA*sin(left) - UA*sin(right) + L1
    x = stretch*sin(rot), y = -stretch*cos(rot), z_p2220 = height - HO

Pure Python stdlib (math + xml.etree.ElementTree), no numpy required.
"""
import math
import os
import random
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "uarm_scene_description", "urdf", "uarm_scene.urdf")

LA, UA, L1, L2 = 142.07, 158.81, 106.6, 13.2
HO, FO = 74.55, 56.65
Z_FLOOR_FROM_P2220 = 137.5  # mm


def mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def mat_vec(T, p):
    x, y, z = p
    return (
        T[0][0] * x + T[0][1] * y + T[0][2] * z + T[0][3],
        T[1][0] * x + T[1][1] * y + T[1][2] * z + T[1][3],
        T[2][0] * x + T[2][1] * y + T[2][2] * z + T[2][3],
    )


def origin_rpy_to_mat(xyz, rpy):
    x, y, z = xyz
    r, p, yw = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(yw), math.sin(yw)
    # URDF fixed-axis roll-pitch-yaw: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
    R = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    return [
        [R[0][0], R[0][1], R[0][2], x],
        [R[1][0], R[1][1], R[1][2], y],
        [R[2][0], R[2][1], R[2][2], z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def axis_angle_mat(ax, angle):
    x, y, z = ax
    n = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return [
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s, 0.0],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s, 0.0],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def parse_joints():
    root = ET.parse(URDF).getroot()
    joints = {}
    for j in root.findall("joint"):
        name = j.attrib["name"]
        parent = j.find("parent").attrib["link"]
        child = j.find("child").attrib["link"]
        org = j.find("origin")
        xyz = [float(v) for v in org.attrib.get("xyz", "0 0 0").split()] if org is not None else [0, 0, 0]
        rpy = [float(v) for v in org.attrib.get("rpy", "0 0 0").split()] if org is not None else [0, 0, 0]
        ax_el = j.find("axis")
        axis = [float(v) for v in ax_el.attrib["xyz"].split()] if ax_el is not None else [0, 0, 1]
        joints[child] = {"name": name, "parent": parent, "xyz": xyz, "rpy": rpy, "type": j.attrib["type"], "axis": axis}
    return joints


def fk_chain(joints, target_link, q_map):
    chain = []
    cur = target_link
    while cur in joints:
        j = joints[cur]
        chain.append(j)
        cur = j["parent"]
    chain.reverse()
    T = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    for j in chain:
        T = mat_mul(T, origin_rpy_to_mat(j["xyz"], j["rpy"]))
        if j["type"] in ("revolute", "continuous"):
            q = q_map.get(j["name"], 0.0)
            T = mat_mul(T, axis_angle_mat(j["axis"], q))
    return T


def main():
    joints = parse_joints()
    rng = random.Random(20261225)
    max_pos_err_mm = 0.0
    max_tilt_err_rad = 0.0

    for i in range(501):
        rot = rng.uniform(-120.0, 120.0)
        left = rng.uniform(15.0, 80.0)
        right = rng.uniform(10.0, 85.0)
        # Skip kinematically degenerate stretch=0 configs
        stretch_mm = LA * math.cos(math.radians(left)) + UA * math.cos(math.radians(right)) + L2 + FO
        height_mm = LA * math.sin(math.radians(left)) - UA * math.sin(math.radians(right)) + L1
        fx_mm = stretch_mm * math.sin(math.radians(rot))
        fy_mm = -stretch_mm * math.cos(math.radians(rot))
        fz_p2220 = height_mm - HO
        fwz_world_mm = fz_p2220 + Z_FLOOR_FROM_P2220

        q_base = math.radians(rot) - math.pi / 2.0
        q_lower = math.radians(left)
        q_upper = math.radians(left + right)
        q_wrist = math.radians(-right)
        q_map = {
            "base_revolute_joint": q_base,
            "lower_arm_joint": q_lower,
            "upper_arm_joint": q_upper,
            "wrist_level_joint": q_wrist,
        }

        T_level = fk_chain(joints, "level_link", q_map)
        px, py, pz = mat_vec(T_level, (0.0, 0.0, 0.0))
        err_mm = math.sqrt((px * 1000.0 - fx_mm) ** 2 + (py * 1000.0 - fy_mm) ** 2 + (pz * 1000.0 - fwz_world_mm) ** 2)
        max_pos_err_mm = max(max_pos_err_mm, err_mm)

        # Suction cup frame Z axis should point straight down (0, 0, -1) -> cup local -Z down or +Z?
        # Check level_link local Z axis direction in world; parallelogram keeps wrist horizontal so local +Z = (0,0,+1).
        T_cup = fk_chain(joints, "suction_cup_link", q_map)
        zx, zy, zz = T_cup[0][2], T_cup[1][2], T_cup[2][2]
        tilt = math.sqrt(zx * zx + zy * zy + abs(zz - 1.0) * abs(zz - 1.0))  # deviation from pure vertical axis
        max_tilt_err_rad = max(max_tilt_err_rad, math.hypot(zx, zy))

    print(f"Checked 501 random poses: max position error = {max_pos_err_mm:.12f} mm, max cup tilt error = {max_tilt_err_rad:.12e} rad")
    assert max_pos_err_mm < 1e-6, f"Position mismatch: {max_pos_err_mm}"
    assert max_tilt_err_rad < 1e-9, f"Tilt mismatch: {max_tilt_err_rad}"
    print("PASS URDF firmware-exact FK verification (position < 1e-6 mm, suction cup vertical)")


if __name__ == "__main__":
    main()
