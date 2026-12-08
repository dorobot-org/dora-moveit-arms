#!/usr/bin/env python3
"""Rebuild the package's left-arm description and position-servo model from its pinned source URDF."""
import argparse
import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

HERE = Path(__file__).resolve().parent
SOURCE_SHA256 = "f751dbd8a0cdb653dc705cc8aaa36de6658054d0fb98faf18c0462a6707d20e5"
JOINT_NAMES = [
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
]
POSES = {
    "home": [0.0, 0.3, 0.0, 1.0, 0.0, 0.0, 0.0],
    "safe": [-0.15, 0.4, -0.1, 1.0, 0.0, 0.0, 0.0],
    "forward": [-0.4, 0.25, 0.0, 1.15, 0.0, 0.0, 0.0],
    "outward": [-0.25, 0.65, 0.15, 0.9, 0.1, 0.0, 0.0],
    "raised": [-0.65, 0.4, -0.15, 1.35, 0.0, 0.1, -0.1],
}
RADII = [0.035, 0.035, 0.03, 0.03, 0.025, 0.022, 0.018, 0.022]


def vector(value):
    return [float(x) for x in value.split()]


def numbers(values):
    return " ".join(f"{float(x):.12g}" for x in values)


def rotation(rpy):
    return Rotation.from_euler("xyz", rpy).as_matrix()


def inertial(body, link):
    source = link.find("inertial")
    origin, inertia = source.find("origin"), source.find("inertia")
    if any(abs(x) > 1e-12 for x in vector(origin.get("rpy", "0 0 0"))):
        raise ValueError("the pinned source's inertial frames must be unrotated")
    ET.SubElement(body, "inertial", pos=origin.get("xyz", "0 0 0"),
                  mass=source.find("mass").get("value"),
                  fullinertia=numbers([inertia.get(k) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]))


def outputs():
    source = HERE / "g1_source.urdf"
    if hashlib.sha256(source.read_bytes()).hexdigest() != SOURCE_SHA256:
        raise ValueError("G1 source checksum does not match the pinned official URDF")
    root = ET.parse(source).getroot()
    joints = {j.get("name"): j for j in root.findall("joint")}
    links = {link.get("name"): link for link in root.findall("link")}
    selected = [joints[name] for name in JOINT_NAMES]
    anchor = selected[0].find("origin")
    anchor_xyz = np.array(vector(anchor.get("xyz")))
    anchor_rotation = rotation(vector(anchor.get("rpy")))
    tool = vector(joints["left_hand_palm_joint"].find("origin").get("xyz"))
    description_joints = []
    for i, joint in enumerate(selected):
        origin, limit = joint.find("origin"), joint.find("limit")
        description_joints.append({
            "name": joint.get("name"), "type": "revolute",
            "lower": float(limit.get("lower")), "upper": float(limit.get("upper")),
            # Deliberately conservative operating limits; rated limits remain in g1_source.urdf.
            "velocity": 0.5, "effort": float(limit.get("effort")), "acceleration": 1.0,
            "axis": vector(joint.find("axis").get("xyz")),
            "origin": {"xyz": [0.0] * 3 if i == 0 else vector(origin.get("xyz")),
                       "rpy": [0.0] * 3 if i == 0 else vector(origin.get("rpy"))},
        })
    desc = {"format": "arm_description", "version": "1.0", "name": "g1", "collision_margin": 0.005,
            "chains": {"main": {"mount": {"parent": "world", "xyz": [0.0] * 3, "rpy": [0.0] * 3},
                                "joints": description_joints,
                                "collision": [{"link": "base" if i == 0 else f"link{i}",
                                               "shape": "sphere", "size": [radius]}
                                              for i, radius in enumerate(RADII)],
                                "tool": {"xyz": tool}, "named_poses": POSES}}}
    header = ("# Generated from sim/g1_source.urdf by sim/generate.py; do not edit.\n"
              "# Base frame: the left shoulder-pitch joint frame before its rotation, not the torso frame.\n"
              "# Torso-to-base xyz/rpy and the source hash are recorded in README.md and NOTICE.md.\n")
    arm_text = header + yaml.safe_dump(desc, sort_keys=False)

    model = ET.Element("mujoco", model="g1_29dof_left_arm")
    model.append(ET.Comment("Generated from the pinned Unitree source; fixed upper body, seven active left-arm joints."))
    ET.SubElement(model, "compiler", angle="radian", eulerseq="xyz")
    ET.SubElement(model, "option", timestep="0.002", integrator="implicitfast",
                  gravity=numbers(anchor_rotation.T @ np.array([0.0, 0.0, -9.81])))
    default = ET.SubElement(model, "default")
    ET.SubElement(default, "geom", contype="0", conaffinity="0", rgba="0.72 0.75 0.8 1")
    ET.SubElement(default, "joint", damping="0.1", armature="0.01")
    world = ET.SubElement(model, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 2", dir="0 0 -1")
    quat_xyzw = Rotation.from_matrix(anchor_rotation.T).as_quat()
    torso = ET.SubElement(world, "body", name="fixed_torso",
                          pos=numbers(anchor_rotation.T @ (np.array([0.0, 0.0, 0.14]) - anchor_xyz)),
                          quat=numbers([quat_xyzw[3], *quat_xyzw[:3]]))
    ET.SubElement(torso, "geom", type="box", size="0.07 0.07 0.13", rgba="0.28 0.3 0.34 1")
    parent = world
    for i, (joint, spec) in enumerate(zip(selected, description_joints)):
        link = links[joint.find("child").get("link")]
        body = ET.SubElement(parent, "body", name=link.get("name"),
                             pos=numbers(spec["origin"]["xyz"]), euler=numbers(spec["origin"]["rpy"]))
        inertial(body, link)
        ET.SubElement(body, "joint", name=spec["name"], type="hinge", axis=numbers(spec["axis"]),
                      range=numbers([spec["lower"], spec["upper"]]))
        end = description_joints[i + 1]["origin"]["xyz"] if i + 1 < len(selected) else tool
        ET.SubElement(body, "geom", type="capsule", fromto=numbers([0.0, 0.0, 0.0, *end]),
                      size=str(max(0.012, RADII[i + 1] - 0.006)))
        parent = body
    palm = ET.SubElement(parent, "body", name="left_rubber_hand", pos=numbers(tool))
    inertial(palm, links["left_rubber_hand"])
    ET.SubElement(palm, "geom", type="ellipsoid", size="0.035 0.025 0.015", rgba="0.2 0.2 0.23 1")
    ET.SubElement(parent, "site", name="g1_tcp", pos=numbers(tool), size="0.008", rgba="0.9 0.2 0.1 1")
    actuators = ET.SubElement(model, "actuator")
    for spec in description_joints:
        ET.SubElement(actuators, "position", name=spec["name"] + "_act", joint=spec["name"],
                      kp="400", kv="6", ctrlrange=numbers([spec["lower"], spec["upper"]]),
                      forcerange=numbers([-spec["effort"], spec["effort"]]))
    keyframe = ET.SubElement(model, "keyframe")
    ET.SubElement(keyframe, "key", name="home", qpos=numbers(POSES["home"]), ctrl=numbers(POSES["home"]))
    ET.indent(model, space="  ")
    xml_text = ET.tostring(model, encoding="unicode") + "\n"
    return {HERE.parent / "arms" / "g1.arm.yaml": arm_text, HERE / "g1.xml": xml_text}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    changed = []
    for path, text in outputs().items():
        if args.check:
            if not path.is_file() or path.read_text() != text:
                changed.append(path.name)
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
    if changed:
        print("Regenerate the G1 assets: " + ", ".join(changed))
        return 1
    print("G1 description and MuJoCo model match the pinned source")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
