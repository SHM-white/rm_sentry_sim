#!/usr/bin/env python3
"""
Convert a SolidWorks-exported RoboMaster Sentry URDF to a simulation-ready MuJoCo MJCF.

Features:
  1. Injects <mujoco><compiler balanceinertia="true" discardvisual="false" .../></mujoco>
     so SolidWorks URDF inertia tensors and STL meshes import cleanly.
  2. Converts URDF -> base MJCF via MuJoCo's native compiler + mj_saveLastXML.
  3. Disables gimbal/chassis self-collision (contype="0" conaffinity="0") while
     preserving ground contact on wheel tire geoms.
  4. Adds joint damping/frictionloss, <motor> actuators with hardware torque/current
     limits, virtual IMU sites (head/carrier/chassis), and sensor blocks.
  5. Validates that the resulting MJCF loads and steps in MuJoCo without error.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco


DEFAULT_ACTUATOR_SPECS = [
    ("fl_steer", 0.741, -2.0, 2.0),
    ("fr_steer", 0.741, -2.0, 2.0),
    ("rl_steer", 0.741, -2.0, 2.0),
    ("rr_steer", 0.741, -2.0, 2.0),
    ("fl_drive", 0.300, -20.0, 20.0),
    ("fr_drive", 0.300, -20.0, 20.0),
    ("rl_drive", 0.300, -20.0, 20.0),
    ("rr_drive", 0.300, -20.0, 20.0),
    ("big_yaw", 1.0, -10.0, 10.0),
    ("small_yaw", 0.741, -3.0, 3.0),
    ("pitch", 1.0, -10.0, 10.0),
]

DEFAULT_JOINT_NAME_MAP = {
    "front_left_steer_joint": "fl_steer_joint",
    "front_right_steer_joint": "fr_steer_joint",
    "rear_left_steer_joint": "rl_steer_joint",
    "rear_right_steer_joint": "rr_steer_joint",
    "front_left_wheel_joint": "fl_drive_joint",
    "front_right_wheel_joint": "fr_drive_joint",
    "rear_left_wheel_joint": "rl_drive_joint",
    "rear_right_wheel_joint": "rr_drive_joint",
    "large_yaw_joint": "big_yaw_joint",
}


def _patch_urdf_for_mujoco(urdf_text: str, meshdir: str) -> ET.Element:
    root = ET.fromstring(urdf_text)
    if root.tag != "robot":
        raise ValueError(f"Expected <robot> root tag, got <{root.tag}>")

    mujoco_el = root.find("mujoco")
    if mujoco_el is None:
        mujoco_el = ET.Element("mujoco")
        root.insert(0, mujoco_el)

    compiler_el = mujoco_el.find("compiler")
    if compiler_el is None:
        compiler_el = ET.SubElement(mujoco_el, "compiler")

    compiler_el.set("balanceinertia", "true")
    compiler_el.set("discardvisual", "false")
    compiler_el.set("fusestatic", "false")
    compiler_el.set("strippath", "false")
    if meshdir:
        compiler_el.set("meshdir", os.path.abspath(meshdir))

    return root


def _find_body(worldbody: ET.Element, candidates: list[str]) -> ET.Element | None:
    all_bodies = list(worldbody.iter("body"))
    for pat in candidates:
        rx = re.compile(pat, re.IGNORECASE)
        for body in all_bodies:
            if rx.search(body.get("name", "")):
                return body
    return None


def _ensure_site(body: ET.Element | None, name: str, pos: str, rgba: str) -> bool:
    if body is None:
        return False
    for s in body.findall("site"):
        if s.get("name") == name:
            return True
    ET.SubElement(
        body,
        "site",
        {"name": name, "pos": pos, "size": "0.01", "rgba": rgba},
    )
    return True


def _postprocess_mjcf(
    mjcf_path: Path,
    wheel_pattern: str,
    chassis_body_name: str | None,
    big_yaw_body_name: str | None,
    pitch_body_name: str | None,
    sim_names: bool = False,
    base_z: float = 0.12,
) -> ET.ElementTree:
    tree = ET.parse(mjcf_path)
    root = tree.getroot()

    # Compiler & simulation option
    compiler = root.find("compiler")
    if compiler is None:
        compiler = ET.Element("compiler")
        root.insert(0, compiler)
    compiler.set("angle", "radian")
    compiler.set("autolimits", "true")

    option = root.find("option")
    if option is None:
        option = ET.Element("option")
        root.insert(1, option)
    option.set("timestep", "0.0005")
    option.set("gravity", "0 0 -9.81")
    option.set("integrator", "RK4")

    # Assets: skybox + floor checker material
    asset = root.find("asset")
    if asset is None:
        asset = ET.SubElement(root, "asset")
    if not any(t.get("name") == "skybox_tex" for t in asset.findall("texture")):
        ET.SubElement(
            asset,
            "texture",
            {
                "name": "skybox_tex",
                "type": "skybox",
                "builtin": "gradient",
                "rgb1": "0.12 0.16 0.22",
                "rgb2": "0.04 0.05 0.08",
                "width": "512",
                "height": "512",
            },
        )
    if not any(t.get("name") == "grid_tex" for t in asset.findall("texture")):
        ET.SubElement(
            asset,
            "texture",
            {
                "name": "grid_tex",
                "type": "2d",
                "builtin": "checker",
                "rgb1": "0.22 0.24 0.28",
                "rgb2": "0.16 0.18 0.21",
                "width": "512",
                "height": "512",
            },
        )
    if not any(m.get("name") == "grid_mat" for m in asset.findall("material")):
        ET.SubElement(
            asset,
            "material",
            {"name": "grid_mat", "texture": "grid_tex", "texrepeat": "15 15", "texuniform": "true"},
        )

    worldbody = root.find("worldbody")
    if worldbody is None:
        raise ValueError("Converted MJCF has no <worldbody>")

    # Add light & ground plane if missing
    if worldbody.find("light") is None:
        ET.SubElement(
            worldbody,
            "light",
            {"name": "sun", "pos": "0 0 8", "dir": "0.15 -0.2 -1", "diffuse": "0.9 0.9 0.92"},
        )
    has_plane = any(g.get("type") == "plane" for g in worldbody.findall("geom"))
    if not has_plane:
        ET.SubElement(
            worldbody,
            "geom",
            {
                "name": "floor",
                "type": "plane",
                "pos": "0 0 0",
                "size": "25 25 0.1",
                "material": "grid_mat",
                "contype": "1",
                "conaffinity": "1",
                "condim": "3",
                "friction": "1.15 0.01 0.002",
            },
        )

    # Disable self-collision on all non-wheel body geoms
    wheel_rx = re.compile(wheel_pattern, re.IGNORECASE)
    for body in worldbody.findall("body"):
        body_name = body.get("name", "")
        # Ensure floating base if top-level body has no freejoint yet
        if body.find("freejoint") is None and body.find("joint") is None:
            body.insert(0, ET.Element("freejoint", {"name": f"{body_name}_free"}))
            if body.get("pos") is None:
                body.set("pos", f"0 0 {base_z}")

    for body in worldbody.iter("body"):
        bname = body.get("name", "")
        for geom in body.findall("geom"):
            gname = geom.get("name", "")
            is_visual = geom.get("group") == "1"
            is_wheel = (not is_visual) and bool(wheel_rx.search(bname) or wheel_rx.search(gname))
            if is_wheel:
                geom.set("contype", "1")
                geom.set("conaffinity", "1")
                geom.set("condim", "3")
                geom.set("friction", "1.15 0.01 0.002")
            else:
                geom.set("contype", "0")
                geom.set("conaffinity", "0")

    # Ensure sensible damping & frictionloss on joints
    all_joints: list[ET.Element] = []
    for joint in worldbody.iter("joint"):
        jname = joint.get("name", "")
        if sim_names and jname in DEFAULT_JOINT_NAME_MAP:
            jname = DEFAULT_JOINT_NAME_MAP[jname]
            joint.set("name", jname)
        all_joints.append(joint)
        if joint.get("type") == "free":
            continue
        if joint.get("damping") is None:
            joint.set("damping", "0.02")
        if joint.get("frictionloss") is None:
            joint.set("frictionloss", "0.01")
        if joint.get("armature") is None:
            joint.set("armature", "0.008")
        if "small_yaw" in jname.lower() or "pitch" in jname.lower():
            if joint.get("range") is not None:
                joint.set("limited", "true")

    # Inject virtual IMU & muzzle sites
    chassis_body = (
        _find_body(worldbody, [f"^{re.escape(chassis_body_name)}$"])
        if chassis_body_name
        else _find_body(worldbody, [r"chassis", r"base_link"])
    )
    big_yaw_body = (
        _find_body(worldbody, [f"^{re.escape(big_yaw_body_name)}$"])
        if big_yaw_body_name
        else _find_body(worldbody, [r"big_yaw", r"large_yaw", r"yaw_big", r"carrier"])
    )
    pitch_body = (
        _find_body(worldbody, [f"^{re.escape(pitch_body_name)}$"])
        if pitch_body_name
        else _find_body(worldbody, [r"pitch", r"gun", r"barrel", r"head"])
    )

    has_head_imu = _ensure_site(pitch_body, "imu_site", "0.06 0 0.035", "1 0.2 0.2 0.9")
    _ensure_site(pitch_body, "muzzle_site", "0.30 0 0", "1 0.9 0.1 0.9")
    has_carrier_imu = _ensure_site(big_yaw_body, "carrier_imu_site", "0 0 0.04", "0.2 0.6 1 0.8")
    has_chassis_imu = _ensure_site(chassis_body, "chassis_imu_site", "0 0 0.02", "0.1 0.9 0.2 0.8")

    # Inject <motor> actuators for matched joints
    actuator = root.find("actuator")
    if actuator is None:
        actuator = ET.SubElement(root, "actuator")
    existing_actuators = {a.get("joint") for a in actuator}

    for joint in all_joints:
        jname = joint.get("name", "")
        if not jname or jname in existing_actuators or joint.get("type") == "free":
            continue
        gear, lo, hi = 1.0, -10.0, 10.0
        for key, g, cmin, cmax in DEFAULT_ACTUATOR_SPECS:
            if key in jname.lower():
                gear, lo, hi = g, cmin, cmax
                break
        act_name = f"{jname[:-6] if (sim_names and jname.endswith('_joint')) else jname}_motor"
        ET.SubElement(
            actuator,
            "motor",
            {
                "name": act_name,
                "joint": jname,
                "gear": f"{gear}",
                "ctrllimited": "true",
                "ctrlrange": f"{lo} {hi}",
            },
        )

    # Inject IMU & joint sensors
    sensor = root.find("sensor")
    if sensor is None:
        sensor = ET.SubElement(root, "sensor")
    existing_sensors = {s.get("name") for s in sensor}

    def add_imu_sensors(prefix: str, site_name: str) -> None:
        for stype, tag in [("gyro", "gyro"), ("accel", "accelerometer")]:
            sname = f"{prefix}_{stype}"
            if sname not in existing_sensors:
                ET.SubElement(sensor, tag, {"name": sname, "site": site_name})
        qname = f"{prefix}_quat"
        if qname not in existing_sensors:
            ET.SubElement(sensor, "framequat", {"name": qname, "objtype": "site", "objname": site_name})

    if has_head_imu:
        add_imu_sensors("head_imu", "imu_site")
    if has_carrier_imu:
        add_imu_sensors("carrier_imu", "carrier_imu_site")
    if has_chassis_imu:
        add_imu_sensors("chassis_imu", "chassis_imu_site")

    for joint in all_joints:
        jname = joint.get("name", "")
        if not jname or joint.get("type") == "free":
            continue
        if f"{jname}_pos" not in existing_sensors:
            ET.SubElement(sensor, "jointpos", {"name": f"{jname}_pos", "joint": jname})
        if f"{jname}_vel" not in existing_sensors:
            ET.SubElement(sensor, "jointvel", {"name": f"{jname}_vel", "joint": jname})

    ET.indent(tree, space="  ")
    return tree


def convert_urdf_to_mjcf(
    urdf_path: Path,
    output_path: Path,
    meshdir: str | None = None,
    wheel_pattern: str = r"wheel|tire",
    chassis_body: str | None = None,
    big_yaw_body: str | None = None,
    pitch_body: str | None = None,
    sim_names: bool = False,
    base_z: float = 0.12,
) -> Path:
    urdf_text = urdf_path.read_text(encoding="utf-8")
    resolved_meshdir = meshdir if meshdir is not None else str(urdf_path.parent)
    patched_root = _patch_urdf_for_mujoco(urdf_text, resolved_meshdir)
    patched_urdf_str = ET.tostring(patched_root, encoding="unicode")

    # Compile URDF via MuJoCo and export intermediate MJCF
    model = mujoco.MjModel.from_xml_string(patched_urdf_str)
    with tempfile.TemporaryDirectory() as tmpdir:
        raw_mjcf = Path(tmpdir) / "raw_converted.xml"
        mujoco.mj_saveLastXML(str(raw_mjcf), model)
        tree = _postprocess_mjcf(
            raw_mjcf,
            wheel_pattern=wheel_pattern,
            chassis_body_name=chassis_body,
            big_yaw_body_name=big_yaw_body,
            pitch_body_name=pitch_body,
            sim_names=sim_names,
            base_z=base_z,
        )

    output_path.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output_path, encoding="utf-8", xml_declaration=False)

    # Validate final MJCF loads and steps cleanly
    final_model = mujoco.MjModel.from_xml_path(str(output_path))
    final_data = mujoco.MjData(final_model)
    mujoco.mj_step(final_model, final_data)
    return output_path


def main() -> int:
    parser = argparse.ArgumentParser(description="Convert SolidWorks URDF to MuJoCo MJCF for RM Sentry.")
    parser.add_argument("--urdf", required=True, type=Path, help="Input URDF file path.")
    parser.add_argument("--output", required=True, type=Path, help="Output MJCF XML file path.")
    parser.add_argument("--meshdir", default=None, help="Directory containing STL/OBJ meshes.")
    parser.add_argument("--wheel-pattern", default=r"wheel|tire", help="Regex matching wheel body/geom names.")
    parser.add_argument("--chassis-body", default=None, help="Override chassis body name.")
    parser.add_argument("--big-yaw-body", default=None, help="Override big-yaw body name.")
    parser.add_argument("--pitch-body", default=None, help="Override pitch body name.")
    parser.add_argument(
        "--sim-names",
        action="store_true",
        help="Map SolidWorks joint/actuator names to simulator-expected names (fl_steer_joint, fl_steer_motor, etc.).",
    )
    parser.add_argument("--base-z", type=float, default=0.12, help="Initial Z height for auto-added freejoint base.")
    args = parser.parse_args()

    out = convert_urdf_to_mjcf(
        urdf_path=args.urdf,
        output_path=args.output,
        meshdir=args.meshdir,
        wheel_pattern=args.wheel_pattern,
        chassis_body=args.chassis_body,
        big_yaw_body=args.big_yaw_body,
        pitch_body=args.pitch_body,
        sim_names=args.sim_names,
        base_z=args.base_z,
    )
    print(f"[urdf_to_mjcf] Successfully converted and validated: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
