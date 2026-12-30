"""Build the competition scene and derive calibration from the compiled model."""

from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
TEMPLATE = Path("/home/shm-white/RM2026-AutoAim/configs/sentry.yaml")
BALL_POOL_SIZE = 24
BALL_PARK_POS = (0.0, 0.0, -10.0)
CORNERS = np.array([[0, 0.0675, 0.028], [0, -0.0675, 0.028],
                    [0, -0.0675, -0.028], [0, 0.0675, -0.028]])
LED_COLORS = {
    "red": ("1.0 0.10 0.08 1.0", "1.0 0.65 0.60 1.0"),
    "blue": ("0.08 0.25 1.0 1.0", "0.60 0.78 1.0 1.0"),
}


def generate_panel_texture(path, digit="3", color="red") -> Path:
    """Draw the sticker. The two colored bars are separate emissive geometry."""
    from PIL import Image, ImageDraw

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    image = Image.new("RGB", (256, 256), (18, 20, 24))
    draw = ImageDraw.Draw(image)
    white = (245, 245, 245)
    if str(digit) == "3":
        draw.polygon([
            (74, 49), (164, 49), (181, 66), (181, 113), (167, 127),
            (181, 141), (181, 189), (164, 206), (74, 206), (74, 179),
            (148, 179), (152, 175), (152, 145), (148, 141), (96, 141),
            (96, 114), (148, 114), (152, 110), (152, 80), (148, 76), (74, 76),
        ], fill=white)
    else:
        segments = [(74, 49, 181, 75), (155, 49, 181, 128), (155, 128, 181, 206),
                    (74, 180, 181, 206), (74, 128, 100, 206), (74, 49, 100, 128),
                    (74, 114, 181, 141)]
        for i in ("012345", "12", "01643", "01236", "5612", "05623",
                  "056432", "012", "0123456", "015623")[int(digit)]:
            draw.rectangle(segments[int(i)], fill=white)
    image.save(path, format="PNG")
    return path


def _element(parent, tag):
    node = parent.find(tag)
    return ET.SubElement(parent, tag) if node is None else node


def _geom(body, pos, size=None, kind="box", **attrs):
    if size is not None:
        attrs["size"] = size
    ET.SubElement(body, "geom", type=kind, pos=pos, contype="0", conaffinity="0", **attrs)


def _add_assets(asset, color, texture):
    outer, core = LED_COLORS[color]
    ET.SubElement(asset, "texture", name="panel_tex", type="2d", file=str(texture.resolve()))
    ET.SubElement(asset, "material", name="panel_face_mat", texture="panel_tex",
                  specular="0.05", shininess="0.05", emission="0.6", rgba="1 1 1 1")
    ET.SubElement(asset, "material", name="target_body_mat", rgba="0.10 0.11 0.13 1",
                  specular="0", shininess="0")
    ET.SubElement(asset, "material", name="ball_mat", rgba="0.82 0.96 0.22 1",
                  emission="0.22", specular="0.35", shininess="0.4")
    for name, rgba in (("led_outer_mat", outer), ("led_core_mat", core)):
        ET.SubElement(asset, "material", name=name, rgba=rgba,
                      emission="1.0", specular="0", shininess="0")

    # A purely planar mesh has a degenerate convex hull in MuJoCo. Close the
    # front quad with a thin back. Front vertices run BL, BR, TR, TL from -X.
    ET.SubElement(
        asset, "mesh", name="panel_quad",
        vertex="0 .054 -.058  0 -.054 -.058  0 -.054 .058  0 .054 .058 "
               ".002 .054 -.058  .002 -.054 -.058  .002 -.054 .058  .002 .054 .058",
        texcoord="0 1  1 1  1 0  0 0  0 1  1 1  1 0  0 0",
        face="0 1 2  0 2 3  4 6 5  4 7 6  0 4 5  0 5 1  1 5 6  1 6 2 "
             "2 6 7  2 7 3  3 7 4  3 4 0",
    )


def _add_panel(car, k, radius, height):
    phi = k * math.pi / 2
    # Rz(phi + pi) @ Ry(15 degrees), scalar-first quaternion.
    a, b = (phi + math.pi) / 2, math.radians(15) / 2
    c, s = math.cos(a), math.sin(a)
    quat = (c * math.cos(b), -s * math.sin(b), c * math.sin(b), s * math.cos(b))
    panel = ET.SubElement(car, "body", name=f"target_panel_{k}",
                          pos=f"{radius * math.cos(phi)} {radius * math.sin(phi)} {height}",
                          quat=" ".join(map(str, quat)))
    _geom(panel, "0.006 0 0", "0.006 0.070 0.0625", name=f"panel_{k}", rgba="0.07 0.08 0.09 1")
    _geom(panel, "-0.0015 0 0", kind="mesh", mesh="panel_quad", material="panel_face_mat")
    for y in (0.0675, -0.0675):
        _geom(panel, f"-0.002 {y} 0", "0.004 0.0055 0.028", material="led_outer_mat")
        _geom(panel, f"-0.0045 {y} 0", "0.002 0.0030 0.027", material="led_core_mat")


def build_target_scene_xml(base_xml=ROOT / "models/sentry_lite.xml", output_path=None, *,
                           width=1440, height=1080, dist=3.2, base_z=0.0, color="red",
                           digit="3", r1=0.26, r2=0.24, dz=0.0, panel_z=0.28,
                           include_target=True) -> tuple[Path, dict]:
    """Compose a separate model. Camera-only runs need no target assets."""
    output = Path(output_path or ROOT / "build_fw/sentry_lite_target.xml")
    if output.resolve() == Path(base_xml).resolve():
        raise ValueError("The composed XML needs its own output path")
    tree = ET.parse(base_xml)
    root = tree.getroot()
    visual = _element(root, "visual")
    _element(visual, "global").attrib.update(offwidth=str(width), offheight=str(height))
    pitch = root.find(".//body[@name='pitch_link']")
    camera = pitch.find("camera[@name='head_camera']")
    if camera is None:
        camera = ET.SubElement(pitch, "camera", name="head_camera")
    camera.attrib.update(pos="0.165 0.0 0.035", quat="-0.5 -0.5 0.5 0.5", fovy="34.698612")

    info = dict(width=width, height=height, camera_name="head_camera")
    if include_target:
        # Emission adds to reflected light. Limit direct lighting so the colored
        # cores keep their channel contrast and the white decal remains bright.
        _element(visual, "headlight").attrib.update(ambient="0.35 0.35 0.38", diffuse="0 0 0")
        sun = root.find("worldbody/light[@name='sun']")
        if sun is not None:
            sun.attrib.update(diffuse="0.10 0.10 0.10", specular="0 0 0", castshadow="false")
        texture = generate_panel_texture(ROOT / "assets" / f"panel_{color}_{digit}.png", digit, color)
        _add_assets(_element(root, "asset"), color, texture)
        world = root.find("worldbody")
        _geom(world, f"{dist + 2.0} 0 1.5", "0.05 6 1.5", rgba="0.09 0.10 0.12 1")
        car = ET.SubElement(world, "body", name="target_car", mocap="true", pos=f"{dist} 0 {base_z}")
        _geom(car, "0 0 0.14", "0.20 0.20 0.09", material="target_body_mat")
        for x in (-0.145, 0.145):
            for y in (-0.195, 0.195):
                _geom(car, f"{x} {y} 0.065", "0.065 0.025", kind="cylinder",
                      quat="0.707107 0.707107 0 0", rgba="0.055 0.06 0.07 1")
        _geom(car, "0 0 0.31", "0.11 0.11 0.08", rgba="0.12 0.13 0.15 1")
        for k in range(4):
            _add_panel(car, k, r2 if k % 2 else r1, panel_z + (dz if k % 2 else 0))
        park_pos = " ".join(f"{v:g}" for v in BALL_PARK_POS)
        for i in range(BALL_POOL_SIZE):
            ball = ET.SubElement(world, "body", name=f"ball_{i}", mocap="true", pos=park_pos)
            _geom(ball, "0 0 0", "0.0085", kind="sphere", material="ball_mat")
        info.update(dist=dist, base_z=base_z, r1=r1, r2=r2, dz=dz, panel_z=panel_z,
                    color=color, texture_path=texture, ball_pool_size=BALL_POOL_SIZE)
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree)
    tree.write(output, encoding="utf-8")
    return output, info


def get_ball_mocap_ids(model) -> list[int]:
    ids = []
    for i in range(BALL_POOL_SIZE):
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"ball_{i}")
        if bid >= 0 and model.body_mocapid[bid] >= 0:
            ids.append(int(model.body_mocapid[bid]))
    return ids


class TargetCarController:
    def __init__(self, model, mode="spin", dist=None, base_z=None, omega=4.0,
                 strafe_amp=0.6, strafe_hz=0.25, *, radial_amp=0.45, radial_hz=0.17):
        if mode not in ("static", "spin", "strafe", "complex", "strafe_spin", "complex_spin"):
            raise ValueError(f"Unknown target mode {mode}")
        car = model.body("target_car")
        self.mocap_id = int(model.body_mocapid[car.id])
        self.dist = float(car.pos[0]) if dist is None else dist
        self.base_z = float(car.pos[2]) if base_z is None else base_z
        self.mode, self.omega = mode, omega
        self.strafe_amp, self.strafe_hz = strafe_amp, strafe_hz
        self.radial_amp, self.radial_hz = radial_amp, radial_hz
        self.panel_ids = [model.body(f"target_panel_{k}").id for k in range(4)]

    def step(self, data, sim_time_s):
        x, y = self.dist, 0.0
        if self.mode in ("strafe", "strafe_spin", "complex", "complex_spin"):
            phase = math.tau * self.strafe_hz * sim_time_s
            y = self.strafe_amp * math.sin(phase)
            if self.mode in ("complex", "complex_spin"):
                x += self.radial_amp * math.sin(math.tau * self.radial_hz * sim_time_s)
                y += 0.25 * self.strafe_amp * math.sin(2.1 * phase + 0.7)
        yaw = self.omega * sim_time_s if self.mode.endswith("spin") else 0.0
        data.mocap_pos[self.mocap_id] = (x, y, self.base_z)
        data.mocap_quat[self.mocap_id] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))

    def get_panel_world_poses(self, data, include_corners: bool = False) -> list[dict]:
        """Read body transforms after mj_step or mj_forward."""
        poses = []
        for k, bid in enumerate(self.panel_ids):
            center = data.xpos[bid].copy()
            rotation = data.xmat[bid].reshape(3, 3).copy()
            pose = dict(panel_id=k, center_world=center, R_panel2world=rotation,
                        half_extents_lightbar=(0.015, 0.0675, 0.028),
                        half_extents_plate=(0.015, 0.070, 0.0625))
            if include_corners:
                pose["corners_world"] = center + CORNERS @ rotation.T
            poses.append(pose)
        return poses


def compute_sim_camera_calibration(model, data, camera_name="head_camera",
                                   width=1440, height=1080) -> dict:
    # Never reset or forward the caller's live HIL state.
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    cam = model.camera(camera_name).id
    fovy = float(model.cam_fovy[cam])
    f = (height / 2) / math.tan(math.radians(fovy) / 2)
    cv_to_world = data.cam_xmat[cam].reshape(3, 3) @ np.diag([1., -1., -1.])
    world_to_imu = data.site_xmat[model.site("imu_site").id].reshape(3, 3).T
    pivot = data.xpos[model.body("pitch_link").id]
    muzzle_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "muzzle_site")
    t_muzzle2gimbal = (
        (world_to_imu @ (data.site_xpos[muzzle_id] - pivot)).tolist()
        if muzzle_id >= 0 else [0.0, 0.0, 0.0]
    )
    return dict(
        width=width, height=height, fovy_deg=fovy,
        camera_matrix=[f, 0., (width - 1) / 2, 0., f, (height - 1) / 2, 0., 0., 1.],
        distort_coeffs=[0.] * 5, R_gimbal2imubody=[1, 0, 0, 0, 1, 0, 0, 0, 1],
        R_camera2gimbal=(world_to_imu @ cv_to_world).ravel().tolist(),
        t_camera2gimbal=(world_to_imu @ (data.cam_xpos[cam] - pivot)).tolist(),
        t_muzzle2gimbal=t_muzzle2gimbal,
    )


def write_autoaim_sim_config(calib, output_path, *, template_path=TEMPLATE, enemy_color="red",
                             socket_path="/tmp/rm_sentry_cam.sock", com_port="/tmp/rm_sentry_mpc",
                             bullet_speed=15.0, yolo_name="yolov5", model_path="assets/yolov5.xml",
                             device="CPU"):
    import yaml

    output = Path(output_path)
    if output.resolve() == Path(template_path).resolve():
        raise ValueError("The calibration template is read-only")
    config = yaml.safe_load(Path(template_path).read_text(encoding="utf-8"))
    config.update(enemy_color=enemy_color, yolo_name=yolo_name, device=device,
                  min_confidence=0.45, use_traditional=True, threshold=120, auto_fire=True,
                  yaw_offset=0.0, pitch_offset=0.0,
                  high_speed_delay_time=0.050, low_speed_delay_time=0.050,
                  camera_name="sim_socket",
                  sim_camera_socket=str(socket_path), com_port=str(com_port),
                  gimbal_rx_delay_ms=9.0,
                  default_bullet_speed=bullet_speed, fire_thresh=0.012,
                  actual_aim_tol_rad=0.045,
                  max_yaw_acc=60, max_pitch_acc=20, score_threshold=0.5)
    config[f"{yolo_name}_model_path"] = str(model_path)
    if yolo_name == "yolov8":
        config["class_num"] = 2
    # hw_bridge reserves local UDP 15000..15031 for Zephyr HIL; move OmniScope control off 15000.
    rl = config.get("remote_logger")
    if isinstance(rl, dict):
        rl["control_port"] = 15100
    for key in ("camera_matrix", "distort_coeffs", "R_gimbal2imubody",
                "R_camera2gimbal", "t_camera2gimbal", "t_muzzle2gimbal"):
        if key in calib:
            config[key] = calib[key]
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(yaml.safe_dump(config, sort_keys=False, default_flow_style=None,
                                     width=200, allow_unicode=True), encoding="utf-8")


class TrackingStats:
    """Ground-truth centering at capture time, independent of detector output."""

    def __init__(self, model, width, height):
        self.cam = model.camera("head_camera").id
        self.width, self.height = width, height
        self.focal = height / (2 * math.tan(math.radians(model.cam_fovy[self.cam]) / 2))
        self.samples = self.in_frame = 0
        self.error_sum = 0.0

    def observe(self, data, panels):
        self.samples += 1
        world_to_gl = data.cam_xmat[self.cam].reshape(3, 3).T
        closest = math.inf
        for panel in panels:
            offset = panel["center_world"] - data.cam_xpos[self.cam]
            if offset @ panel["R_panel2world"][:, 0] <= 0:
                continue
            x, y, z = world_to_gl @ offset
            if z >= 0:
                continue
            dx, dy = -self.focal * x / z, -self.focal * y / z
            if abs(dx) < self.width / 2 and abs(dy) < self.height / 2:
                closest = min(closest, math.hypot(dx, dy))
        if math.isfinite(closest):
            self.in_frame += 1
            self.error_sum += closest

    def summary(self):
        return dict(frames=self.samples, panel_center_in_frame=self.in_frame,
                    in_frame_rate=self.in_frame / self.samples if self.samples else 0.,
                    mean_center_error_px=self.error_sum / self.in_frame if self.in_frame else None)
