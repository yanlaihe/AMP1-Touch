#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Human-only archive cameras; never registered with RoboDojo observations/video."""
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


RESOLUTION = (1280, 960)
FOCAL_LENGTH = 35.
HORIZONTAL_APERTURE = 2 * FOCAL_LENGTH * np.tan(np.deg2rad(27.5))
VERTICAL_APERTURE = HORIZONTAL_APERTURE * RESOLUTION[1] / RESOLUTION[0]
CLIPPING = (.001, 100.)
# Read-only audit: RoboDojo 0.2.0-9a339c4d5fc10282 source/env_cfg/
# robot/dual_x5.yml puts the left/right bases at (+/-0.3, -0.45, 0.765),
# with LEFT at -X; camera/camera_config.yml puts the head at [0,-0.41,1.308].
# Thus +Y looks across the workspace toward the robot, and -X is its left-hand
# side. These are WORLD offsets, independent of task object orientations.
OFFSETS = {"obs_front": (0., .6, .35), "obs_left": (-.6, 0., .35)}


def workspace_center(objects, base_positions=()):
    """Mean of world bbox centers; empty scene: ahead of the dual-arm base midpoint."""
    centers = []
    for obj in objects.values():
        pose = np.asarray(obj["pose"])
        vertices = np.asarray(obj["bbox_local"]) @ pose[:3, :3].T + pose[:3, 3]
        centers.append((vertices.min(0) + vertices.max(0)) / 2)
    if centers:
        return np.mean(centers, axis=0)
    bases = np.asarray(base_positions, dtype=float)
    if bases.shape != (2, 3):
        raise ValueError("empty workspace requires two arm base positions")
    # The dual_x5 base plane is at tabletop height; look 5 cm above it.
    return bases.mean(axis=0) + [0., .35, .05]


def camera_pose(center, offset, target_height=0.):
    eye = np.asarray(center) + offset
    target = np.asarray(center) + [0., 0., target_height]
    forward = target - eye
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0., 0., 1.])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    # USD cameras look along local -Z, with +Y up; Isaac uses wxyz.
    xyzw = Rotation.from_matrix(np.column_stack((right, up, -forward))).as_quat()
    return eye, target, xyzw[[3, 0, 1, 2]]


def create_camera(stage, name, horizontal_fov_deg=55.):
    from isaacsim.sensors.camera import Camera
    from pxr import Gf, UsdGeom

    path = "/World/AmpObservers/" + name
    prim = UsdGeom.Camera.Define(stage, path)
    prim.CreateClippingRangeAttr(Gf.Vec2f(*CLIPPING))
    cam = Camera(prim_path=path, resolution=RESOLUTION)
    cam.initialize()
    cam.set_projection_mode("perspective")
    cam.set_focal_length(FOCAL_LENGTH)
    aperture = 2 * FOCAL_LENGTH * np.tan(np.deg2rad(horizontal_fov_deg / 2))
    cam.set_horizontal_aperture(aperture)
    cam.set_vertical_aperture(aperture * RESOLUTION[1] / RESOLUTION[0])
    return cam


class ObserverCameras:
    offsets = OFFSETS
    target_height = 0.
    horizontal_fov_deg = 55.
    center_key = "workspace_center_world_m"

    def __init__(self, env, stage, out, center, camera_factory=None):
        self.env = env
        self.out = Path(out) / "observers"
        self.out.mkdir(parents=True, exist_ok=True)
        factory = camera_factory or (lambda stage, name: create_camera(stage, name, self.horizontal_fov_deg))
        self.cameras = {name: factory(stage, name) for name in self.offsets}
        self.center = None
        self.metadata = {}
        self.retarget(center)

    def retarget(self, center):
        center = np.asarray(center, dtype=float)
        if self.center is not None and np.array_equal(center, self.center):
            return
        self.center = center.copy()
        aperture = 2 * FOCAL_LENGTH * np.tan(np.deg2rad(self.horizontal_fov_deg / 2))
        vertical = aperture * RESOLUTION[1] / RESOLUTION[0]
        fx = RESOLUTION[0] * FOCAL_LENGTH / aperture
        fy = RESOLUTION[1] * FOCAL_LENGTH / vertical
        for name, cam in self.cameras.items():
            eye, target, quat = camera_pose(center, self.offsets[name], self.target_height)
            cam.set_world_pose(position=eye, orientation=quat, camera_axes="usd")
            self.metadata[name] = {
                "prim_path": "/World/AmpObservers/" + name,
                "position_world_m": eye.tolist(), "target_world_m": target.tolist(),
                "orientation_wxyz": quat.tolist(), "camera_axes": "usd",
                self.center_key: center.tolist(), "resolution": list(RESOLUTION),
                "projection": "perspective", "horizontal_fov_deg": self.horizontal_fov_deg,
                "focal_length": FOCAL_LENGTH, "horizontal_aperture": float(aperture),
                "vertical_aperture": float(vertical), "clipping_range_m": list(CLIPPING),
                "intrinsics_px": [[float(fx), 0., RESOLUTION[0] / 2],
                                  [0., float(fy), RESOLUTION[1] / 2], [0., 0., 1.]],
            }

    def capture(self, label, extension="jpg"):
        from PIL import Image

        # Render only: no get_obs(), physics steps, or RoboDojo video writes.
        for _ in range(4):
            self.env.render()
        files = {}
        for name, cam in self.cameras.items():
            rgba = cam.get_rgba()
            if rgba is None or np.asarray(rgba).size == 0:
                raise RuntimeError("empty observer camera: " + name)
            dest = self.out / f"{label}-{name}.{extension}"
            image = Image.fromarray(np.asarray(rgba, dtype=np.uint8)[:, :, :3])
            image.save(dest, **({"quality": 85} if extension == "jpg" else {}))
            files[name] = "observers/" + dest.name
        return files

    def archive_control(self, control_step, center):
        self.retarget(center)
        return self.capture(f"{control_step:05d}")
