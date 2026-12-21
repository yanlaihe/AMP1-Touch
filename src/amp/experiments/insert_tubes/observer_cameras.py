#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Original rack-focused observer geometry for insert_tubes."""
import numpy as np

from amp.experiments.robodojo.observer_cameras import (
    ObserverCameras as WorkspaceCameras, RESOLUTION, FOCAL_LENGTH, CLIPPING,
    camera_pose as workspace_camera_pose, create_camera as workspace_camera,
)

OFFSETS = {"obs_front": (0., .35, .12), "obs_left": (-.35, 0., .12)}
HORIZONTAL_APERTURE = 2 * FOCAL_LENGTH * np.tan(np.deg2rad(20.))
VERTICAL_APERTURE = HORIZONTAL_APERTURE * RESOLUTION[1] / RESOLUTION[0]


def rack_center(rack_pose, bbox_local):
    vertices = np.asarray(bbox_local) @ np.asarray(rack_pose)[:3, :3].T + np.asarray(rack_pose)[:3, 3]
    lo, hi = vertices.min(0), vertices.max(0)
    return np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2]])


def camera_pose(center, offset):
    return workspace_camera_pose(center, offset, target_height=.03)


def create_camera(stage, name):
    return workspace_camera(stage, name, horizontal_fov_deg=40.)


class ObserverCameras(WorkspaceCameras):
    offsets = OFFSETS
    target_height = .03
    horizontal_fov_deg = 40.
    center_key = "rack_top_center_world_m"
