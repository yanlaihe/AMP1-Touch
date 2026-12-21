#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Opt-in full-task truth and image recording; official reset, instruction and scoring stay native."""

import json
import os
from pathlib import Path

import numpy as np

from amp.link.wire import jsonable
from .observer_cameras import ObserverCameras, workspace_center


def array(value):
    return value.detach().cpu().numpy() if hasattr(value, "detach") else np.asarray(value)


def write_json(path, value):
    Path(path).write_text(json.dumps(jsonable(value), indent=2, allow_nan=False) + "\n")


class EpisodeRecorder:
    camera_class = ObserverCameras

    def __init__(self, env, tactile=None):
        import omni.usd

        self.env, self.tactile = env, tactile
        self.out = Path(os.environ["AMP_INSERT_ARCHIVE"]).resolve()
        save = Path(env.save_dir).resolve()
        if self.out == save or save in self.out.parents or self.out in save.parents:
            raise ValueError("archive and RoboDojo save_dir must be disjoint")
        self.out.mkdir(parents=True, exist_ok=True)
        self.control, self.last_recorded, self.last_action = 0, -1, None
        self.controls = (self.out / "control-steps.jsonl").open("x")
        try:
            lm = env.scene_manager.layout_manager
            # Include every instance type, including Dynamic (omitted by upstream prefix lookup).
            labels = dict.fromkeys(record["label"]
                for group in lm.object_records_by_type.values()
                for record in group.layout_records_by_env[0] if record.get("label") is not None)
            self.objects = {label: lm.get_scene_object(0, lm.get_instance_name(0, label))
                            for label in labels}
            if any(obj is None for obj in self.objects.values()):
                raise ValueError("missing labeled scene object")
            objects = self.object_states()
            center = self.camera_center(objects)
            self.observers = self.camera_class(env, omni.usd.get_context().get_stage(), self.out, center)
            write_json(self.out / "episode.json", {"task": env.task_name, "official_reset": True,
                "observer_cameras": self.observers.metadata, "initial_objects": objects,
                **self.task_metadata()})
        except BaseException:
            self.controls.close()
            raise

    def camera_center(self, objects):
        bases = [] if objects else [array(robot.entity_origin_pose).reshape(-1)[:3]
                                   for robot in self.env.robot_manager.robot_list]
        return workspace_center(objects, bases)

    def task_metadata(self):
        return {}

    def task_fields(self, objects):
        return {}

    def object_states(self):
        from scipy.spatial.transform import Rotation

        lm = self.env.scene_manager.layout_manager
        result = {}
        for label, obj in self.objects.items():
            pos, quat = (array(v).reshape(-1) for v in obj.get_world_pose())
            T = np.eye(4)
            T[:3, :3] = Rotation.from_quat(quat[[1, 2, 3, 0]]).as_matrix()
            T[:3, 3] = pos
            result[label] = {"prim_path": str(obj.prim_path), "pose": T, "bbox_local": array(lm.get_instance_bbox_vertices(
                lm.get_instance_name(0, label), 0))}
        return result

    def before_action(self, action):
        self.control += 1
        self.last_action = jsonable(action)

    def observe(self, obs):
        from PIL import Image

        if self.control == self.last_recorded:
            return
        objects = self.object_states()
        images = self.out / "cameras"
        images.mkdir(exist_ok=True)
        paths = {}
        for name, cam in obs["vision"].items():
            dest = images / f"{self.control:05d}-{name}.jpg"
            Image.fromarray(np.asarray(cam["color"], dtype=np.uint8)).save(dest, quality=85)
            paths[name] = str(dest.relative_to(self.out))
        center = self.camera_center(objects)
        observers = self.observers.archive_control(self.control, center)
        row = {"control_step": self.control, "time_s": self.control * .04,
               "physics_first": (self.control - 1) * 10 + 1 if self.control else 0,
               "physics_last": self.tactile.steps if self.tactile else None,
               "action": self.last_action, "state": obs["state"], "instruction": obs.get("instruction"),
               "cameras": paths, "observer_cameras": observers,
               "gt_objects": objects, **self.task_fields(objects)}
        self.controls.write(json.dumps(jsonable(row), allow_nan=False) + "\n")
        self.controls.flush()
        self.last_recorded = self.control

    def close(self):
        self.controls.close()
