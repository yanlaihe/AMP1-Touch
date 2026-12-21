#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Optional RoboDojo contact sampling at the native sim_step boundary."""

from __future__ import annotations

from collections import deque
from dataclasses import replace
import json
from pathlib import Path

import numpy as np

from amp.link.wire import jsonable
from amp.tactile.config import TactileConfig
from amp.tactile.recorder import Recorder
from amp.tactile.sampling import frames_from_samples

PADS = tuple(f"{side}_hand.{link}" for side in ("left", "right") for link in ("link7", "link8"))


class TactileRecorder:
    """Subscribe after reset, before the first observation; retain full samples only if archived."""

    def __init__(self, env, archive=None):
        import carb.settings
        import omni.usd
        from omni.physx import get_physx_interface, get_physx_simulation_interface
        from pxr import UsdGeom, PhysxSchema, PhysicsSchemaTools

        self.env, self.dt = env, float(env.dt)
        if env.num_envs != 1 or not np.isclose(self.dt, .004) or env.sim.cfg.decimation != 1:
            raise ValueError("tactile requires one environment, 250 Hz, sim decimation=1")
        self.stage = omni.usd.get_context().get_stage()
        self.physics = get_physx_interface()
        self.simulation = get_physx_simulation_interface()
        self.decode = PhysicsSchemaTools.intToSdfPath
        self.pads = {}
        for i, side in enumerate(("left", "right")):
            for link in ("link7", "link8"):
                body = f"/World/envs/env_0/robot{i}/{link}"
                path = body + "/InsertTubePad"
                prim = self.stage.GetPrimAtPath(path)
                if not prim.IsValid():
                    raise ValueError(f"tactile pad asset missing: {path}")
                self.pads[f"{side}_hand.{link}"] = {"body": body, "path": path,
                    "local": np.asarray(UsdGeom.Xformable(prim).GetLocalTransformation()).T}
                PhysxSchema.PhysxContactReportAPI.Apply(self.stage.GetPrimAtPath(body)).CreateThresholdAttr(0.)
        config = replace(TactileConfig(), pads=PADS, wrist_pads=PADS[:2])
        self.recorder = Recorder(config)
        self.archive = Path(archive) if archive else None
        self.log = None
        if self.archive:
            self.archive.mkdir(parents=True, exist_ok=True)
            self.log = (self.archive / "physics-contacts.jsonl").open("x")
        else:
            self.recorder.samples = deque(maxlen=10)
        self.steps, self.control, self.closed = 0, 0, False
        self.pending, self.error = [], None
        self.contact_report_received = False
        carb.settings.get_settings().set_bool("/physics/disableContactProcessing", False)
        # The immediate API returns this step's report even when nothing touches (empty arrays),
        # so "no contact" stays distinct from "no report". The event callback fires only on contact.
        self.subscriptions = []
        self.original_sim_step = env.sim_step
        self.sim_step_override = env.__dict__.get("sim_step")
        env.sim_step = self.recorded_sim_step

    def matrix(self, path):
        from scipy.spatial.transform import Rotation

        info = self.physics.get_rigidbody_transformation(str(path))
        if not info or not info["ret_val"]:
            raise ValueError(f"missing live rigid-body transform: {path}")
        T = np.eye(4)
        T[:3, :3] = Rotation.from_quat(info["rotation"]).as_matrix()
        T[:3, 3] = info["position"]
        return T

    def on_contact(self, headers, data, friction):
        self.contact_report_received = True
        try:
            for h in headers:
                shapes = [str(self.decode(h.collider0)), str(self.decode(h.collider1))]
                if not any(p["path"] in shapes for p in self.pads.values()):
                    continue
                points = [{"position": list(data[j].position), "normal": list(data[j].normal),
                           "impulse": list(data[j].impulse), "separation": float(data[j].separation)}
                          for j in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)]
                anchors = [{"impulse": list(friction[j].impulse),
                            "position": list(friction[j].position) if hasattr(friction[j], "position") else None}
                           for j in range(h.friction_anchors_offset, h.friction_anchors_offset + h.num_friction_anchors_data)]
                self.pending.append({"actors": [str(self.decode(h.actor0)), str(self.decode(h.actor1))],
                                     "shapes": shapes, "points": points, "friction_anchors": anchors})
        except Exception as exc:
            self.error = "contact_callback_" + type(exc).__name__

    def recorded_sim_step(self, *args, **kwargs):
        self.pending.clear()
        self.contact_report_received = False
        self.error = None
        result = self.original_sim_step(*args, **kwargs)
        try:
            headers, data, friction = self.simulation.get_full_contact_report()
        except Exception as exc:
            self.error = "contact_report_" + type(exc).__name__
        else:
            self.on_contact(headers, data, friction)
        self.steps += 1
        from amp.robots.robodojo.embodiment import T_EE_TCP

        tcp = {f"{side}_hand": self.matrix(f"/World/envs/env_0/robot{i}/link6") @
               np.asarray(T_EE_TCP).reshape(4, 4) for i, side in enumerate(("left", "right"))}
        row = {"step": self.steps, "time_s": self.steps * self.dt, "dt": self.dt,
               "phase": "episode", "control_step": self.control,
               "contacts": list(self.pending) + ([{"error": self.error}] if self.error else []),
               "contact_report_enabled": True, "contact_report_received": self.contact_report_received,
               "pad_frames": {k: self.matrix(p["body"]) @ p["local"] for k, p in self.pads.items()},
               "pad_shapes": {k: p["path"] for k, p in self.pads.items()},
               "tcp_frames": tcp, "tcp_frame": tcp["left_hand"], "tcp_source": "amp_left_link6_tcp",
               "fingertip_recorded": True}
        if self.log:
            self.log.write(json.dumps(jsonable(row), allow_nan=False) + "\n")
            self.log.flush()
        self.recorder.append(row)
        return result

    def observe(self, obs):
        return {**obs, "tactile": frames_from_samples(list(self.recorder.samples), PADS, self.steps * self.dt)}

    def action(self, action):
        before = self.steps
        self.control += 1
        self.env.take_action(action)
        if self.steps - before != 10:
            raise RuntimeError("take_action did not produce exactly 10 tactile physics samples")

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self.sim_step_override is None:
            del self.env.sim_step
        else:
            self.env.sim_step = self.sim_step_override
        self.subscriptions.clear()
        if self.log:
            self.log.close()
        if self.archive and self.recorder.samples:
            self.recorder.write(self.archive)
