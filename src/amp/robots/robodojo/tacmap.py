"""Sharpa W01 control-frame maps and task-filtered native-rate fingertip contacts."""

from __future__ import annotations

import importlib
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from amp.contracts.tactile import parse_frame
from amp.robots.robodojo.frames import root_pose
from amp.robots.robodojo.sharpa_w01 import (
    T_EE_TCP, robodojo_dual_x5_sharpa, robodojo_franka_sharpa, robodojo_franka_sharpa_right,
)


def matrix(pose):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(np.roll(pose[3:], -1)).as_matrix()
    T[:3, 3] = pose[:3]
    return T


def pack_pad(spec, code, depth, pose, tcp, samples, last_step, dt, *, in_root=False, taxel_status=None, resolved=True):
    """Use exactly the contact samples since the preceding control boundary (zero at reset).
    pose and tcp share simulator coordinates, or robot-root coordinates when in_root is True."""
    n = len(samples)
    steps = np.arange(last_step - n + 1, last_step + 1, dtype=np.int64)
    arrays = dict(tacmap=code, depth=depth, pose=np.asarray(pose if in_root else np.concatenate(root_pose(pose)), np.float32),
                  sample_steps=steps, sample_dt_s=np.full(n, dt, np.float32),
                  t_rel_s=((steps - last_step) * dt).astype(np.float32))
    for i, name in enumerate(("force", "contact_pos", "in_contact")):
        arrays[name] = np.asarray([row[i] for row in samples], np.float32).reshape(
            (n,) + spec.channels[name]["shape"])
    if "loaded" in spec.channels:
        arrays["loaded"] = np.asarray([r[3] for r in samples], np.float32)
        arrays["force_tcp"] = np.asarray([r[4] for r in samples], np.float32).reshape(n, 3)
    valid = {k: np.ones(n if c.get("temporal") else (), bool) for k, c in spec.channels.items()}
    if "taxel_status" in spec.channels:
        if taxel_status is None:
            raise ValueError("missing Newton taxel status")
        arrays["taxel_status"] = taxel_status
        for key in ("depth", "tacmap"):
            valid[key] = np.asarray(resolved, dtype=bool)
    valid["contact_pos"] = arrays["in_contact"].astype(bool)
    meta = {"available": True, "reason": None, "T_tcp_pad": np.linalg.solve(tcp, matrix(pose))}
    return parse_frame(spec.name, meta, arrays, valid, spec)


def encode_depth(meters, quantize, blur):
    """Keep the physical CPD value before the upstream encoder modifies its input in place."""
    depth_mm = meters.reshape(240, 240) * 1000
    code = quantize(meters.reshape(1, -1, 1))
    return blur(code.reshape(1, 240, 240)).reshape(240, 240), depth_mm


def sensor_types():
    """Use the pinned upstream ray geometry, Warp casts, encoder and Gaussian blur."""
    import torch
    vbts = importlib.import_module("sharpa-tacmap.tacmap_sensor.sharpa_tacmap_vbts")
    cfg = importlib.import_module("sharpa-tacmap.tacmap_sensor.sharpa_tacmap_cfg").SharpaTacmapCfg

    class PhysicalTacmap(vbts.SharpaTacmap):
        def capture(self, positions, quaternions):
            # One environment. Meshes are baked relative to their task object roots.
            ids = self._ALL_INDICES
            self._update_ray_infos(ids)
            start, direction = self._ray_starts_w, self._ray_directions_w
            args = dict(mesh_ids_wp=self._mesh_ids_wp, mesh_positions_w=positions,
                        mesh_orientations_w=quaternions, return_distance=True, return_normal=False)
            _, distance, *_ = vbts.raycast_dynamic_meshes(start, direction, max_dist=self.cfg.max_distance, **args)
            # Same two-pass CPD and 0.1 mm advance offset as upstream 32bb5b6c.
            advanced = start + direction * (distance.clamp_min(0) - .0001).unsqueeze(-1)
            _, reverse, *_ = vbts.raycast_dynamic_meshes(advanced, -direction,
                                                         max_dist=self.cfg.cpd_max_dist, **args)
            meters = torch.where(torch.isfinite(distance) & torch.isfinite(reverse), distance, 0.)
            code, depth_mm = encode_depth(meters, vbts.deform_quantize, self.blur)
            return code.cpu().numpy().astype(np.uint8), depth_mm.cpu().numpy()

    return cfg, PhysicalTacmap


class TacmapRecorder:
    def __init__(self, env, archive=None):
        from isaaclab.sensors import ContactSensor, ContactSensorCfg
        from isaaclab.sensors.ray_caster import patterns

        self.env, self.dt, self.steps = env, float(env.dt), 0
        if env.num_envs != 1 or not np.isclose(self.dt, .004) or env.sim.cfg.decimation != 1:
            raise ValueError("TacMap requires one environment at 250 Hz with decimation=1")
        layout = env.scene_manager.layout_manager
        name = env.robot_manager.robot_list[0].robot_name
        single = name in ("franka_sharpa", "franka_sharpa_right")
        if getattr(env, "task_name", "") == "coffee_station":
            raise ValueError("Use CoffeeTouch for the deforming coffee station")
        labels = (("cube1",) if getattr(env, "task_name", "") == "hold_cube" else ("tube1", "slot")
                  if single else ("tube0", "tube1", "tube2", "slot"))
        self.objects = [layout.get_scene_object(0, layout.get_instance_name(0, label))
                        for label in labels]
        paths = [str(obj.prim_path) for obj in self.objects]
        cfg, sensor = sensor_types()
        assets = Path(os.environ["AMP_SHARPA_EXTERNAL"]) / "sharpa-tactile-sensor-assets/wave_01"
        self.pads = {}
        self.samples = {}
        self.archive = Path(archive) / "tacmap" if archive else None
        if self.archive:
            self.archive.mkdir(parents=True, exist_ok=True)
        self.image_every = int(os.environ.get("AMP_SHARPA_IMAGE_EVERY", "1"))
        if self.image_every < 1:
            raise ValueError("AMP_SHARPA_IMAGE_EVERY must be positive")
        self.cache = None
        factory = (robodojo_franka_sharpa_right if name == "franka_sharpa_right" else
                   robodojo_franka_sharpa if single else robodojo_dual_x5_sharpa)
        for pad in factory(tactile=True).tactile:
            side, finger = pad.name.split(".")
            index = 0 if single else int(side == "right_hand")
            robot = env.robot_manager.robot_list[index]
            prim = f"/World/envs/env_0/robot{index}/{pad.link}"
            tag = "TH" if finger == "thumb" else "4F"
            ray = sensor(cfg(prim_path=prim, mesh_prim_paths=paths, resolution_step=1,
                offset=cfg.OffsetCfg(convention="world"),
                pattern_cfg=patterns.GridPatternCfg(resolution=.01, size=(.5, .5)),
                points_npy=str(assets / f"tactileSensor_map_{tag}_point.npy"),
                normals_npy=str(assets / f"tactileSensor_map_{tag}_normal.npy")))
            contact = ContactSensor(ContactSensorCfg(prim_path=prim, track_pose=True,
                track_contact_points=True, track_friction_forces=True, max_contact_data_count_per_prim=256,
                filter_prim_paths_expr=paths))
            # The episode hook runs after the PLAY event. Initialize against the live simulation.
            for item in (ray, contact):
                item._initialize_impl()
                item._is_initialized = True
            self.pads[pad.name] = (pad, robot, ray, contact)
            self.samples[pad.name] = []
        self.original = env.sim_step
        self.override = env.__dict__.get("sim_step")
        env.sim_step = self.recorded_step

    def recorded_step(self, *args, **kwargs):
        result = self.original(*args, **kwargs)
        for name, (_, _, _, sensor) in self.pads.items():
            sensor.update(self.dt)
            data = sensor.data
            pose = self.pose(data)
            inv = matrix(pose)[:3, :3].T
            forces = (data.force_matrix_w + data.friction_forces_w)[0, 0].cpu().numpy()
            points = data.contact_pos_w[0, 0].cpu().numpy()
            hits = np.isfinite(points).all(axis=1)
            pos = inv @ (points[hits].mean(axis=0) - pose[:3]) if hits.any() else np.zeros(3)
            row = (inv @ forces.sum(axis=0), pos, float(hits.any()))
            pad, robot, _, _ = self.pads[name]
            if "loaded" in pad.channels:
                palm = self.env.robot_manager.get_link_pose(robot, robot.ee_link_name)[0]
                tcp = matrix(palm) @ np.reshape(T_EE_TCP["right"], (4, 4))
                row += (float(np.linalg.norm(row[0]) > 0.01), tcp[:3, :3].T @ forces.sum(axis=0))
            self.samples[name].append(row)
        self.steps += 1
        return result

    @staticmethod
    def pose(data):
        return np.concatenate([v[0, 0].cpu().numpy() for v in (data.pos_w, data.quat_w)])

    def action(self, action):
        before = self.steps
        for rows in self.samples.values():
            rows.clear()
        self.cache = None
        self.env.take_action(action)
        if self.steps - before != 10:
            raise RuntimeError("expected ten 4 ms physics samples per RoboDojo action")

    def observe(self, obs):
        import torch

        if self.cache is None:
            frames = {}
            poses = [obj.get_world_pose() for obj in self.objects]
            device = self.env.sim.device
            pos, quat = [torch.stack([torch.as_tensor(v, device=device).flatten() for v in values])[None]
                         for values in zip(*poses)]
            tcp_poses = {}
            for name, (pad, robot, ray, sensor) in self.pads.items():
                code, depth = ray.capture(pos, quat)
                side = robot.ee_link_name.split("_")[0]
                if side not in tcp_poses:
                    palm = self.env.robot_manager.get_link_pose(robot, robot.ee_link_name)[0]
                    tcp_poses[side] = matrix(palm) @ np.reshape(T_EE_TCP[side], (4, 4))
                frames[name] = pack_pad(pad, code, depth, self.pose(sensor.data), tcp_poses[side],
                                        self.samples[name], self.steps, self.dt)
            if self.archive:
                images = (self.steps // 10) % self.image_every == 0
                np.savez_compressed(self.archive / f"{self.steps:06d}.npz",
                    **{f"{name}/{k}": v for name, frame in frames.items()
                       for k, v in {**frame.arrays, "T_tcp_pad": frame.T_tcp_pad}.items()
                       if images or k not in ("tacmap", "depth")})
            self.cache = frames
        return {**obs, "tactile": self.cache}

    def close(self):
        if self.override is None:
            del self.env.sim_step
        else:
            self.env.sim_step = self.override
