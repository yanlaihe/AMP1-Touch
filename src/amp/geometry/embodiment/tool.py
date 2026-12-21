#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""End-effector tools and grippers: flange -> ee -> TCP, and the finger gap of a reading."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from amp.contracts.embodiment import EndEffectorSpec, GripperSpec, HandSpec
from amp.geometry.embodiment.arm import Arm, DHArm
from amp.geometry.gripper.profile import GripperProfile, profile
from amp.geometry.kinematics.tool import EE_TO_TCP_QUAT, ToolModel
from amp.geometry.kinematics.transforms import make_pose


def pose44(flat) -> np.ndarray:
    """A contract pose (16 floats, row-major) as a 4x4 array."""
    return np.array(flat, dtype=np.float64).reshape(4, 4)


class ArmToolModel(ToolModel):
    """ToolModel (nominal T_flange_ee, calibrate) on any arm, with the spec's fixed T_ee_tcp."""

    def __init__(self, arm: Arm, T_flange_ee, T_ee_tcp, finger_axis: str = "x"):
        T_ee_tcp = np.array(T_ee_tcp, dtype=np.float64)
        super().__init__(T_flange_ee, tcp_offset=float(np.linalg.norm(T_ee_tcp[:3, 3])))
        self.arm = arm
        self._T_ee_tcp = T_ee_tcp
        self.finger_axis = finger_axis

    @property
    def T_ee_tcp(self) -> np.ndarray:
        return self._T_ee_tcp.copy()

    def _fk_flange(self, q) -> np.ndarray:
        return self.arm.fk_flange(q)

    def link_points(self, q) -> np.ndarray:
        """(L+2,3): the arm's link origins (base .. flange), ee, tcp."""
        links = self.arm.fk_links(q)
        T_ee = links[-1] @ self.T_flange_ee
        return np.vstack([links[:, :3, 3], T_ee[:3, 3], (T_ee @ self._T_ee_tcp)[:3, 3]])


def _robotiq_offset(T_ee_tcp: np.ndarray) -> float | None:
    """The tcp_offset for which ToolModel's own T_ee_tcp is exactly this one, else None."""
    off = float(T_ee_tcp[0, 3])
    return off if np.array_equal(make_pose([off, 0.0, 0.0], EE_TO_TCP_QUAT), T_ee_tcp) else None


def make_tool(arm: Arm, ee: EndEffectorSpec) -> ToolModel:
    """A fresh tool for an end effector: kinematics.ToolModel itself on the built-in Panda."""
    T_fe, T_et = pose44(ee.T_flange_ee), pose44(ee.T_ee_tcp)
    off = _robotiq_offset(T_et)
    if isinstance(arm, DHArm) and off is not None and ee.closing_axis == "x":
        return ToolModel(T_fe, tcp_offset=off)
    return ArmToolModel(arm, T_fe, T_et, finger_axis=ee.closing_axis)


class Gripper:
    """A gripper's reading (0 open .. 1 closed) as a finger gap, and its held test."""

    def __init__(self, spec: GripperSpec):
        self.spec = spec
        self.kind, self.model = spec.kind, spec.model
        self.stroke = spec.stroke_m
        self.max_width = spec.max_width_m

    @property
    def profile(self) -> GripperProfile | None:
        """The Robotiq 2F-85 closing profile (the packaged asset's), None for other models."""
        return profile() if self.model == "robotiq_2f85_linkage" else None

    def gap(self, reading):
        """Distance between the finger pads (m) at a reading."""
        g = np.clip(reading, 0.0, 1.0)
        if self.kind == "none":
            return 0.0 * g
        if self.model == "robotiq_2f85_linkage":
            gp = profile()
            return gp.gap(g * gp.closed_angle)
        return self.stroke * (1.0 - g)

    def holds(self, reading) -> bool:
        """Whether a closed reading means something is held (robot_server.executor.grip_state)."""
        return float(reading) <= self.spec.held_below


HAND_TRACK_ERROR_RAD = 0.15


@dataclass(frozen=True)
class Hand:
    """Articulated hand in its declared joint order."""

    spec: HandSpec

    @property
    def soft_limits(self):
        # Older declarations contain only the simulation limits.
        return (getattr(self.spec, "soft_lower", self.spec.lower),
                getattr(self.spec, "soft_upper", self.spec.upper))

    @staticmethod
    def angles(value, n: int, name: str) -> np.ndarray:
        if (not isinstance(value, (list, tuple, np.ndarray)) or np.shape(value) != (n,)
                or any(isinstance(v, (bool, np.bool_))
                       or not isinstance(v, (int, float, np.integer, np.floating)) for v in value)):
            raise ValueError(f"{name} must contain {n} finite joint angles in radians")
        q = np.asarray(value, dtype=np.float64)
        if not np.isfinite(q).all():
            raise ValueError(f"{name} must contain finite joint angles in radians")
        return q

    def target(self, value) -> tuple[np.ndarray, list[str]]:
        """Resolve a preset or joint vector to a soft-limited command and its clipped joints."""
        if isinstance(value, str):
            if not self.spec.named_postures:
                raise ValueError("this hand takes joint vectors only: give hand.joints angles in radians")
            if value not in self.spec.presets:
                raise ValueError(f"unknown hand preset {value!r}; available: {list(self.spec.presets)}")
            value = self.spec.presets[value]
        q = self.angles(value, len(self.spec.joints), "hand q")
        limited = np.clip(q, *self.soft_limits)
        return limited, [self.spec.joints[i] for i in np.flatnonzero(limited != q)]

    def finger_target(self, fingers, start) -> tuple[np.ndarray, list[str]]:
        """Only the requested finger joints change, in their declared group order."""
        if not isinstance(fingers, dict):
            raise ValueError("hand fingers must map finger names to joint vectors")
        goal = np.array(start, dtype=np.float64)
        lower, upper = map(np.asarray, self.soft_limits)
        clipped = set()
        for name, values in fingers.items():
            if name not in self.spec.fingers:
                raise ValueError(f"unknown finger {name!r}; available: {list(self.spec.fingers)}")
            joints = self.spec.fingers[name]
            idx = [self.spec.joints.index(j) for j in joints]
            q = self.angles(values, len(idx), name)
            goal[idx] = np.clip(q, lower[idx], upper[idx])
            clipped.update(joints[i] for i in np.flatnonzero(goal[idx] != q))
        return goal, [j for j in self.spec.joints if j in clipped]

    def tip_poses(self, link_poses) -> dict[str, np.ndarray]:
        return {finger: link_poses[tip] for finger, (tip, _) in self.spec.tips.items()}

    def holds(self, cmd, measured, contact=None) -> bool:
        """Opposed contact, or opposed flexion tracking errors when tactile is absent."""
        if contact is None:
            if measured is None or cmd is None:
                return False
            error = dict(zip(self.spec.joints, np.abs(np.subtract(cmd, measured))))
            contact = {f: any(error[j] > HAND_TRACK_ERROR_RAD for j in joints
                              if not j.endswith("_AA")) for f, joints in self.spec.fingers.items()}
        return bool(contact.get("thumb") and sum(contact.values()) >= 2)
