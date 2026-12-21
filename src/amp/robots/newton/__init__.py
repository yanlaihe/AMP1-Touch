"""AMP Link backend for single-world Newton scenes. No simulator imports on the agent side."""

import math
import re
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from amp.contracts.embodiment import EmbodimentSpec
from amp.robots.capgym.adapter import Frame


@dataclass(frozen=True)
class Task:
    name: str
    instruction: str
    horizon: int
    build: Callable
    dt: float = 0.004
    substeps: int = 10
    checks: str = "end"


class NewtonAdapter:
    """Task.build(episode) returns a fresh scene. Only apply() advances physics."""

    features = ("grade",)

    def __init__(self, spec: EmbodimentSpec, robot, tasks):
        self.spec, self.robot = spec, robot
        self.archive_root = self.archive = None
        self.catalog = {}
        self.scene = self.task = None
        for task in tasks:
            if (
                not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]*", task.name)
                or not callable(task.build)
                or task.name in self.catalog
                or not task.instruction
                or task.checks not in ("step", "end")
                or not math.isfinite(task.dt)
                or task.dt <= 0
                or any(type(x) is not int or x <= 0 for x in (task.horizon, task.substeps))
            ):
                raise ValueError("invalid Newton task")
            self.catalog[task.name] = task

    def tasks(self):
        return [
            {
                "name": t.name,
                "instruction": t.instruction,
                "attributes": {},
                "episode_length_s": t.horizon * t.dt * t.substeps,
            }
            for t in self.catalog.values()
        ]

    def embodiment(self):
        return self.spec

    def robot_description(self):
        return self.robot

    def load(self, task):
        self.close()
        self.task = None
        self.task = self.catalog[task]

    def reset(self, episode):
        if self.task is None or type(episode) is not int or episode < 0:
            raise ValueError("load a task and specify a non-negative episode")
        self.close()
        self.scene = self.task.build(episode)
        self.steps = 0
        self.target = None
        if self.archive_root is not None:
            from .archive import Archive

            self.archive = Archive(self.archive_root, self.task, episode, self.spec)
            self.last_recording = self.archive.path

    def horizon(self):
        return self.task.horizon

    def control_dt(self):
        return self.task.dt * self.task.substeps

    def success_checks(self):
        return self.task.checks

    def observe(self) -> Frame:
        if self.scene is None:
            raise RuntimeError("reset required")
        frame = self.scene.observe()
        if self.archive is not None:
            self.archive.record(self.steps, frame, self.target)
        return frame

    def apply(self, action):
        if self.scene is None or self.steps >= self.horizon():
            raise RuntimeError("reset required")
        target = np.asarray(action, dtype=float)
        if target.shape != (self.spec.action_dim,) or not np.isfinite(target).all():
            raise ValueError("invalid Newton action")
        self.scene.validate(target)
        if self.archive is not None:
            if self.archive.last != self.steps:
                self.observe()
            self.archive.event(dispatch=self.steps + 1, target=target.tolist())
        try:
            for i in range(self.task.substeps):
                self.scene.advance(target, i, self.task.substeps, self.task.dt)
            self.steps += 1
            self.target = target.copy()
        except BaseException:
            # No retry from a possibly partial integration.
            self.close()
            raise

    def success(self):
        ok, score = self.scene.success()
        if not 0 <= score <= 1:
            raise ValueError("invalid Newton score")
        return bool(ok), float(score)

    def finish_recording(self, reason, result):
        if self.archive is None:
            return
        try:
            if result is not None and self.archive.last != self.steps:
                self.observe()
        finally:
            archive, self.archive = self.archive, None
            archive.finish(reason, result)

    def close(self):
        try:
            self.finish_recording("interrupted", None)
        finally:
            scene, self.scene = self.scene, None
            if scene is not None:
                scene.close()
