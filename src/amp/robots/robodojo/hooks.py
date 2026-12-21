#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Opt-in sensor and episode recording hooks around the native RoboDojo environment."""

from contextlib import contextmanager
import importlib
import os


class ObservedEnv:
    def __init__(self, env, tactile, recorder):
        self.env, self.tactile, self.recorder = env, tactile, recorder

    def get_obs(self):
        obs = self.env.get_obs()
        if self.tactile:
            obs = self.tactile.observe(obs)
        if self.recorder:
            self.recorder.observe(obs)
        return obs

    def take_action(self, action):
        if self.recorder:
            self.recorder.before_action(action)
        if self.tactile:
            self.tactile.action(action)
        else:
            self.env.take_action(action)

    def is_episode_end(self):
        return self.env.is_episode_end()


@contextmanager
def instrumented(env):
    """Create hooks after official reset and close them on every exit, including exceptions."""
    tactile = recorder = None
    try:
        if os.environ.get("AMP_TACTILE") == "1":
            from amp.robots.robodojo.tactile import TactileRecorder

            factory = TactileRecorder
            if os.environ.get("AMP_ROBODOJO_EMBODIMENT") in ("dual_x5_sharpa", "franka_sharpa", "franka_sharpa_right"):
                from amp.robots.robodojo.tacmap import TacmapRecorder
                factory = TacmapRecorder
            if os.environ.get("AMP_ROBODOJO_EMBODIMENT") == "franka_sharpa_right" or getattr(env, "task_name", "") == "coffee_station":
                from amp.robots.robodojo.coffee_touch import CoffeeTouch
                factory = CoffeeTouch
            tactile = factory(env, os.environ.get("AMP_TACTILE_ARCHIVE"))
        if factory := os.environ.get("AMP_EPISODE_RECORDER"):
            module, name = factory.split(":", 1)
            recorder = getattr(importlib.import_module(module), name)(env, tactile)
        yield ObservedEnv(env, tactile, recorder)
    finally:
        try:
            if recorder:
                recorder.close()
        finally:
            if tactile:
                tactile.close()
