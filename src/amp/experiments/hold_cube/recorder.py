"""Cube truth, hold metrics and the score summary on the common recorder."""
import numpy as np

from amp.experiments.insert_tubes.sharpa_truth import InterfaceMixin
from amp.experiments.robodojo.recorder import EpisodeRecorder as CommonRecorder, array, write_json


class EpisodeRecorder(CommonRecorder):
    def object_states(self):
        states = super().object_states()
        # The layout scales the cube; RoboDojo's metadata boxes are those of the unscaled asset.
        for label, obj in self.objects.items():
            if label in states:
                states[label]["bbox_local"] = states[label]["bbox_local"] * array(obj.get_local_scale()).reshape(-1)[:3]
        return states

    def task_fields(self, objects):
        return {"cube_metrics": self.env.reward_manager.trials[0].metrics()}

    def close(self):
        super().close()
        write_json(self.out / "hold-cube-score.json", self.env.reward_manager.trials[0].metrics())


class InterfaceRecorder(InterfaceMixin, EpisodeRecorder):
    def projection_labels(self):
        return ["cube1"]
