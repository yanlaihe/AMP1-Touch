"""Control-boundary cup truth and score; never exposed through model observations."""
import time
from amp.experiments.robodojo.observer_cameras import ObserverCameras
from amp.experiments.robodojo.recorder import EpisodeRecorder as CommonRecorder, write_json


class CoffeeObservers(ObserverCameras):
    # Keep the human replay camera on the robot side of the rear wall.
    offsets = {**ObserverCameras.offsets, "obs_front": (.65, -1.05, .43)}


class EpisodeRecorder(CommonRecorder):
    camera_class = CoffeeObservers

    def task_fields(self, objects):
        data = {"coffee_metrics": self.env.reward_manager.trials[0].metrics()}
        if "phase" in data["coffee_metrics"]:
            data["boundary_s"] = time.monotonic()
            data["sensor_s"] = getattr(self.tactile,"sample_time",0.) + getattr(self.tactile,"render_time",0.)
            data["phase"] = data["coffee_metrics"]["phase"]
        if (self.out/"padding-start").exists():
            data["framework_padding"] = True
        return data

    def close(self):
        super().close()
        trial = self.env.reward_manager.trials[0]
        if getattr(trial,"last_control",None):
            write_json(self.out / "control-final.json",trial.last_control)
        write_json(self.out / "coffee-score.json", self.env.reward_manager.trials[0].metrics(final=True))
