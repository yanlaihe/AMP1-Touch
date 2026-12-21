"""Trusted task bindings, outside the sandbox. No scoring logic in the controller."""
from dataclasses import dataclass
import os

@dataclass(frozen=True)
class Binding:
    task: str
    harness: str
    robot: str
    recorder: str
    metrics: str
    control_hz: int
    samples: int
    horizon: int
    cameras: tuple[str,...]
    wall_s: int
    history_steps: int = 250
    history_page: int = 16
    backend: str = "isaac"

    def validate(self):
        if min(self.horizon,self.control_hz,self.samples,self.wall_s)<1:
            raise ValueError("invalid control contract")
        if not 1 <= self.history_page <= min(16, self.history_steps) or self.history_steps > 250:
            raise ValueError("invalid history bounds")
        return self

COFFEE=Binding("coffee_station","amp1_basic_rdrecipe_rdnotes_hand_franka_sharpa_right_touch_tacmap",
               "robodojo_franka_sharpa_right","amp.experiments.coffee.recorder:EpisodeRecorder",
               "coffee_metrics",25,10,500,("cam_head","cam_right_wrist"),10800)
TASKS={COFFEE.task:COFFEE}
# Newton diagnostic tasks grade directly from the active scene, without a file recorder.
TASKS["w01_reach"] = Binding("w01_reach", COFFEE.harness, COFFEE.robot, "", "", 25, 10, 50, COFFEE.cameras, 10800, backend="newton")
TASKS["w01_cube"] = Binding("w01_cube", COFFEE.harness, COFFEE.robot, "", "", 25, 10, 200, COFFEE.cameras, 10800, backend="newton")
TASKS["w01_coffee5"] = Binding("w01_coffee5", COFFEE.harness, COFFEE.robot, "", "", 25, 10, 500, COFFEE.cameras, 10800, backend="newton")

def binding(env=None):
    env=os.environ if env is None else env
    name=env.get("AMP_CONTROL_TASK",COFFEE.task) if env.get("AMP_CV1")=="1" else COFFEE.task
    if name not in TASKS:
        raise ValueError("no approved controller adapter for "+name)
    return TASKS[name].validate()
