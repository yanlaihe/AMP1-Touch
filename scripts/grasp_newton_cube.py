"""Local engineering task. The controller has only AMP SDK observations and joint references."""

import json
import os
import shutil
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from validate_newton_amp import sdk_session

from amp.robots.newton.cube import NAME, make_adapter

# Panda vertical IK samples at 10 mm intervals, fixed palm orientation.
ARM = np.array(
    [
        [-0.0415551, -0.1445429, -0.0001379, -2.5985005, 2.64379, 2.6541086, 0.1460445],
        [-0.0367314, -0.1673565, 0.0002148, -2.5935708, 2.627206, 2.6799732, 0.1691689],
        [-0.0307744, -0.189364, -0.0003099, -2.5880565, 2.6092821, 2.7056596, 0.1934949],
        [-0.0235352, -0.2105604, -0.001845, -2.5819897, 2.5899535, 2.7311712, 0.2190227],
        [-0.0148598, -0.2309459, -0.0045239, -2.5754036, 2.5691587, 2.7565214, 0.2457468],
        [-0.0045886, -0.2505266, -0.0084802, -2.5683326, 2.5468384, 2.7817349, 0.2736577],
        [0.0074461, -0.2693156, -0.0138485, -2.5608118, 2.5229337, 2.8068481, 0.3027436],
        [0.0214233, -0.2873336, -0.0207678, -2.5528777, 2.4973846, 2.8319108, 0.3329928],
        [0.0375404, -0.3046108, -0.0293863, -2.5445679, 2.4701268, 2.8569883, 0.3643946],
        [0.0560234, -0.3211887, -0.0398706, -2.5359203, 2.4410905, 2.8821649, 0.3969393],
        [0.0771441, -0.3371222, -0.0524206, -2.5269731, 2.4101987, 2.90755, 0.4306148],
    ]
)
CLOSE = np.array(
    [
        1.831596,
        -0.2126602,
        0.3195165,
        0.313159,
        0.001,
        0.7294808,
        0.2570084,
        0.1856322,
        0.3687948,
        0.6805713,
        0.313159,
        0.512767,
        0.0744605,
        0.14,
        0.1,
        0.28,
        0.15,
        0.05,
        0.18,
        0.14,
        0.25,
        0.2,
    ]
)


def locate(ep):
    cloud = ep.cloud(cams=["cam_head"], crop=False)
    rgb = cloud.rgb.astype(float)
    xyz = cloud.xyz[(rgb[:, 0] > 80) & (rgb[:, 0] > 2 * rgb[:, 1]) & (rgb[:, 2] < 55)]
    if len(xyz) < 100:
        raise ValueError("No visible cube")
    low, high = np.percentile(xyz, [1, 99], axis=0)
    print("Observed bounds", low, high, flush=True)
    if not np.all((high - low > 0.04) & (high - low < 0.06)):
        raise ValueError("Check object size, view and depth registration")
    return (high + low) / 2


class Grasp:
    def __init__(self, center):
        # This simple benchmark starts vertically aligned. Abort if the object is outside the grasp.
        from scipy.spatial.transform import Rotation

        self.center = center
        self.rotation = Rotation
        self.offset = np.zeros(3)
        self.log = []
        self.lift = None
        self.filtered = np.zeros(3)

    def update(self, o):
        from robolab_harness.control import Action, Stop

        k = o.step
        if not k:
            self.open = o.hand.q.copy()
            # Fixed-orientation pinch center along the arm path, from forward kinematics.
            from robolab_harness import w01

            closed = w01.Hand(CLOSE)
            opened = w01.Hand(self.open)
            points = []
            for i, name in enumerate(("thumb", "index", "middle")):
                link = "right_" + name + "_elastomer"
                pose = o.tactile.pose[i]
                t = np.eye(4)
                t[:3, :3] = self.rotation.from_quat(np.roll(pose[3:], -1)).as_matrix()
                t[:3, 3] = pose[:3]
                pad = t @ np.linalg.inv(opened.pose[link]) @ closed.pose[link]
                points.append(w01.transform(pad, w01.sensor(name)[0][120, 120]))
            pinch = np.average(points, axis=0, weights=[2, 1, 1])
            print("Predicted pinch", pinch, flush=True)
            if np.linalg.norm(self.center[:2] - pinch[:2]) > 0.006:
                raise ValueError("Cube outside vertical grasp path")
            self.start = 8 + (self.center[2] + 0.011 - pinch[2]) / 0.010
            if not 0 <= self.start <= 1.2:
                raise ValueError("Cube outside vertical range")
        signal = np.zeros(3)
        if k:
            if not np.all(o.tactile.force_valid[:, :3]):
                return Stop("invalid fingertip force")
            signal = np.linalg.norm(o.tactile.force[:, :3], axis=2).mean(0)
            self.filtered = 0.6 * signal + 0.4 * self.filtered
        if k >= 48:
            error = np.array([1.0, 0.50, 0.50]) - self.filtered
            self.offset = np.clip(self.offset + np.clip(error * 0.003, -0.0015, 0.0015), -0.016, 0.016)
            if self.lift is None and k >= 54 and np.all(self.filtered > [0.55, 0.20, 0.20]):
                self.lift = k
            if self.lift is None and k >= 75:
                return Stop("no stable contact")
            if self.lift is not None and k - self.lift >= 65:
                return Stop("hold finished")
        z = self.start + (8 - self.start) * np.clip(1 - (k - 4) / 25, 0, 1)
        if self.lift is not None:
            z += (10 - self.start) * np.clip((k - self.lift) / 30, 0, 1)
        arm = np.array([np.interp(z, np.arange(len(ARM)), col) for col in ARM.T])
        hand = self.open + (CLOSE - self.open) * np.clip((k - 30) / 18, 0, 1)
        hand[[2, 5, 9]] += self.offset
        self.log.append([k, *signal, *self.offset, z])
        if k % 10 == 0:
            print("STEP", self.log[-1], flush=True)
        return Action(arm, hand)


def run(out, d):
    a = make_adapter()
    with sdk_session(a, out, d) as ep:
        if ep.observe()["instruction"] != a.task.instruction:
            raise RuntimeError("Task instruction changed in transit")
        controller = Grasp(locate(ep))
        result = ep.run_controller(
            controller, max_steps=150, fields=("joints", "tactile_force", "depth")
        )
        path = a.last_recording
        trace = np.array(a.scene.trace)
        print("Completed", result.steps, result.reason, flush=True)
    shutil.copytree(path, out / path.name)
    shutil.copy2(path / "operation.mp4", out / "operation.mp4")
    np.savetxt(
        out / "physics.csv",
        trace,
        delimiter=",",
        header="sample,clearance_m,x,y,z,thumb,index,middle,ring,pinky,streak",
    )
    np.savetxt(
        out / "feedback.csv",
        controller.log,
        delimiter=",",
        header="step,thumb_N,index_N,middle_N,thumb_rad,index_rad,middle_rad,path_index",
    )
    report = json.loads((path / "end.json").read_text())["result"]
    report.update(clearance_mm=trace[-1, 1] * 1000, hold_s=trace[-1, -1] * 0.004)
    print(report)
    (out / "result.json").write_text(json.dumps(report, indent=2))
    assert len(trace) == 10 * result.steps and len(list(path.glob("*.npz"))) == result.steps + 1
    assert np.max(np.abs(trace[40:200, 1])) < 0.001 and not trace[40:200, 5:10].any()
    assert np.all(trace[-250:, 1] >= 0.05) and np.all(trace[-250:, 5:8])
    assert np.ptp(np.array(controller.log)[48:, 4:7], axis=0).min() > 1e-5
    assert report["success"] and report["hold_s"] >= 1 and report["clearance_mm"] >= 50


if __name__ == "__main__":
    os.environ.update(AMP_C1="1", AMP_C2="1", AMP_CV1="1", AMP_CV11="1", AMP_CONTROL_TASK=NAME)
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    if not __debug__:
        raise RuntimeError("validation requires assertions")
    with TemporaryDirectory() as d:
        run(out, d)
