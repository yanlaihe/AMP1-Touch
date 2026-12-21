"""A CPU sensor exercise. The spring law and gains are illustrative, never hardware settings."""
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial import ConvexHull

from .rig import Fixture, Rig, enable, fixture_spec, rh
from amp.robots.robodojo.coffee_touch import Skin
from amp.robots.robodojo.sharpa_w01 import PADS, JOINTS, FINGERS
from robolab_harness import w01

ROOT = Path(__file__).resolve().parents[2]
# One flexion joint per finger. The virtual stops have no world geometry.
JOINT = {f: JOINTS["right"].index(names[-1]) for f, names in FINGERS["right"].items()}
FIELDS = ("joints", "tactile_force", "tacmap", "depth")


class SpringFixture(Fixture):
    """Five independent virtual springs. One 40 ms value is held for ten samples."""

    def __init__(self, stiffness):
        super().__init__(fixture_spec(), limit=32)
        self.stiffness = stiffness  # N/mm
        folder = ROOT / "external/sharpa-tactile-sensor-assets/wave_01"
        self.skin = {tag: Skin(folder, tag) for tag in ("TH", "4F")}

    def contact(self, finger):
        q = self.q[7 + JOINT[finger]]
        mm = max(0., 4 * q - .1)
        if not mm:
            return super().contact(finger)
        center, n = map(np.array, PADS[finger])
        n /= np.linalg.norm(n)
        x = np.cross(n, [1., 0., 0.])
        x /= np.linalg.norm(x)
        # A small flat coupon, moved into the central taxel by mm.
        corners = (np.indices((2, 2, 2)).reshape(3, -1).T - .5) * [.012, .012, .004]
        vertices = corners @ [x, np.cross(n, x), n] + center + (.002 - mm / 1000) * n
        shape = (vertices.min(0), vertices.max(0), ConvexHull(vertices).equations)
        sensor = self.skin["TH" if finger == "thumb" else "4F"]
        code, depth = sensor.draw(np.eye(4), [(np.eye(4), [shape])])
        return code, depth, -n * self.stiffness * mm, center


class Regulator:
    """Read only the public observation. The fixture stiffness is unknown here."""

    def __init__(self, target=.6):
        self.target = target
        self.log = []

    def update(self, o):
        hand = o.hand.q.copy()
        if o.step == 0:  # No samples at reset. Start a small probe.
            for j in JOINT.values():
                hand[j] = .05
        else:
            t = o.tactile
            if not np.all(t.count > 0) or not np.isfinite(t.mean).all():
                return rh.Stop("missing force")
            force = np.linalg.norm(t.mean, axis=1)
            self.log.append((o.step, force.copy(), int(t.tacmap.max())))
            # Bound the increment and the absolute command separately.
            for name, value in zip(o.fingers, force, strict=True):
                j = JOINT[name]
                delta = np.clip(.08 * (self.target - value), -.04, .04)
                hand[j] = np.clip(hand[j] + delta, 0., .3)
        return rh.Action(o.arm.q, hand)


def run(stiffness, save=None):
    enable()
    sim, controller = SpringFixture(stiffness), Regulator()
    with TemporaryDirectory() as tmp, Rig(tmp, sim) as rig:
        ep = rig.sdk
        result = ep.run_controller(controller, fields=FIELDS, max_steps=12)
        if result.steps != 12 or rig.error:
            raise RuntimeError((result.reason, rig.error))
        rows = ep.sensor_page(count=13, fields=FIELDS)
        if save:
            w01.maps([rows[i] for i in (1, 3, 12)], maximum=140).save(save)
        # A fresh instance must reproduce proposals without spending a step.
        replay = ep.preview_controller(Regulator(), rows[:-1])
        if len(replay) != 12 or ep.control_observe().step != 12:
            raise RuntimeError("unexpected replay length or episode motion")
        np.testing.assert_allclose([r.proposed for r in replay], sim.actions, atol=1e-6)
        final = rows[-1]
        actual = np.linalg.norm(final.mean, axis=1)
        np.testing.assert_allclose(actual, controller.target, atol=.012)
        if not np.all(final.tacmap_valid) or not np.all(final.tacmap.max(axis=(1, 2))):
            raise RuntimeError("missing tactile images")
        rig.end()
        return sim.actions[-1][7 + JOINT["index"]], actual, final.depth[:, 120, 120]


if __name__ == "__main__":
    out = Path("runs")
    out.mkdir(exist_ok=True)
    for k in (1., 2.):
        angle, loads, depth = run(k, out / f"tacmap-{k:g}.png")
        print(f"k={k:g} N/mm   index={angle:.4f} rad   forces={loads.round(3)} N   depth={depth.round(3)} mm")
