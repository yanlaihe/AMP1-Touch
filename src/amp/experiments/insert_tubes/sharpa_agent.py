"""Scripted left-hand seed-0 insertion using P5a's measured approach and firmware-safe preshape."""
from pathlib import Path

import numpy as np
from PIL import Image

from amp.experiments.robodojo.recorder import write_json
from amp.perception.held import TACMAP_HOLD_FORCE_N, TACMAP_HOLD_SAMPLES

# P5a final/grasp-trials.json. FK of reachable arm configurations avoids unreachable roll at the stops.
ABOVE = [-.761792, 1.781690, 1.482078, -1.2899, -1.252757, -1.721156]
CONTACT = [-.755556, 1.899953, 1.288618, -1.069227, -1.205748, -1.7399]
LIFT = [-.762357, 1.737729, 1.535321, -1.2899, -1.274230, -1.7399]
PRE = [1.602918, .039665, -.42, .12, .689942, .915290, .11, 0., .124446] + [0.] * 13

# Numeric targets for this scripted fixture, in the W01 hand joint order.
CLOSE = [1.6240756138565162, .10, -.11851172691499201, .12, 4.462616272143801e-12,
         .9026047456825277, .11, .2214945665543486, .21445090490931754] + [0.] * 13
SQUEEZE = [1.500631, .10, .041411, .005859, 0., .893052, .101522, .424459, .035196] + [0.] * 13

# Seed-0 opening 4. Fitted from the measured grasp with free tube yaw. Replay uses only SDK observations.
INSERTION = (
    ("above-hole", [-.919703106, 1.845556283, 1.622557032, -.910101747, -1.319666854, -1.739889225], 1.6),
    ("entry", [-.932767142, 1.809960928, 1.330259497, -.541465380, -1.359750506, -1.739754898], .8),
    ("insert", [-.943667316, 1.885480221, 1.102924915, -.144957110, -1.396916922, -1.739900000], 1.2),
)


def exercise(ep, out: Path):
    ep.observe()
    left = ep.ee("left_hand")
    images = out / "sdk"
    images.mkdir(exist_ok=True)

    def record(stage):
        obs = ep.observe()
        t = ep.tactile()
        forces = np.linalg.norm(t["force"], axis=-1)
        pixels = np.count_nonzero(t["tacmap"], axis=(1, 2))
        row = dict(stage=stage, step=obs["step"], held=obs["held"], pads=t["pads"], pixels=pixels,
                   depth_max_mm=t["depth"].max(axis=(1, 2)), forces_N=forces,
                   hand_force_N=t["hand_force"], contact=t["in_contact"],
                   hands=obs["robot"]["hands"], tip_poses=obs["robot"].get("tip_poses"), q=obs["robot"]["q"],
                   tcp=obs["robot"]["end_effectors"]["left_hand"]["tcp_pose"])
        for name in obs["cameras"]:
            Image.fromarray(ep.rgb(name)).save(images / f"{stage}-{name}.jpg")
        write_json(images / f"{stage}.json", row)
        tips = [t["pads"].index("left_hand." + f) for f in ("thumb", "index")]
        n = TACMAP_HOLD_SAMPLES
        return (len(forces) >= n and pixels[tips].all() and t["valid"]["tacmap"][tips].all()
                and t["valid"]["in_contact"][-n:, tips].all() and t["in_contact"][-n:, tips].all()
                and t["valid"]["force"][-n:, tips].all() and (forces[-n:, tips] >= TACMAP_HOLD_FORCE_N).all())

    record("reset")
    left.move_to(left.fk(ABOVE)["tcp_pose"], 1.8)
    record("above")
    left.hand(PRE, duration=.45)
    record("preshape")
    left.move_to(left.fk(CONTACT)["tcp_pose"], .8)
    record("descend")
    left.hand(CLOSE, duration=.45)
    if not record("close"):
        left.hand(SQUEEZE, duration=.4)
        if not record("squeeze"):
            raise RuntimeError("tube1 grasp lacks loaded thumb and index contact")
    left.move_to(left.fk(LIFT)["tcp_pose"], 1.)
    if not record("lift"):
        raise RuntimeError("opposed contact lost during lift")

    for stage, posture, duration in INSERTION:
        left.move_to(left.fk(posture)["tcp_pose"], duration)
        record(stage)
    left.hand(preset="open", duration=.6)
    record("release")
    ep.home(2., wait=False)
    ep.wait("idle", timeout_s=300)
    record("home")
    return True
