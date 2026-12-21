#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Model-free official reset and native holds, with real sensor blob and SDK round trips."""

import json
import os
from pathlib import Path
import threading

import numpy as np

from amp.benchmarks.robodojo import SEEDS, task
from amp.contracts.server import ServerConfig
from amp.geometry.embodiment import Embodiment
from amp.harnesses._sdk_amp1_basic.robolab_harness.client import Episode
from amp.link import wire
from amp.link.obs import unpack_observation
from amp.robot_server.app import RobotHTTPServer
from amp.robot_server.core import Server
from amp.robots.capgym.client import pack_frame
from amp.robots.robodojo.client import RoboDojoAdapter
from amp.experiments.robodojo.recorder import write_json


def verify_archive(out, holds):
    """Require every physics row, every control image, and an archive readable without pickle."""
    rows = [json.loads(line) for line in (out / "physics-contacts.jsonl").read_text().splitlines()]
    if len(rows) != holds * 10 or [r["step"] for r in rows] != list(range(1, holds * 10 + 1)):
        raise ValueError("physical recording is not ten contiguous rows per take_action")
    controls = [json.loads(line) for line in (out / "control-steps.jsonl").read_text().splitlines()]
    if [r["control_step"] for r in controls] != list(range(holds + 1)):
        raise ValueError("missing control records")
    from PIL import Image

    for row in controls:
        if len(row["cameras"]) != 3 or len(row["observer_cameras"]) != 2:
            raise ValueError("expected three observation cameras and two archive cameras")
        for path in [*row["cameras"].values(), *row["observer_cameras"].values()]:
            with Image.open(out / path) as image:
                image.verify()
    if not all(r.get("contact_report_received") for r in rows):
        raise ValueError("contact report missing on some physics steps")
    with np.load(out / "fingertip.npz", allow_pickle=False) as arrays:
        if len(arrays["step"]) != holds * 10:
            raise ValueError("NPZ sample count differs from raw recording")
        if not arrays["valid__wrench_pad"].all():
            raise ValueError("tactile wrench invalid on some physics steps")
    manifest = json.loads((out / "fingertip-manifest.json").read_text())
    return {"physics_rows": len(rows), "control_rows": len(controls), "pads": manifest["pad_order"],
            "images": len(controls) * 5}


def main():
    task_name = os.environ.get("AMP_INSERT_TASK", "insert_tubes")
    task_spec = task(task_name)
    root = Path(os.environ["AMP_SIM_CHECK_ROOT"])
    out = Path(os.environ["AMP_INSERT_ARCHIVE"])
    out.mkdir(parents=True, exist_ok=True)
    adapter = RoboDojoAdapter(robodojo_root=os.environ["AMP_ROBODOJO_ROOT"],
        xpl_python=os.environ["AMP_ROBODOJO_XPL_PYTHON"], overlay_root=root / "sim-check-overlay",
        gpu=int(os.environ["AMP_INSERT_GPU"]), port=int(os.environ["AMP_INSERT_PORT"]))
    srv = Server(ServerConfig(port=0, state_dir=str(root / "sim-check-server"), extra={"tactile": True}),
                 echo_log=False)
    http = RobotHTTPServer(("127.0.0.1", 0), srv)
    thread = threading.Thread(target=http.serve_forever, daemon=True)
    thread.start()
    ep = Episode(worker_url=f"http://127.0.0.1:{http.server_port}")
    holds = 5
    closes = 10  # Close left gripper; pad contact may be with each other or a task object.
    steps = holds + closes
    report = {"passed": False, "task": task_name, "model_calls": 0}
    try:
        spec = adapter.embodiment()
        desc, meshes = adapter.robot_description()
        # Same mesh -> blob conversion as robot_server.embodiment.runtime().
        blobs = {}
        for name, (verts, faces) in meshes.items():
            blobs[f"verts/{name}"], blobs[f"faces/{name}"] = verts, faces
        srv.set_embodiment(Embodiment(spec, desc, blobs), (spec.sha256(), "sim-check"))
        adapter.load(task_name)
        adapter.reset(SEEDS.index(2) * task_spec.eval_nums)
        for step in range(steps + 1):
            frame = adapter.observe()
            header, blobs, encodings = pack_frame(frame, episode=0, step=step, control_dt=.04,
                max_steps=adapter.horizon(), instruction=adapter.instruction(), task=task_name,
                cameras={c.name: c.depth for c in spec.cameras}, dof=spec.dof, spec=spec)
            if step and not any(k.startswith("tactile/") for k in blobs):
                raise ValueError("no tactile binary blobs")
            header, blobs = wire.unpack_frame(wire.pack_frame(header, blobs, encodings))
            with srv.cond:
                srv.ingest(unpack_observation(header, blobs, spec.dof, tactile_specs=spec.tactile))
            reading = ep.tactile()
            observation = ep.observe()
            if reading["frame_seq"] != observation["frame_seq"] or len(observation["tactile"]) != 4:
                raise ValueError("SDK and observation frames differ")
            if step and (reading["wrench_pad"].shape != (10, 4, 6) or
                         any((v or "").startswith("invalid_tactile_data") for v in reading["reason"].values())):
                raise ValueError("invalid tactile SDK round trip")
            if step == steps:
                # Both left pads need normal force; the contact counterpart is unrestricted.
                left = [i for i, p in enumerate(reading["pads"]) if p.startswith("left_hand.")]
                if len(left) != 2:
                    raise ValueError("expected two left-hand pads")
                # Some tasks limit the gripper stroke (make_toast closes to ~10 mm), so the empty
                # pads may not meet; require force only when they actually close on each other.
                last = json.loads((out / "physics-contacts.jsonl").read_text().splitlines()[-1])
                pads = [np.asarray(last["pad_frames"][reading["pads"][i]]) for i in left]
                gap = float(np.linalg.norm(pads[0][:3, 3] - pads[1][:3, 3]))
                report["closed_left_pad_gap_m"] = gap
                report["closed_left_pad_normal_n"] = reading["wrench_pad"][-1, left, 2].tolist()
                if gap < .002 and not (np.nan_to_num(reading["wrench_pad"][-1, left, 2]) > .1).all():
                    raise ValueError("closed left pads report no normal force")
            if step < steps:
                # Frame q and grippers are measured native state; arms stay at the official reset.
                left_grip = frame.grippers["left_hand"] if step < holds else 1.
                action = np.r_[frame.q[:6], left_grip, frame.q[6:], frame.grippers["right_hand"]]
                adapter.apply(action)
        adapter._send({"type": "stop"})
        if adapter._wait_exit() != 0:
            raise RuntimeError("sim-check simulator did not exit cleanly")
        report.update(verify_archive(out, steps), passed=True, blob_round_trip=True, sdk_round_trip=True,
                      # RoboDojo starts success=True and only scores at the horizon; an early stop
                      # leaves it unscored, so the native result file here is not a task outcome.
                      official_result_meaningful=False)
    finally:
        adapter.close()
        http.close()
        thread.join(timeout=5)
        write_json(out / "sim-check.json", report)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
