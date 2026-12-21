"""Read one live single-Panda observation through the public RGB-D/TacMap SDK."""

from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
from threading import Thread
import time

from amp.contracts.server import ServerConfig
from amp.experiments.insert_tubes import FRANKA_HARNESS
from amp.experiments.insert_tubes.sharpa_truth import check_self_filter, compare_objects
from amp.experiments.robodojo.recorder import write_json
from amp.harnesses._sdk_amp1_basic.robolab_harness.client import Episode
from amp.link.client import LinkClient
from amp.link.robot import description_sha256
from amp.robot_server.app import RobotHTTPServer
from amp.robot_server.core import Server
from amp.robots.capgym.client import pack_frame, rig
from amp.robots.robodojo.description import description
from amp.robots.robodojo.frames import frame_from_obs
from amp.robots.robodojo.sharpa_w01 import PRESETS, robodojo_franka_sharpa


def perception_sample(ep):
    ep.reperceive()
    objects = ep.objects()
    return {
        "step": ep.observe()["step"],
        "notes": objects.notes,
        "objects": [dict(id=o.id, centroid=o.centroid, size=o.size) for o in objects],
    }


def exercise(ep, out: Path, *, rgbd=True):
    hand = ep.ee("left_hand")
    initial = perception_sample(ep)
    hand.hand(list(PRESETS["pinch2"]), duration=0.6)
    flexed = perception_sample(ep)
    pads = ep.tactile()["pads"]
    hand.hand(list(PRESETS["open"]), duration=0.6)
    # The documented pad query, at the measured posture and at a given one.
    frames = hand.pad_frames()
    posed = hand.pad_frames(PRESETS["pinch2"])
    write_json(
        out / "interface.json",
        {
            "initial_objects": {"result": initial},
            "flexed_objects": {"result": flexed},
            "pads": pads,
            "pad_frames": {"measured": frames, "pinch2": posed},
        },
    )
    return (len(pads) == 5 and all(p.startswith("left_hand.") for p in pads)
            and len(frames["pads"]) == 5 and len(posed["pads"]) == 5)


def inspect_observation(obs, robot_dir: Path, truth: dict, out: Path):
    frame = frame_from_obs(obs, sharpa=True)
    robot = description(robot_dir, franka=True)
    spec = robodojo_franka_sharpa(description_sha256(*robot), tactile=True)
    harness = Path(__file__).resolve().parents[2] / "harnesses" / FRANKA_HARNESS
    cfg = json.loads((harness / "manifest.json").read_text())["server"]["env"]
    server = Server(
        ServerConfig(
            port=0,
            state_dir=str(out / "sdk-server"),
            embodiments=("*",),
            harness=FRANKA_HARNESS,
            extra=cfg,
        )
    )
    http = RobotHTTPServer(("127.0.0.1", 0), server)
    Thread(target=http.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{http.server_port}"
    link = LinkClient(url, client="robodojo", embodiment=spec, robot=robot)
    ep = Episode(worker_url=url)
    task, instruction = "insert_tube_single", "Insert the tube into the rack."
    try:
        link.hello()
        link.begin_episode(
            0, task=task, instruction=instruction, max_steps=500, control_dt=0.04
        )
        packet = pack_frame(
            frame,
            episode=0,
            step=0,
            control_dt=0.04,
            max_steps=500,
            task=task,
            instruction=instruction,
            cameras=rig("droid", spec),
            dof=7,
            spec=spec,
        )
        with ThreadPoolExecutor(max_workers=1) as workers:
            pending = workers.submit(link.step, *packet)
            try:
                deadline = time.monotonic() + 90
                while server.obs.obs is None:
                    if pending.done():
                        pending.result()
                    if time.monotonic() > deadline:
                        raise TimeoutError(
                            "no initial observation on the simulator link"
                        )
                    time.sleep(0.05)
                sample = perception_sample(ep)
                result = compare_objects(sample, truth)
                result["notes"] = sample["notes"]
                result["self_filter"] = check_self_filter(
                    server.embodiment, obs["state"]
                )
                result["sdk_pads"] = ep.tactile()["pads"]
                result["passed"] &= (
                    result["self_filter"]["passed"] and len(result["sdk_pads"]) == 5
                )
                write_json(out / "sdk-perception.json", result)
                if not result["passed"]:
                    raise RuntimeError(
                        f"Single-tube RGB-D or TacMap validation failed. See {out / 'sdk-perception.json'}"
                    )
            finally:
                ep.finish()
            pending.result(timeout=30)
    finally:
        http.close()
