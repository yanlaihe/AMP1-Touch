"""Operator-only SDK gate and measured waypoint trial; no fixture data reaches the agent."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
from threading import Thread
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp

from amp.contracts.server import ServerConfig
from amp.experiments.coffee import COFFEE_HARNESS
from amp.experiments.robodojo.recorder import write_json
from amp.geometry.embodiment import Embodiment
from amp.harnesses._sdk_amp1_basic.robolab_harness.client import Episode
from amp.link.client import LinkClient
from amp.robot_server.app import RobotHTTPServer
from amp.robot_server.core import Server
from amp.robots.capgym.client import pack_frame, rig
from amp.robots.robodojo.client import RoboDojoAdapter, stop_children_at_exit
from amp.robots.robodojo.frames import T_WORLD_ROOT
from amp.robots.robodojo.sharpa_w01 import PRESETS


def sdk_gate(adapter, root, out):
    """Serve one live frame for public read-only SDK checks, then return to direct test control."""
    harness = os.environ.get("AMP_SHARPA_HARNESS", COFFEE_HARNESS)
    cfg = json.loads((Path(__file__).resolve().parents[2] / "harnesses" / harness / "manifest.json").read_text())
    server = Server(ServerConfig(port=0, state_dir=str(root / "sdk-server"), embodiments=("*",),
                                 harness=harness, extra=cfg["server"]["env"]))
    http = RobotHTTPServer(("127.0.0.1", 0), server)
    Thread(target=http.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{http.server_port}"
    spec = adapter.embodiment()
    link = LinkClient(url, client="robodojo", embodiment=spec, robot=adapter.robot_description())
    ep = Episode(worker_url=url)
    result = {}
    try:
        link.hello()
        link.begin_episode(0, task="coffee_station", instruction=adapter.instruction(), max_steps=500, control_dt=.04)
        packet = pack_frame(adapter.observe(), episode=0, step=0, control_dt=.04, max_steps=500,
                            task="coffee_station", instruction=adapter.instruction(),
                            cameras=rig("droid", spec), dof=7, spec=spec)
        with ThreadPoolExecutor(max_workers=1) as pool:
            pending = pool.submit(link.step, *packet)
            try:
                deadline = time.monotonic() + 90
                while server.obs.obs is None:
                    if pending.done():
                        pending.result()
                        raise RuntimeError("SDK link ended before observation")
                    if time.monotonic() > deadline:
                        raise TimeoutError("SDK initial observation timeout")
                    time.sleep(.05)
                result["observation"] = ep.observe()
                hand = ep.ee("right_hand")
                result["pad_frames"] = hand.pad_frames()
                result["posed_pad_frames"] = hand.pad_frames(PRESETS["power"])
                result["pads"] = ep.tactile()["pads"]
                if len(result["pad_frames"]["pads"]) != 5 or len(result["posed_pad_frames"]["pads"]) != 5:
                    raise RuntimeError("pad_frames must return all five right-hand pads")
                if len(result["pads"]) != 5 or not all(p.startswith("right_hand.") for p in result["pads"]):
                    raise RuntimeError("wrong tactile pad identities")
                result["images"] = {}
                for camera in ("cam_head", "cam_right_wrist"):
                    image = ep.rgb(camera)
                    result["images"][camera] = dict(shape=list(image.shape), mean=float(image.mean()),
                                                    minimum=int(image.min()), maximum=int(image.max()))
                    if image.shape != (480, 640, 3) or image.max() == 0:
                        raise RuntimeError(f"invalid or black {camera} image")
                    depth = ep.depth(camera)
                    valid = np.isfinite(depth) & (depth > 0)
                    result["images"][camera]["valid_depth_pixels"] = int(valid.sum())
                    result["images"][camera]["depth_shape"] = list(depth.shape)
                    calibration = result["observation"]["cameras"][camera]
                    expected = (calibration["depth_height"], calibration["depth_width"])
                    if depth.shape != expected or not valid.any():
                        raise RuntimeError(f"invalid or empty {camera} depth")
                result["check_batch"] = ep.check_batch([adapter.observe().q.tolist()])
                if len(result["check_batch"]) != 1 or not isinstance(result["check_batch"][0], dict):
                    raise RuntimeError("check_batch returned an invalid result")
                check = result["check_batch"][0]
                if not (check.get("in_limits") and check.get("reachable") and check.get("collision_free")
                        and check.get("singular") is False):
                    raise RuntimeError(f"SDK rejected initial robot configuration: {check}")
            finally:
                ep.finish()
            pending.result(timeout=30)
    finally:
        http.close()
        write_json(out / "sdk-check.json", result)
    return result


SQUEEZE_N = 0.2  # filtered pad force that ends the close (N)
PAD_GATE_N = 0.05  # gate: thumb and index filtered pad force after closing (N)
SQUEEZE_EXTRA = 4  # further pinch2 increments (1/60 each) after both pads load


def approach_path(tool, arm, start, stop, steps, dt):
    """Precompute a straight TCP segment with a smooth wrist rotation and joint seed."""
    a, b = tool.fk_tcp(start), tool.fk_tcp(stop)
    rotation = Slerp([0, 1], Rotation.from_matrix(np.stack([a[:3, :3], b[:3, :3]])))
    path = [start]
    for fraction in np.linspace(0, 1, steps + 1)[1:]:
        u = fraction ** 2 * (3 - 2 * fraction)
        position = (1 - u) * a[:3, 3] + u * b[:3, 3]
        target = rotation(u).as_matrix()
        seed = (1 - u) * start + u * stop

        def residual(q):
            tcp = tool.fk_tcp(q)
            return np.r_[tcp[:3, 3] - position,
                         .2 * Rotation.from_matrix(tcp[:3, :3] @ target.T).as_rotvec(),
                         .002 * (q - seed)]

        fit = least_squares(residual, path[-1], bounds=(arm.q_min, arm.q_max), max_nfev=80)
        if np.linalg.norm(fit.fun[:6]) > .001 or np.any(
                np.abs(fit.x - path[-1]) > dt * np.asarray(arm.qd_max)):
            raise RuntimeError("Approach violates TCP tolerance or joint velocity limits")
        path.append(fit.x)
    return np.asarray(path[1:])


def recorded_result(out, command_score, result):
    """Use the simulator verdict after the release verification steps."""
    final = json.loads((out / "coffee-score.json").read_text())
    if (not np.isclose(final["score"], 100 * result["score"], atol=1e-4, rtol=0)
            or final["success"] != result["success"]):
        raise RuntimeError("Terminal coffee score disagrees with RoboDojo")
    return dict(result=result, last_command_score=command_score,
                scripted_score=final["score"], task_success=final["success"])


def check_recorded_motion(adapter, out, report):
    """Operator-only preflight for the home-only scene. Read actions, never restore state."""
    import hashlib
    source = Path(os.environ["AMP_C1_CHECK_INPUT"])
    raw = source.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if digest != "ac4e3e89ac4d75ec5abd84b40740310dc5aa0dc0f64c68ccd8108884f3a23f5d":
        raise ValueError("Unexpected operator preflight input")
    actions = [json.loads(line)["action"] for line in raw.splitlines()][1:]
    if len(actions) != 500:
        raise ValueError("Expected a complete control stream")
    report["operator_input_sha256"] = digest
    with (out / "control-steps.jsonl").open() as stream:
        initial = json.loads(stream.readline())
        start_z = initial["coffee_metrics"]["cup_pose"][2][3]
        squeeze = None
        for i, command in enumerate(actions,1):
            if adapter.ended():
                break
            u = np.r_[command["arm_joint_state"],command["ee_joint_state"]]
            if u.shape != (29,) or not np.all(np.isfinite(u)):
                raise ValueError("Invalid control stream")
            adapter.apply(u)
            row = json.loads(stream.readline())
            if row["control_step"] != i or row["physics_last"] != 10*i or row["action"] != command:
                raise RuntimeError("Preflight recording is out of sync")
            metric = row["coffee_metrics"]
            metric = {k:v for k,v in metric.items() if k!="phase"}
            forces = {k:metric["pad_forces_N"][k] for k in ("thumb","index")}
            phase = None
            if squeeze is None and min(forces.values()) > SQUEEZE_N:
                squeeze, phase = i, "squeeze"
            if squeeze is not None and i == squeeze + 2*SQUEEZE_EXTRA:
                if min(forces.values()) <= PAD_GATE_N:
                    raise RuntimeError("Both pads must bear load after closure")
                report["pads_loaded"], phase = forces,"closed"
            rise = metric["cup_pose"][2][3] - start_z
            if ("pads_loaded" in report and not report["grasp_detected"] and
                    metric["held"] and rise >= .005 and min(forces.values()) > PAD_GATE_N):
                report["grasp_detected"], phase = True,"lift"
            if phase:
                report["phases"].append(dict(phase=phase,control_step=i,rise_m=rise,**metric))
                write_json(out/"sim-check.json",report)
    if not report["grasp_detected"]:
        raise RuntimeError("No confirmed lift with both pads loaded")
    report.update(recorded_result(out, metric["score"], dict(zip(("success", "score"), adapter.success()))))
    report["manipulation"] = "operator joint replay in home-only scene"


def exercise(adapter, out, report):
    root = Path(os.environ["AMP_ROBODOJO_ROOT"])
    poses_file = root / "scripts/coffee_franka/coffee_poses.json"
    poses = json.loads(poses_file.read_text())["poses"]
    report["waypoint_source"] = str(poses_file)
    spec = adapter.embodiment()
    emb = Embodiment(spec, adapter.robot_description()[0])
    tool = emb.tool("right_hand")
    arm = spec.arms[0]
    initial = adapter.observe()
    commanded_hand = np.array(initial.hands["right_hand"], dtype=float, copy=True)
    if not (np.allclose(initial.q, arm.q_home, atol=.01)
            and np.allclose(initial.q, poses["home"]["q"], atol=.01)
            and np.allclose(commanded_hand, poses["home"]["hand_q"], atol=.02)):
        raise RuntimeError("Measured home does not match the arm and hand reset configuration")
    report["phases"] = []
    report["grasp_detected"] = False
    if os.getenv("AMP_C1")=="1" and set(poses)=={"home"}:
        return check_recorded_motion(adapter,out,report)

    def measurement(phase):
        # Recorder truth is read only by this operator program, outside the SDK.
        rows = [json.loads(line) for line in (out / "control-steps.jsonl").read_text().splitlines()]
        row = rows[-1]
        metric = row["coffee_metrics"]
        metric = {k:v for k,v in metric.items() if k!="phase"}
        report["phases"].append(dict(phase=phase, control_step=row["control_step"],
                                     measured_state=row["state"], **metric))
        write_json(out / "sim-check.json", report)
        return metric

    def move(q, hand, steps):
        q0, h0 = adapter.observe().q.copy(), commanded_hand.copy()
        for u in np.linspace(0, 1, steps + 1)[1:]:
            if adapter.ended():
                raise RuntimeError("episode ended during scripted motion")
            blend = u * u * (3 - 2 * u)
            adapter.apply(np.r_[q0 + blend * (np.asarray(q) - q0), h0 + blend * (np.asarray(hand) - h0)])
        commanded_hand[:] = hand

    measurement("observe")
    move(poses["home"]["q"], PRESETS["open"], 20)
    measurement("open_at_home")
    for phase, steps in (("pregrasp", 45), ("grasp", 35)):
        path = approach_path(tool, arm, adapter.observe().q.copy(), np.asarray(poses[phase]["q"]),
                             steps, adapter.control_dt())
        for joints in path:
            if adapter.ended():
                raise RuntimeError("episode ended during approach")
            adapter.apply(np.r_[joints, commanded_hand])
        # The simulator tracks position commands with a delay. Wait for the
        # measured arm before seeding the next path or beginning finger closure.
        target_q = np.asarray(poses[phase]["q"])
        for _ in range(50):
            if np.max(np.abs(adapter.observe().q - target_q)) <= .003:
                break
            adapter.apply(np.r_[target_q, commanded_hand])
        if np.max(np.abs(adapter.observe().q - target_q)) > .003:
            raise RuntimeError(f"arm did not settle at {phase}")
        measurement(phase)
    # Force-limited two-pad squeeze, like the stage-3 cup trials (about 0.3 N per pad withdraws one cup):
    # close from open toward pinch2 in small steps and stop once thumb and index pads both carry load.
    # A full power close drives the calibrated (soft) cup walls inward instead of holding the cup.
    q_hold = np.asarray(poses["grasp"]["q"])
    opened, pinch = np.array(PRESETS["open"]), np.array(PRESETS["pinch2"])
    for k in range(1, 61):
        move(q_hold, opened + (k / 60) * (pinch - opened), 2)
        metric = measurement(f"close_{k:02d}")
        forces = metric["pad_forces_N"]
        if forces["thumb"] > SQUEEZE_N and forces["index"] > SQUEEZE_N:
            break
    else:
        raise RuntimeError("thumb and index pads never both loaded while closing toward pinch2")
    # Then SQUEEZE_EXTRA more increments past first contact, so the hold survives the withdrawal.
    for j in range(1, SQUEEZE_EXTRA + 1):
        move(q_hold, opened + (min(k + j, 60) / 60) * (pinch - opened), 2)
    closed = measurement("closed")
    # Gate criterion (as for the FR3 Duo check): closing loads both thumb and index pads against the cup.
    report["pads_loaded"] = {f: closed["pad_forces_N"][f] for f in ("thumb", "index")}
    if min(report["pads_loaded"].values()) <= PAD_GATE_N:
        raise RuntimeError(f"closing did not load both thumb and index pads above {PAD_GATE_N} N: "
                           f"{report['pads_loaded']}")
    # Straight vertical TCP path, with measured seed at each increment. No task tuning.
    target = tool.fk_tcp(adapter.observe().q).copy()
    start_z = target[2, 3]
    withdrawn = False
    for i in range(1, 25):
        q0 = adapter.observe().q.copy()
        target[2, 3] = start_z + i * .005

        def residual(q):
            T = tool.fk_tcp(q)
            return np.r_[T[:3, 3] - target[:3, 3],
                         Rotation.from_matrix(target[:3, :3] @ T[:3, :3].T).as_rotvec() * .2]

        fit = least_squares(residual, q0, bounds=(arm.q_min, arm.q_max), max_nfev=150)
        if np.linalg.norm(residual(fit.x)[:3]) > .002 or np.linalg.norm(residual(fit.x)[3:]) > .004:
            raise RuntimeError("vertical lift IK failed to reach its target")
        move(fit.x, commanded_hand, 3)
        metric = measurement(f"lift_{i:02d}")
        report["grasp_detected"] |= bool(metric["held"])
        if metric["withdrawn"]:
            withdrawn = True
            break
    if not report["grasp_detected"]:
        raise RuntimeError("the simulator-side grasp check never reported the cup as held during the lift")
    if not withdrawn:
        # The scripted wrap is not a solution of the task; its outcome is recorded, not gated.
        report["manipulation"] = "cup not withdrawn by the scripted lift; placement not attempted"
        move(adapter.observe().q, PRESETS["open"], 25)
        measurement("open")
        report["result"] = dict(zip(("success", "score"), adapter.success()))
        report["scripted_score"] = measurement("terminal")["score"]
        return
    # Independent IK endpoints can be reachable without ever turning the cup.
    # Predict the release orientation using the measured post-lift grasp transform.
    tcp = T_WORLD_ROOT @ tool.fk_tcp(adapter.observe().q)
    end = T_WORLD_ROOT @ tool.fk_tcp(np.asarray(poses["place"]["q"]))
    predicted = end @ np.linalg.solve(tcp, np.asarray(metric["cup_pose"]))
    report["predicted_release_tilt_deg"] = float(np.degrees(np.arccos(np.clip(-predicted[2, 2], -1, 1))))
    if report["predicted_release_tilt_deg"] >= 15:
        report["manipulation"] = "withdrawn; stored placement would leave cup tilted or inverted"
        report["scripted_score"] = measurement("terminal")["score"]
        report["result"] = dict(zip(("success", "score"), adapter.success()))
        return
    for phase, steps in (("preplace", 65), ("place", 45)):
        move(poses[phase]["q"], commanded_hand, steps)
        measurement(phase)
    try:
        move(adapter.observe().q, PRESETS["open"], 25)
    except RuntimeError:
        if not adapter.ended() or measurement("open_terminal")["score"] != 100:
            raise
    measurement("open")
    if adapter.ended():
        report["retreat"] = "not executed: evaluator ended early at success"
    else:
        move(poses["preplace"]["q"], PRESETS["open"], 35)
        measurement("retreat")
    report["result"] = dict(zip(("success", "score"), adapter.success()))
    report["scripted_score"] = measurement("terminal")["score"]
    report["manipulation"] = "scripted pick and place completed; see scripted_score"


def main():
    root, out = Path(os.environ["AMP_SIM_CHECK_ROOT"]), Path(os.environ["AMP_INSERT_ARCHIVE"])
    out.mkdir(parents=True, exist_ok=True)
    report = dict(passed=False, task="coffee_station", model_calls=0, seed=0, phases=[])
    adapter = None
    stop_children_at_exit()
    try:
        adapter = RoboDojoAdapter(robodojo_root=os.environ["AMP_ROBODOJO_ROOT"],
            xpl_python=os.environ["AMP_ROBODOJO_XPL_PYTHON"], overlay_root=root / "sim-check-overlay",
            gpu=int(os.environ["AMP_INSERT_GPU"]), port=int(os.environ["AMP_INSERT_PORT"]))
        adapter.load("coffee_station")
        adapter.reset(0)
        report["sdk"] = sdk_gate(adapter, root, out)
        exercise(adapter, out, report)
        report["gate_scope"] = "interface, reset, perception, pad loading and grasp detection"
        report.setdefault("task_success", report["scripted_score"] == 100)
        report["passed"] = True
    except Exception as exc:
        if (out / "sdk-check.json").exists():
            report["sdk"] = json.loads((out / "sdk-check.json").read_text())
        report["reason"] = f"{type(exc).__name__}: {exc}"
        print(report["reason"], flush=True)
    finally:
        if adapter is not None:
            adapter.close()
        write_json(out / "sim-check.json", report)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
