"""Seed-0 model-free SDK exercise through the normal HTTP simulator link and official evaluator."""
import argparse
import json
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Thread
import time

from amp.agents.episode import EpisodeClient
from amp.contracts.server import ServerConfig
from amp.experiments.insert_tubes import SHARPA_HARNESS
from amp.experiments.robodojo.recorder import write_json
from amp.harnesses._sdk_amp1_basic.robolab_harness.client import Episode
from amp.link.client import LinkClient
from amp.robot_server.app import RobotHTTPServer
from amp.robot_server.core import Server
from amp.robots.capgym.client import run_episode
from amp.robots.robodojo.client import RoboDojoAdapter, stop_children_at_exit


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--interface", action="store_true", help="exercise public APIs without a task solution")
    interface = parser.parse_args().interface
    root = Path(os.environ["AMP_SIM_CHECK_ROOT"])
    out = Path(os.environ["AMP_INSERT_ARCHIVE"])
    out.mkdir(parents=True, exist_ok=True)
    adapter = RoboDojoAdapter(robodojo_root=os.environ["AMP_ROBODOJO_ROOT"],
        xpl_python=os.environ["AMP_ROBODOJO_XPL_PYTHON"], overlay_root=root / "sim-check-overlay",
        gpu=int(os.environ["AMP_INSERT_GPU"]), port=int(os.environ["AMP_INSERT_PORT"]))
    stop_children_at_exit()
    harness = os.environ.get("AMP_SHARPA_HARNESS", SHARPA_HARNESS)
    env = json.loads((Path(__file__).resolve().parents[2] / "harnesses" / harness /
                      "manifest.json").read_text())["server"]["env"]
    srv = Server(ServerConfig(port=0, state_dir=str(root / "server"), embodiments=("*",),
                             harness=harness, extra=env), echo_log=True)
    http = RobotHTTPServer(("127.0.0.1", 0), srv)
    Thread(target=http.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{http.server_port}"
    single = adapter.franka
    task = (os.environ.get("AMP_INSERT_TASK") or "insert_tube_single") if single else "insert_tubes"
    rgbd = single or harness == SHARPA_HARNESS
    interface = interface or single
    report = {"passed": False, "model_calls": 0, "seed": 0, "task": task}
    try:
        adapter.load(task)
        adapter.reset(0)
        link = LinkClient(url, client="robodojo", embodiment=adapter.embodiment(),
                          robot=adapter.robot_description())
        link.hello()
        if single:
            from amp.experiments.insert_tubes.franka_check import exercise
        elif interface:
            from amp.experiments.insert_tubes.sharpa_interface import exercise
        else:
            from amp.experiments.insert_tubes.sharpa_agent import exercise
        ep = Episode(worker_url=url)
        with ThreadPoolExecutor(max_workers=1) as pool:
            running = pool.submit(run_episode, link, adapter, task=task,
                instruction=adapter.instruction(), max_steps=adapter.horizon())
            try:
                deadline = time.monotonic() + 90
                while srv.obs.obs is None:
                    if running.done():
                        running.result()
                        raise RuntimeError("simulation ended before the first observation")
                    if time.monotonic() >= deadline:
                        raise RuntimeError("timed out waiting for first link observation")
                    time.sleep(.1)
                if interface:
                    first = EpisodeClient(url)
                    status = first.recovery_status()
                    step = first.observe()["step"]
                    first.keepalive()
                    attached = EpisodeClient(url)
                    live = attached.recovery_status()
                    obs = attached.observe()
                    if (not status["session"] or status != live or live["mode"] != "awaiting_plan"
                            or obs["step"] != step or obs["steps_left"] <= 0):
                        raise RuntimeError("robot session or step changed during idle client handoff")
                    report["idle_reattach"] = {"mode": live["mode"], "same_session": True,
                                               "step_before": step, "step_after": obs["step"]}
                report["script_completed"] = (exercise(ep, out, rgbd=rgbd)
                                              if interface else exercise(ep, out))
            except Exception as exc:
                report["agent_error"] = str(exc)
                write_json(out / "agent-error.json", {"error": str(exc), "reply": getattr(exc, "reply", None)})
            finally:
                if not running.done():
                    ep.finish()
            report["result"] = running.result()
            official = adapter.outputs() / "_result.json"
            report["official"] = json.loads(official.read_text())
            with (out / "control-steps.jsonl").open() as stream:
                controls = [json.loads(line) for line in stream]
            final = controls[-1]
            report["terminal_step"] = final["control_step"]
            if interface:
                report["passed"] = bool(report.get("script_completed") and final["control_step"] == adapter.horizon())
                if rgbd and report.get("script_completed"):
                    from amp.experiments.insert_tubes.sharpa_truth import check_self_filter, compare_objects
                    results = json.loads((out / "interface.json").read_text())
                    truth = {row["control_step"]: row for row in controls}
                    comparisons = {}
                    for key in ("initial_objects", "flexed_objects"):
                        sample = results[key]["result"]
                        row = truth[sample["step"]]
                        comparisons[key] = compare_objects(sample, row["gt_objects"])
                        cover = check_self_filter(srv.embodiment, row["state"])
                        comparisons[key]["self_filter"] = cover
                        comparisons[key]["passed"] &= cover["passed"]
                    write_json(out / "object-comparison.json", comparisons)
                    report["passed"] &= all(v["passed"] for v in comparisons.values())
            else:
                if (out / "sdk/lift.json").is_file():
                    step = json.loads((out / "sdk/lift.json").read_text())["step"]
                    initial = controls[0]["gt_objects"]["tube1"]["pose"][2][3]
                    report["tube1_lift_m"] = controls[step]["gt_objects"]["tube1"]["pose"][2][3] - initial
                checks = report["tube1_checks"] = final["gt_official_checks"]["tube1"]
                report["passed"] = bool(report.get("script_completed") and all(checks.values())
                                    and report.get("tube1_lift_m", 0.) >= .025 and report["result"]["score"] >= .2)
    finally:
        adapter.close()
        http.close()
        write_json(out / "sim-check.json", report)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
