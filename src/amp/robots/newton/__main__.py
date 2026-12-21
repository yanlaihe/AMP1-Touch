"""Connect a trusted local Newton environment plugin to an AMP robot server."""

import argparse
import json
import os
from importlib import import_module

from amp.contracts.feedback import binding
from amp.link.client import DEFAULT_URL, LinkClient
from amp.robots.capgym.client import features, run_benchmark, run_episode


class RecordingLink(LinkClient):
    def __init__(self, adapter, output, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.adapter = adapter
        adapter.archive_root = output

    def end_episode(self, episode, **kwargs):
        try:
            verify = getattr(self.adapter.scene, "verify_terminal", None)
            result = kwargs.get("result")
            if result is not None and verify is not None and kwargs.get("reason") in ("published", "truncated", "terminated", "horizon", "reset"):
                if self.adapter.archive.last != self.adapter.steps:
                    self.adapter.observe()
                result["success"], result["score"] = verify(self.adapter.last_recording)
            self.adapter.finish_recording(kwargs.get("reason"), result)
        except Exception:
            super().end_episode(episode, reason="recording_error", result=None)
            raise
        return super().end_episode(episode, **kwargs)


def serve(adapter, server, output, episodes=1):
    if os.getenv("AMP_C1") == "1":
        cfg = binding()
        if (
            cfg.backend != "newton"
            or cfg.recorder
            or cfg.task not in adapter.catalog
            or cfg.robot != adapter.spec.name
        ):
            raise ValueError("select a registered Newton feedback task for this robot")
        task = adapter.catalog[cfg.task]
        if (
            task.horizon != cfg.horizon
            or task.substeps != cfg.samples
            or abs(task.dt * task.substeps * cfg.control_hz - 1) > 1e-8
            or tuple(c.name for c in adapter.spec.cameras) != cfg.cameras
        ):
            raise ValueError("Newton task disagrees with feedback contract")
        adapter.catalog = {cfg.task: task}
    link = RecordingLink(
        adapter,
        output,
        server,
        client="newton",
        embodiment=adapter.embodiment(),
        robot=adapter.robot_description(),
        features=features(adapter),
    )
    link.hello()
    return run_benchmark(link, adapter, output, episodes_per_task=episodes, adapter_name="newton")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--factory", default="amp.robots.newton.w01:make_adapter")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--task", help="direct SDK mode without the job queue")
    mode.add_argument("--list", action="store_true")
    mode.add_argument("--prepare", metavar="W01_NPZ", help="export robot-only SDK geometry")
    mode.add_argument("--serve", metavar="RESULTS", help="serve AMP jobs and save results here")
    parser.add_argument("--episodes-per-task", type=int, default=1)
    parser.add_argument("--output", default="runs/newton")
    parser.add_argument("--episode", type=int, default=0)
    parser.add_argument("--server", default=DEFAULT_URL)
    args = parser.parse_args()
    if args.prepare:
        from .geometry import prepare

        print(prepare(args.prepare))
        return
    module, attr = args.factory.split(":")
    adapter = getattr(import_module(module), attr)()
    try:
        if args.serve:
            serve(adapter, args.server, args.serve, args.episodes_per_task)
            return
        tasks = adapter.tasks()
        if args.list:
            print(json.dumps(tasks))
            return
        task = next((t for t in tasks if t["name"] == args.task), None)
        if not task or os.getenv("AMP_C1") == "1":
            parser.error("select a task from --list, or use --serve for C feedback")
        adapter.load(args.task)
        link = RecordingLink(
            adapter,
            args.output,
            args.server,
            client="newton",
            embodiment=adapter.embodiment(),
            robot=adapter.robot_description(),
            features=features(adapter),
        )
        adapter.reset(args.episode)
        link.hello()
        print(
            json.dumps(
                run_episode(
                    link,
                    adapter,
                    task=args.task,
                    instruction=task["instruction"],
                    episode=args.episode,
                    max_steps=adapter.horizon(),
                )
            )
        )
    finally:
        adapter.close()


if __name__ == "__main__":
    main()
