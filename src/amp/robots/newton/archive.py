"""Operator-only episode evidence. Keep a committed prefix even after an interrupted solve."""

import json
import shutil
import subprocess
from pathlib import Path
from uuid import uuid4

import numpy as np
from PIL import Image, ImageDraw


class Archive:
    def __init__(self, root, task, episode, spec):
        if not shutil.which("ffmpeg"):
            raise RuntimeError("Newton operation video requires ffmpeg")
        self.path = Path(root) / "recordings" / task.name / f"{episode}-{uuid4().hex}"
        self.path.mkdir(parents=True)
        self.last = -1
        self.movie = None
        self.dt = task.dt * task.substeps
        self.task = task
        self.episode = episode
        self.cameras = [c.name for c in spec.cameras]
        self.write(
            "manifest",
            {
                "task": task.name,
                "episode": episode,
                "instruction": task.instruction,
                "robot": spec.to_dict(),
                "physics_dt": task.dt,
                "substeps": task.substeps,
                "horizon": task.horizon,
            },
        )

    def write(self, name, record):
        tmp = self.path / (name + ".tmp")
        tmp.write_text(json.dumps(record, allow_nan=False, indent=2))
        tmp.replace(self.path / (name + ".json"))

    def event(self, **row):
        with (self.path / "control-steps.jsonl").open("a") as f:
            print(json.dumps(row, allow_nan=False), file=f)

    def record(self, step, frame, target):
        if self.last == step:
            return
        if step != self.last + 1:
            raise RuntimeError("missing Newton observation")
        arrays = {"q": frame.q, "target": np.array([]) if target is None else target}
        for k, v in frame.hands.items():
            arrays["hand." + k] = v
        for k, v in frame.ee.items():
            arrays["ee." + k] = np.concatenate(v)
        for k, v in frame.tip_poses.items():
            arrays["tip." + k] = v
        for k, pad in frame.tactile.items():
            for key, v in pad.arrays.items():
                arrays[k + "." + key] = v
            for key, v in pad.valid.items():
                arrays[k + ".valid." + key] = v
            if pad.T_tcp_pad is not None:
                arrays[k + ".T_tcp_pad"] = pad.T_tcp_pad
        for k, cam in frame.cameras.items():
            arrays[k + ".rgb"] = cam.rgb
            if cam.depth is not None:
                arrays[k + ".depth"] = cam.depth
            arrays[k + ".K"] = cam.K
            arrays[k + ".T_root_cam"] = cam.T_root_cam
        filename = f"{step:06d}.npz"
        tmp = self.path / "frame.tmp"
        with tmp.open("wb") as stream:
            np.savez_compressed(stream, **arrays)
        tmp.replace(self.path / filename)
        self.event(
            control_step=step,
            physics_last=step * self.task.substeps,
            sim_time=step * self.dt,
            frame=filename,
            action=None if target is None else target.tolist(),
        )
        self.last = step
        if self.cameras:
            self.video(frame)

    def video(self, frame):
        views = []
        for k in self.cameras:
            im = Image.fromarray(frame.cameras[k].rgb).convert("RGB")
            draw = ImageDraw.Draw(im)
            label = {"cam_head": "Main", "cam_right_wrist": "Wrist"}.get(k, k)
            draw.text((10, 8), label, fill="white", stroke_width=2, stroke_fill="black", font_size=20)
            views.append(im)
        size = (sum(im.width for im in views), max(im.height for im in views))
        canvas = Image.new("RGB", size)
        x = 0
        for im in views:
            canvas.paste(im, (x, 0))
            x += im.width
        if self.movie is None:
            self.size = size
            self.movie = subprocess.Popen(
                [
                    "ffmpeg",
                    "-loglevel",
                    "error",
                    "-nostdin",
                    "-f",
                    "rawvideo",
                    "-pixel_format",
                    "rgb24",
                    "-video_size",
                    f"{size[0]}x{size[1]}",
                    "-framerate",
                    str(1 / self.dt),
                    "-i",
                    "pipe:0",
                    "-vf",
                    "pad=ceil(iw/2)*2:ceil(ih/2)*2",
                    "-c:v",
                    "libx264",
                    "-threads",
                    "2",
                    "-pix_fmt",
                    "yuv420p",
                    "-movflags",
                    "+faststart",
                    str(self.path / "recording.mp4"),
                ],
                stdin=subprocess.PIPE,
            )
        if size != self.size:
            raise RuntimeError("camera size changed during episode")
        self.movie.stdin.write(canvas.tobytes())

    def finish(self, reason, result):
        if self.movie is not None:
            try:
                self.movie.stdin.close()
            finally:
                code = self.movie.wait()
            if code:
                raise RuntimeError("ffmpeg failed, raw frames retained")
            (self.path / "recording.mp4").replace(self.path / "operation.mp4")
        if result is not None and self.last != result["steps"]:
            raise RuntimeError("terminal observation missing")
        self.write("end", {"reason": reason, "result": result, "last_frame": self.last})
