"""Read-only monitor. Nothing here drives or restarts a robot."""

import json
import shutil
import subprocess
import time
import zipfile
from pathlib import Path

import numpy as np


def health(run, step, finished, now=None, raw=None):
    root = Path(run) / "episode"
    diag = root / "physics-private"
    warnings = []
    result = {"warnings": warnings, "free_bytes": shutil.disk_usage(run).free}
    if result["free_bytes"] < 2 * 1024**3:
        warnings.append("disk_low")
    try:
        ram = Path("/proc/meminfo").read_text().split("MemAvailable:")[1].split()[0]
        result["available_bytes"] = int(ram) * 1024
        if int(ram) < 2 * 1024**2:
            warnings.append("ram_low")
        gpu = subprocess.run(
            ["nvidia-smi", "--query-gpu=memory.free", "--format=csv,noheader,nounits"],
            capture_output=True,
            text=True,
            timeout=2,
            check=True,
        )
        result["gpu_free_MiB"] = list(map(int, gpu.stdout.split()))
        if result["gpu_free_MiB"][0] < 1024:
            warnings.append("gpu_memory_low")
    except (OSError, ValueError, IndexError, subprocess.SubprocessError):
        result["resources_incomplete"] = True
    if raw is not None:
        logs = list(
            Path(raw).glob("_node/slots/*/server/episodes/*/trace/server.jsonl")
        )
        if logs:
            try:
                latest = max(logs, key=lambda x: x.stat().st_mtime)
                with latest.open("rb") as f:
                    f.seek(max(0, latest.stat().st_size - 262144))
                    entries = f.read().splitlines(keepends=True)
                periods = []
                for line in entries:
                    if b"server.control" not in line or not line.endswith(b"\n"):
                        continue
                    try:
                        item = json.loads(line)
                    except ValueError:
                        continue
                    data = item.get("data", {})
                    if (
                        data.get("state") in ("observed", "terminal")
                        and "dispatched_s" in data
                    ):
                        periods.append(data["dispatched_s"] - data["ready_s"])
                if periods:
                    result["last_ready_dispatch_ms"] = periods[-1] * 1e3
                    if len(periods) >= 3 and min(periods[-3:]) > 0.04:
                        warnings.append("three_dispatches_over_40ms")
                if not finished and time.time() - latest.stat().st_mtime > 600:
                    warnings.append("no_server_activity_600s")
            except (OSError, TypeError, KeyError):
                warnings.append("trace_unavailable")
    if step:
        path = root / "tacmap" / f"{step * 10:06d}.npz"
        if not path.exists():
            warnings.append("sensor_lag")
        else:
            try:
                with np.load(path, allow_pickle=False) as z:
                    for name in ("thumb", "index", "middle", "ring", "pinky"):
                        key = "right_hand." + name + "/"
                        if not np.array_equal(
                            z[key + "sample_steps"],
                            np.arange(step * 10 - 9, step * 10 + 1),
                        ):
                            warnings.append(name + "_clock")
                        if z[key + "loaded"][-1] and not z[key + "tacmap"].any():
                            warnings.append(name + "_loaded_black_frame")
                        for field in (
                            "force",
                            "force_tcp",
                            "in_contact",
                            "depth",
                            "tacmap",
                            "loaded",
                        ):
                            if (
                                not z[key + field + "_valid"].all()
                                or not np.isfinite(z[key + field]).all()
                            ):
                                warnings.append(name + "_" + field + "_invalid")
            except (
                OSError,
                ValueError,
                KeyError,
                IndexError,
                EOFError,
                zipfile.BadZipFile,
            ):
                warnings.append("sensor_frame_unreadable")
        if not (diag / f"{step * 10:06d}.z").exists() or (diag / "error.json").exists():
            warnings.append("ledger_incomplete")
        if finished:
            for name in [
                "contact-audit.json",
                "video.mp4",
                "control-summary.json",
                "tactile-analysis.html",
                "performance.json",
            ]:
                if not (run / name).is_file():
                    warnings.append("missing_" + name)
    return result
