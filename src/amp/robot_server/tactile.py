#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Frame-aligned tactile storage and bounded temporal history under the observation lock."""

from __future__ import annotations

from collections import deque
from dataclasses import replace
import math

import numpy as np

from amp.contracts.tactile import TIMING, TactileFrame
from amp.link import wire
from amp.robot_server.errors import HTTPError, NotFound

# parse_plan has no waypoint-count limit, but final t <= 60 s per arm.
# multi._attempt can serialize both arms: 120 s + SETTLE_S (0.3 s, rounded
# to control steps). 132 s covers that chunk + 10 s, including rounding.
# TacMap: 132 s * 250 Hz * 10 pads * (3+3+1) float32 = 8.81 MiB of channels.
# Three masks + int64/float32/float32 timing add 5.98 MiB. One 4x4 float32
# pad pose per control frame (25 Hz) adds 2.01 MiB, ~16.8 MiB total payload.
# Raw RoboDojo uses ~8.94 MiB. Optical arrays stay in latest. Cap the actual
# array payload for larger layouts and the window count for empty frames.
HISTORY_SECONDS = 132.
MAX_HISTORY_BYTES = 32 * 1024**2
MAX_HISTORY_WINDOWS = 1 + int(HISTORY_SECONDS * 250)


class TactileState:
    def __init__(self):
        self.reset()

    def reset(self):
        self.latest: dict[str, TactileFrame] = {}
        self.history = deque()
        self.history_bytes = 0
        self.evicted_through = 0
        self.frame_seq = self.step = 0
        self.sim_time = 0.
        self.last_time = None

    @property
    def present(self):
        return bool(self.latest)

    def ingest(self, frames, *, frame_seq, step, sim_time):
        self.latest = dict(frames)
        self.frame_seq, self.step, self.sim_time = frame_seq, step, sim_time
        if (frames or self.history) and (self.last_time is None or sim_time > self.last_time):
            window, size = {}, 0
            for name, f in frames.items():
                temporal = f.temporal
                keys = temporal.keys() | set(TIMING) if temporal else set()
                arrays = {k: v for k, v in f.arrays.items() if k in keys}
                valid = {k: v for k, v in f.valid.items() if k in temporal}
                pose = f.T_tcp_pad if f.image and temporal.get("force") == (3,) else None
                size += sum(v.nbytes for v in (*arrays.values(), *valid.values()))
                size += pose.nbytes if pose is not None else 0
                if size > MAX_HISTORY_BYTES:
                    break
                window[name] = replace(f, arrays={k: v.copy() for k, v in arrays.items()},
                                       valid={k: v.copy() for k, v in valid.items()},
                                       T_tcp_pad=pose.copy() if pose is not None else None)
            self.history.append((frame_seq, sim_time, window, size))
            self.history_bytes += size
            self.last_time = sim_time
        while self.history and (self.history[0][1] + HISTORY_SECONDS < sim_time
                                or self.history_bytes > MAX_HISTORY_BYTES
                                or len(self.history) > MAX_HISTORY_WINDOWS):
            self.evicted_through, _, _, size = self.history.popleft()
            self.history_bytes -= size

    def metadata(self):
        return {name: {"seq": self.frame_seq, **f.metadata()} for name, f in self.latest.items()}

    def arrays(self, history_s=0., pad=None, *, chunk=None):
        """ep.tactile returns current spatial arrays and raw temporal samples for history_s or chunk."""
        if not math.isfinite(history_s) or history_s < 0:
            raise ValueError("history_s must be finite and nonnegative")
        windows = self.history
        if chunk is not None:
            first, last = chunk["frame_seq_range"]
            windows = [] if first is None else [w for w in windows if first <= w[0] <= last]
        layouts = {}
        if chunk is not None:
            for _, _, frames, _ in windows:
                layouts.update(frames)
        names = layouts if layouts else self.latest
        pads = [p for p in names if pad is None or p == pad or p.split(".")[0] == pad]
        layouts.update(self.latest)
        if layouts and (history_s or chunk is not None) and not any(layouts[p].temporal for p in pads or layouts):
            raise ValueError("image tactile retains the current frame only; physics history is archived offline")
        if chunk is not None and first is not None and first <= self.evicted_through:
            raise HTTPError(410, "tactile chunk samples evicted from history")
        if pad is not None and not pads:
            raise NotFound(f"no tactile pad {pad!r}")
        result = flat_reading(self.latest, pads, layouts=layouts)
        result.update(frame_seq=self.frame_seq, step=self.step, sim_time=self.sim_time,
                      physics_step=int(result["sample_steps"][-1]) if len(result["sample_steps"]) else None,
                      control_step=self.step, history=[])
        if chunk is not None:
            result.update({k: chunk[k] for k in ("chunk_id", "frame_seq_range", "sim_time_range_s")})
            for seq, time_s, frames, _ in windows:
                item = flat_reading(frames, pads, spatial=False, layouts=layouts)
                item["frame_seq"] = seq
                item["t_rel_s"] += np.float32(time_s - self.sim_time)
                result["history"].append(item)
        elif history_s:
            seconds = min(float(history_s), 10.)
            result["history_s"] = seconds
            for _, time_s, frames, _ in self.history:
                # Legacy force timestamps allow up to 1 us of positive roundoff.
                if time_s + 1e-6 < self.sim_time - seconds:
                    continue
                item = flat_reading(frames, pads, spatial=False, layouts=layouts)
                item["t_rel_s"] = item["t_rel_s"] + np.float32(time_s - self.sim_time)
                keep = item["t_rel_s"] > -seconds
                if not keep.any():
                    continue
                for key, value in item.items():
                    if isinstance(value, np.ndarray):
                        item[key] = value[keep]
                item["valid"] = {k: v[keep] for k, v in item["valid"].items()}
                result["history"].append(item)
        return result


def flat_reading(frames, pads, *, spatial=True, layouts=None):
    """Stack physics samples on (N,P,...) and current spatial values on (P,...)."""
    layouts = {**(layouts or {}), **frames}
    selected = [frames[p] for p in pads if p in frames and frames[p].arrays]
    # An isolated bad pad can have an empty clock. Use a sampled pad's clock
    # so that its healthy neighbors still contribute every physics sample.
    clock = next((f for f in selected if f.spec and f.temporal and len(f.arrays["t_rel_s"])),
                 selected[0] if selected else TactileFrame())
    times = clock.arrays.get("t_rel_s", np.empty(0, np.float32))
    n = len(times)
    result = {"pads": pads, "t_rel_s": times.copy(), "valid": {},
              "available": any(frames[p].available for p in pads if p in frames),
              "reason": {p: frames[p].reason if p in frames else "no_tactile_data" for p in pads},
              "sample_steps": clock.arrays.get("sample_steps", np.empty(0, np.int64)).copy(),
              "sample_dt_s": clock.arrays.get("sample_dt_s", np.empty(0, np.float32)).copy()}
    temporal, shapes, dtypes = {}, {}, {}
    for f in [layouts[p] for p in pads if p in layouts] or [clock]:
        temporal.update(f.temporal)
        if spatial:
            shapes.update(f.spatial)
        if f.spec:
            dtypes.update({k: c["dtype"] for k, c in f.spec.channels.items()})
    aligned = {p for p in pads if p in frames and np.array_equal(frames[p].arrays.get("t_rel_s"), times)
               and (not frames[p].image or all(np.array_equal(frames[p].arrays.get(k), result[k])
                                               for k in ("sample_steps", "sample_dt_s")))}
    for key, tail in {**temporal, **shapes}.items():
        lead = (n,) if key in temporal else ()
        values, masks = [], []
        for p in pads[:1] if key == "wrist_wrench_tcp" else pads:
            f = frames.get(p)
            if f is not None and key in f.arrays and (not lead or p in aligned):
                values.append(f.arrays[key])
                masks.append(f.valid[key])
            else:
                dtype = np.dtype(dtypes.get(key, "float32"))
                values.append(np.full(lead + tail, np.nan if dtype.kind == "f" else 0, dtype))
                masks.append(np.zeros(lead, bool))
        if key == "wrist_wrench_tcp":
            result[key] = values[0] if values else np.full((n, 6), np.nan, np.float32)
            result["valid"][key] = masks[0] if masks else np.zeros(n, bool)
        else:
            axis = len(lead)
            result[key] = np.stack(values, axis=axis) if values else np.empty(lead + (0,) + tail, np.float32)
            result["valid"][key] = np.stack(masks, axis=axis) if masks else np.zeros(lead + (0,), bool)
    if temporal.get("force") == (3,):
        _add_hand_force(result, frames, layouts)
    if spatial:
        result["pad_to_tcp"] = np.asarray([frames[p].T_tcp_pad if p in frames and
            frames[p].T_tcp_pad is not None else np.full((4, 4), np.nan) for p in pads], np.float32).reshape(-1, 4, 4)
        result["valid"]["pad_to_tcp"] = np.isfinite(result["pad_to_tcp"]).all(axis=(1, 2))
    return result


def _add_hand_force(result: dict, frames: dict, layouts: dict) -> None:
    """Sum the selected pads in each TCP. An incomplete sum is invalid for that sample."""
    pads = result["pads"]
    n = len(result["t_rel_s"])
    groups = {}
    for i, p in enumerate(pads):
        layout = layouts.get(p)
        if layout and layout.spec and layout.temporal.get("force") == (3,):
            groups.setdefault(layout.spec.end_effector, []).append(i)
    forces = np.zeros((n, len(groups), 3), np.float32)
    valid = np.ones((n, len(groups)), bool)
    for e, indices in enumerate(groups.values()):
        for i in indices:
            f = frames.get(pads[i])
            if "force_tcp" in result and f is not None and "force_tcp" in f.temporal:
                forces[:, e] += result["force_tcp"][:, i]
                valid[:, e] &= result["valid"]["force_tcp"][:, i]
            elif f is None or f.T_tcp_pad is None:
                valid[:, e] = False
            else:
                forces[:, e] += result["force"][:, i] @ f.T_tcp_pad[:3, :3].T
                valid[:, e] &= result["valid"]["force"][:, i]
    forces[~valid] = np.nan
    result.update(hand_force=forces, hand_force_ees=list(groups))
    result["valid"]["hand_force"] = valid


def pack_reading(reading):
    """TLF header metadata and named arrays, including history/<index>/... arrays."""
    arrays = {}

    def header(item, prefix=""):
        meta = {}
        for key, value in item.items():
            if isinstance(value, np.ndarray):
                arrays[prefix + key] = value
            elif key == "valid":
                for channel, mask in value.items():
                    arrays[prefix + "valid/" + channel] = mask
            elif key == "history":
                meta[key] = [header(w, f"history/{i}/") for i, w in enumerate(value)]
            else:
                meta[key] = value
        return meta

    meta = header(reading)
    return wire.pack_frame(meta, arrays)
