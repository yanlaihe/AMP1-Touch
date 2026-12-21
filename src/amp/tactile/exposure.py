#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Whitelist-only raw observations, with strict UTF-8 JSON byte budgets."""
from dataclasses import dataclass, field
import json
from pathlib import Path

import numpy as np

from .corruption import SensorConfig, corrupt
from .model import GLOBAL_UNITS, PAD_COORDINATES, PAD_UNITS, TCP_COORDINATES


def _reject_privileged(value) -> None:
    if isinstance(value, str) and "gt_" in value:
        raise ValueError("gt_ fields are privileged and cannot be exposed")
    if isinstance(value, dict):
        for key, item in value.items():
            _reject_privileged(key)
            _reject_privileged(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            _reject_privileged(item)


@dataclass(frozen=True)
class ExposureSpec:
    pads: tuple = ("left/link7", "left/link8")
    channels: tuple = ("wrench_pad", "wrist_wrench_tcp")
    aggregation: str = "last"
    substeps: int = 10
    control_stride: int = 10
    corruption: SensorConfig = field(default_factory=SensorConfig)
    decimals: int = 6
    max_bytes: int = 65536

    def __post_init__(self):
        _reject_privileged(self.pads)
        _reject_privileged(self.channels)
        object.__setattr__(self, "pads", tuple(self.pads))
        object.__setattr__(self, "channels", tuple(self.channels))
        if isinstance(self.corruption, dict):
            _reject_privileged(self.corruption)
            object.__setattr__(self, "corruption", SensorConfig(**self.corruption))
        if not isinstance(self.corruption, SensorConfig):
            raise ValueError("corruption must be a SensorConfig")
        if (not self.channels or len(set(self.channels)) != len(self.channels)
                or not self.pads or len(set(self.pads)) != len(self.pads)):
            raise ValueError("pads and channels must be nonempty and unique")
        if set(self.channels) - (PAD_UNITS.keys() | GLOBAL_UNITS.keys()):
            raise ValueError("unknown or non-exposable channel")
        if self.aggregation not in ("last", "mean", "window"):
            raise ValueError("aggregation must be last, mean, or window")
        for name in ("substeps", "control_stride", "max_bytes"):
            if type(getattr(self, name)) is not int or getattr(self, name) <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if type(self.decimals) is not int or not 0 <= self.decimals <= 15:
            raise ValueError("decimals must be in [0,15]")
        if self.aggregation == "mean" and set(self.channels) & {
                "contact_points", "contact_count", "contact_truncated", "pad_pose", "pad_to_tcp", "tcp_pose"}:
            raise ValueError("mean is undefined for point identities, counts, and rigid poses; use window")

    @classmethod
    def from_yaml(cls, path: str | Path):
        import yaml

        data = yaml.safe_load(Path(path).read_text())
        _reject_privileged(data)
        return cls(**data)


def _json_value(value, decimals: int):
    if isinstance(value, np.ndarray):
        return _json_value(value.tolist(), decimals)
    if isinstance(value, list):
        return [_json_value(item, decimals) for item in value]
    if isinstance(value, (float, np.floating)):
        return round(float(value), decimals) if np.isfinite(value) else None
    if isinstance(value, np.generic):
        return value.item()
    return value


def encode(payload: dict) -> bytes:
    return json.dumps(payload, ensure_ascii=False, allow_nan=False,
                      separators=(",", ":")).encode("utf-8")


def _expose_prepared(record: dict, step_index: int, spec: ExposureSpec) -> dict:
    arrays, manifest = record["arrays"], record["manifest"]
    _reject_privileged(spec.channels)
    if not 0 <= step_index < len(arrays["step"]):
        raise IndexError("step_index is a zero-based array index")
    if set(spec.pads) - set(manifest["pad_order"]):
        raise ValueError("selected pad is not in this recording")
    start = step_index if spec.aggregation == "last" else max(0, step_index + 1 - spec.substeps)
    selection = slice(start, step_index + 1)
    result = {"step": int(arrays["step"][step_index]),
              "time_s": float(arrays["time_s"][step_index]),
              "aggregation": spec.aggregation,
              "sample_steps": arrays["step"][selection].tolist(),
              "sample_times_s": arrays["time_s"][selection].tolist(),
              "sample_dt_s": arrays["dt"][selection].tolist(),
              "tcp_source": str(arrays["tcp_source"][step_index]), "channels": {}}
    pad_indices = [manifest["pad_order"].index(pad) for pad in spec.pads]
    for name in spec.channels:
        values = arrays[name][selection]
        valid = arrays["valid__" + name][selection]
        reasons = arrays["reason__" + name][selection]
        is_pad = name in PAD_UNITS
        if is_pad:
            values, valid, reasons = values[:, pad_indices], valid[:, pad_indices], reasons[:, pad_indices]
        if spec.aggregation == "last":
            values, valid, reasons = values[-1], valid[-1], reasons[-1]
        elif spec.aggregation == "mean":
            # Missing substeps invalidate the aggregate, never silently nanmean.
            values, complete = np.mean(values, axis=0), np.all(valid, axis=0)
            note = np.any(reasons != "", axis=0)
            reasons = np.where(complete, np.where(note, "includes_approximated_samples", ""),
                               "incomplete_aggregation_window")
            valid = complete
        expanded_valid = np.asarray(valid).reshape(np.shape(valid) + (1,) * (np.ndim(values) - np.ndim(valid)))
        values = np.where(expanded_valid, values, np.nan)
        payload = {"value": _json_value(np.asarray(values), spec.decimals),
                   "valid": np.asarray(valid).tolist(), "reason": np.asarray(reasons).tolist(),
                   "unit": (PAD_UNITS if is_pad else GLOBAL_UNITS)[name],
                   "coordinates": ("TCP_from_pad" if name == "pad_to_tcp" else
                                   "world_from_local" if name in ("pad_pose", "tcp_pose") else
                                   PAD_COORDINATES if is_pad else
                                   "configured gripper; opening=pad-center distance" if name.startswith("gripper_") else TCP_COORDINATES)}
        if is_pad:
            payload["pads"] = list(spec.pads)
        result["channels"][name] = payload
    size = len(encode(result))
    if size > spec.max_bytes:
        raise ValueError(f"exposure is {size} UTF-8 bytes; limit is {spec.max_bytes}")
    return result


def expose(record: dict, step_index: int, spec: ExposureSpec) -> dict:
    """Random access has the same defect history as sequential replay."""
    return _expose_prepared(corrupt(record, spec.corruption), step_index, spec)


def replay(record: dict, spec: ExposureSpec):
    """Apply defects once, then yield at every complete control stride."""
    prepared = corrupt(record, spec.corruption)
    for index in range(spec.control_stride - 1, len(prepared["arrays"]["step"]), spec.control_stride):
        yield _expose_prepared(prepared, index, spec)
