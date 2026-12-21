#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Typed tactile frames and the single validation boundary for incoming sensor arrays."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import re

import numpy as np

from amp.contracts.embodiment import TactileSpec

TEMPORAL = {"wrench_pad": (6,), "wrist_wrench_tcp": (6,), "contact_count": ()}
SPATIAL = {"pressure": (18, 12), "shear_field": (18, 12, 2),
           "indentation": (18, 12), "marker_disp": (7, 5, 2),
           "contact_points": (32, 9), "contact_truncated": (), "off_face_force": (3,)}
MAX_SAMPLES = 2500
MAX_CHANNEL_ELEMENTS = 4_000_000
TIMING = ("t_rel_s", "sample_steps", "sample_dt_s")


def validate_image_layout(channels):
    """Typed channels declare the shape of one sample, including () for a temporal scalar."""
    if not channels or len(channels) > 32:
        raise ValueError("image tactile needs 1..32 channels")
    for name, channel in channels.items():
        shape = channel.get("shape")
        temporal = channel.get("temporal", False)
        if type(temporal) is not bool:
            raise ValueError(f"tactile {name}: temporal must be boolean")
        if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", name) or name in TEMPORAL or name in (
                *TIMING, "hand_force", "hand_force_ees"):
            raise ValueError("invalid image tactile channel name")
        if not isinstance(shape, (tuple, list)) or (not temporal and not shape) or any(
                type(n) is not int or n < 1 for n in shape) or math.prod(shape) > MAX_CHANNEL_ELEMENTS:
            raise ValueError("invalid image tactile channel shape")
        if channel.get("dtype") not in ("uint8", "float32") or not channel.get("unit") or not channel.get("frame"):
            raise ValueError("image tactile needs dtype, unit and frame")


def spatial_shapes(spec=None) -> dict:
    if spec is not None and any("dtype" in c for c in spec.channels.values()):
        return {k: tuple(c["shape"]) for k, c in spec.channels.items() if not c.get("temporal")}
    if spec is None:
        return dict(SPATIAL)
    return {**SPATIAL, "pressure": spec.grid, "shear_field": (*spec.grid, 2),
            "indentation": spec.grid, "marker_disp": (*spec.markers, 2),
            "contact_points": (spec.max_contacts, 9)}


def channel_layout(grid=(18, 12), markers=(7, 5), max_contacts=32) -> dict:
    """Shapes exclude the pad axis; N is the number of physics samples in the frame."""
    spatial = {**SPATIAL, "pressure": grid, "shear_field": (*grid, 2), "indentation": grid,
               "marker_disp": (*markers, 2), "contact_points": (max_contacts, 9)}
    units = {"wrench_pad": "N,N,N,N*m,N*m,N*m", "wrist_wrench_tcp": "N,N,N,N*m,N*m,N*m",
             "pressure": "N/cell", "shear_field": "N/cell", "indentation": "m",
             "marker_disp": "m", "contact_points": "m,m,m,N,N,N,m,bool,bool",
             "contact_count": "count", "contact_truncated": "count", "off_face_force": "N"}
    return {name: {"shape": (("N",) + tail if name in TEMPORAL else tail),
                   "unit": units[name], "frame": "tcp" if name == "wrist_wrench_tcp" else "pad"}
            for name, tail in {**TEMPORAL, **spatial}.items()}


@dataclass
class TactileFrame:
    """One pad: small frame metadata, named arrays, and per-channel boolean masks."""

    available: bool = False
    reason: str | None = "no_tactile_data"
    T_tcp_pad: np.ndarray | None = None
    arrays: dict[str, np.ndarray] = field(default_factory=dict)
    valid: dict[str, np.ndarray] = field(default_factory=dict)
    spatial: dict[str, tuple] = field(default_factory=spatial_shapes)
    image: bool = False
    spec: TactileSpec | None = None

    @property
    def temporal(self) -> dict:
        if not self.image:
            return TEMPORAL
        if self.spec is None:
            return {}
        return {k: c["shape"] for k, c in self.spec.channels.items() if c.get("temporal")}

    def metadata(self) -> dict:
        return {**({"format": "image"} if self.image else {}),
                "available": self.available, "reason": self.reason,
                "T_tcp_pad": None if self.T_tcp_pad is None else self.T_tcp_pad.tolist()}


def _declared_frame(available, reason, T, arrays, valid, spec, spatial) -> TactileFrame:
    out, masks = {}, {}
    unknown = set(arrays) - set(spec.channels) - set(TIMING)
    if unknown:
        raise ValueError(f"undeclared tactile channels: {sorted(unknown)}")
    limit = MAX_SAMPLES if any(c.get("temporal") for c in spec.channels.values()) else 1
    for key, dtype in (("t_rel_s", np.float32), ("sample_steps", np.int64), ("sample_dt_s", np.float32)):
        value = np.asarray(arrays.get(key, []))
        kinds = "iu" if key == "sample_steps" else "f"
        if value.ndim != 1 or value.size > limit or (value.size and value.dtype.kind not in kinds):
            raise ValueError(f"invalid tactile {key}")
        with np.errstate(over="ignore"):
            out[key] = value.astype(dtype)
        if not np.isfinite(out[key]).all():
            raise ValueError(f"nonfinite tactile {key}")
    if (np.any(out['t_rel_s'] > 0) or np.any(out['sample_steps'] < 0)
            or np.any(out['sample_dt_s'] <= 0) or np.any(np.diff(out['t_rel_s']) < 0)
            or np.any(np.diff(out['sample_steps']) <= 0)):
        raise ValueError("invalid image tactile sample timing")
    if len({len(out[k]) for k in TIMING}) != 1:
        raise ValueError("image tactile timestamps disagree")
    n = len(out["t_rel_s"])
    for key, channel in spec.channels.items():
        lead = (n,) if channel.get("temporal") else ()
        shape = lead + channel["shape"]
        dtype = np.dtype(channel["dtype"])
        if math.prod(shape) > MAX_CHANNEL_ELEMENTS:
            raise ValueError(f"tactile {key} exceeds channel element limit")
        value = np.asarray(arrays[key]) if key in arrays else np.zeros(shape, dtype)
        mask = np.asarray(valid[key]) if key in valid else np.zeros(lead, bool)
        # TLF encodes a scalar as a one-element array.
        if not lead and mask.size == 1:
            mask = mask.reshape(())
        if value.shape != shape or value.dtype != dtype or mask.dtype.kind != "b" or mask.shape != lead:
            raise ValueError(f"invalid tactile {key} shape or dtype (expected {shape}, {dtype}, mask {lead})")
        finite = np.isfinite(value).reshape(lead + (math.prod(channel["shape"]),)).all(-1)
        if np.any(mask & ~finite):
            raise ValueError(f"nonfinite valid tactile {key}")
        out[key] = value.copy()
        masks[key] = np.asarray(mask & (available and key in arrays))
    return TactileFrame(available, reason, T, out, masks, spatial, True, spec)


def parse_frame(name: str, meta: dict, arrays: dict, valid: dict, spec=None) -> TactileFrame:
    """Validate once at link ingress; callers isolate ValueError to this pad."""
    spatial = spatial_shapes(spec)
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_.-]*", name):
        raise ValueError("invalid tactile pad name")
    if not isinstance(meta, dict) or type(meta.get("available")) is not bool:
        raise ValueError("tactile metadata needs available")
    reason = meta.get("reason")
    if reason is not None and (not isinstance(reason, str) or len(reason) > 1024):
        raise ValueError("invalid tactile reason")
    T = meta.get("T_tcp_pad")
    if T is not None:
        T = np.asarray(T, dtype=np.float32)
        if T.shape != (4, 4) or not np.isfinite(T).all() or not np.allclose(T[3], [0, 0, 0, 1]) \
                or not np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-5) \
                or not np.isclose(np.linalg.det(T[:3, :3]), 1., atol=1e-5):
            raise ValueError("T_tcp_pad must be a rigid 4x4 pose")
    if spec is not None and any("dtype" in c for c in spec.channels.values()):
        return _declared_frame(meta["available"], reason, T, arrays, valid, spec, spatial)
    if meta.get("format") == "image":
        raise ValueError("image tactile requires a declared channel layout")
    if not arrays and not meta["available"]:
        return TactileFrame(False, reason, T, spatial=spatial)
    times = np.asarray(arrays.get("t_rel_s"))
    if times.dtype.kind != "f" or times.ndim != 1 or len(times) > MAX_SAMPLES \
            or not np.isfinite(times).all() or np.any(times > 1e-6) or np.any(np.diff(times) < 0):
        raise ValueError("invalid tactile t_rel_s")
    n = len(times)
    for key in spatial:
        if key in arrays and not spatial[key]:
            arrays[key] = np.asarray(arrays[key]).reshape(())
        if key in valid:
            valid[key] = np.asarray(valid[key]).reshape(())
    out = {"t_rel_s": times.astype(np.float32)}
    for key, kind, dtype in (("sample_steps", "iu", np.int64), ("sample_dt_s", "f", np.float32)):
        v = np.asarray(arrays.get(key))
        if v.shape != (n,) or v.dtype.kind not in kind or not np.isfinite(v).all():
            raise ValueError(f"invalid tactile {key}")
        if np.any(v <= 0) or (key == "sample_steps" and np.any(np.diff(v) <= 0)):
            raise ValueError(f"invalid tactile {key} order or duration")
        out[key] = v.astype(dtype)
    masks = {}
    missing = []
    for key, tail in {**TEMPORAL, **spatial}.items():
        lead = (n,) if key in TEMPORAL else ()
        if key not in arrays or key not in valid:
            missing.append(key)
        value = np.asarray(arrays.get(key, np.full(lead + tail, np.nan, np.float32)))
        mask = np.asarray(valid.get(key, np.zeros(lead, bool)))
        if value.dtype.kind != "f" or value.shape != lead + tail or mask.dtype.kind != "b" or mask.shape != lead:
            raise ValueError(f"invalid tactile {key} shape or dtype")
        finite = np.isfinite(value).reshape(lead + (int(np.prod(tail)) if tail else 1,)).all(-1)
        if np.isinf(value).any() or (key != "contact_points" and np.any(mask & ~finite)):
            raise ValueError(f"nonfinite valid tactile {key}")
        masks[key] = mask.copy() if meta["available"] else np.zeros(lead, bool)
        out[key] = np.where(masks[key].reshape(lead + (1,) * len(tail)), value, np.nan).astype(np.float32)
    if missing:
        reason = "; ".join(filter(None, (reason, "missing_channel: " + ", ".join(missing))))
    return TactileFrame(meta["available"], reason, T, out, masks, spatial)


def unpack_tactile(metadata: dict, blobs: dict, specs=()) -> dict[str, TactileFrame]:
    """Malformed tactile data never invalidates a camera observation."""
    result = {}
    declared = {p.name: p for p in specs}
    if not isinstance(metadata, dict):
        return {"unavailable": TactileFrame(reason="invalid_tactile_data: expected pad mapping")}
    for name, meta in metadata.items():
        prefix = f"tactile/{name}/"
        arrays = {k[len(prefix):]: v for k, v in blobs.items()
                  if k.startswith(prefix) and not k[len(prefix):].startswith("valid/")}
        valid = {k[len(prefix + 'valid/'):]: v for k, v in blobs.items()
                 if k.startswith(prefix + "valid/")}
        try:
            result[name] = parse_frame(name, meta, arrays, valid, declared.get(name))
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            spec = declared.get(name)
            reason = f"invalid_tactile_data: {exc}"
            if spec is not None and any("dtype" in c for c in spec.channels.values()):
                result[name] = parse_frame(name, {"available": False, "reason": reason}, {}, {}, spec)
            else:
                result[name] = TactileFrame(reason=reason, spatial=spatial_shapes(spec))
    return result
