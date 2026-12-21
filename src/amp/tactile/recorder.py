#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Lossless float64 recording and deterministic reconstruction from raw JSONL."""
import hashlib
import json
from pathlib import Path
import platform
import subprocess

import numpy as np

from .config import TactileConfig
from .model import GLOBAL_UNITS, PAD_UNITS, compute_step

SCHEMA_VERSION = 1


def source_revision() -> str:
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=Path(__file__).parent,
            text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        return "unavailable"


def runtime_environment() -> dict:
    return {"numpy_version": np.__version__, "python_version": platform.python_version(),
            "platform": platform.platform()}


class Recorder:
    """Accumulate selected physics steps; preserve validity separately from NaNs."""

    def __init__(self, config: TactileConfig | None = None):
        self.config = config or TactileConfig()
        self.samples = []

    def append(self, row: dict) -> None:
        if self.samples and row["step"] <= self.samples[-1]["step"]:
            raise ValueError("steps must be strictly increasing")
        self.samples.append(compute_step(row, self.config))

    def arrays(self) -> dict:
        if not self.samples:
            raise ValueError("cannot write an empty recording")
        result = {key: np.asarray([s[key] for s in self.samples])
                  for key in ("step", "time_s", "dt", "phase", "tcp_source")}
        for name in PAD_UNITS:
            for group, prefix in (("values", ""), ("valid", "valid__"), ("reason", "reason__")):
                result[prefix + name] = np.asarray([
                    [s["pads"][pad][group][name] for pad in self.config.pads]
                    for s in self.samples])
        result["torque_anchor_position"] = np.asarray([
            [s["pads"][p]["torque_anchor_position"] for p in self.config.pads]
            for s in self.samples])
        for name in GLOBAL_UNITS:
            for group, prefix in (("values", ""), ("valid", "valid__"), ("reason", "reason__")):
                result[prefix + name] = np.asarray([s[group][name] for s in self.samples])
        result["joint_positions_json"] = np.asarray([
            json.dumps(s["joint_positions"], sort_keys=True) for s in self.samples])
        gt_names = sorted({key for s in self.samples for key in s["gt"]})
        for key in gt_names:
            result[key] = np.asarray([json.dumps(s["gt"].get(key), sort_keys=True)
                                      for s in self.samples])
        return result

    def write(self, trial_dir: str | Path, *, overwrite: bool = False,
              comparison: str = "not_compared") -> dict:
        directory = Path(trial_dir)
        directory.mkdir(parents=True, exist_ok=True)
        archive = directory / "fingertip.npz"
        manifest_path = directory / "fingertip-manifest.json"
        if not overwrite and (archive.exists() or manifest_path.exists()):
            raise FileExistsError("refusing to overwrite fingertip output")
        arrays = self.arrays()
        manifest = {
            "schema_version": SCHEMA_VERSION, "model": "gaussian_spread_v1",
            "config": self.config.to_dict(), "config_sha256": self.config.sha256,
            "source_commit": source_revision(),
            "recording_environment": runtime_environment(),
            "source_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in sorted(Path(__file__).parent.glob("*.py"))},
            "pad_order": list(self.config.pads),
            "coordinates": {"origin": "center_of_active_face", "u": "distal",
                            "v": "n_cross_u", "n": "into_grasp_gap",
                            "force": "on_pad; Fn compression-positive",
                            "moment": "right-handed r cross f using physical Fn=-reported_Fn",
                            "wrist": "right-handed TCP force and moment; configured pair only"},
            "channels": {**PAD_UNITS, **GLOBAL_UNITS},
            "shapes": {k: list(v.shape) for k, v in arrays.items()},
            "dtypes": {k: str(v.dtype) for k, v in arrays.items()},
            "gt_fields": sorted(k for k in arrays if k.startswith("gt_")),
            "encoding": "float64; missing=NaN + valid__/reason__; JSON fields=Unicode, no pickle",
            "contact_report_assumption": {
                "zero_when_no_header": self.config.zero_when_no_header,
                "required_threshold_n": 0 if self.config.zero_when_no_header else None,
                "availability": "contacts list; contact_report_enabled is not false; no callback errors",
                "empty_contacts": "valid NaN-padded empty list; contact_count=0; torque_anchor_position=no_contact"},
            "rebuild_comparison": comparison,
            "row_selection": "fingertip_recorded=true if any row carries this flag; otherwise all rows",
            "first_step": int(arrays["step"][0]), "last_step": int(arrays["step"][-1]),
            "tcp_sources": sorted(set(arrays["tcp_source"].tolist())),
        }
        np.savez_compressed(archive, **arrays)
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
        return {"arrays": arrays, "manifest": manifest}


def recording_config(manifest: dict) -> TactileConfig:
    # Older manifests predate the zero-contact assumption and retain old semantics.
    return TactileConfig(**{"zero_when_no_header": False, **manifest["config"]})


def load_record(trial_dir: str | Path) -> dict:
    directory = Path(trial_dir)
    manifest = json.loads((directory / "fingertip-manifest.json").read_text())
    recording_config(manifest)
    canonical = json.dumps(manifest["config"], sort_keys=True, separators=(",", ":"))
    if manifest["schema_version"] != SCHEMA_VERSION or hashlib.sha256(canonical.encode()).hexdigest() != manifest["config_sha256"]:
        raise ValueError("unsupported schema or configuration hash mismatch")
    with np.load(directory / "fingertip.npz", allow_pickle=False) as archive:
        arrays = {k: archive[k] for k in archive.files}
    if {k: list(v.shape) for k, v in arrays.items()} != manifest["shapes"]:
        raise ValueError("archive shapes do not match manifest")
    return {"arrays": arrays, "manifest": manifest}


def compare_arrays(first: dict, second: dict, mode: str = "exact") -> dict:
    """Return measured differences; only cross-NumPy floating values get tolerance."""
    if mode not in ("exact", "cross_numpy_tolerance"):
        raise ValueError(f"unknown comparison mode: {mode}")
    if first.keys() != second.keys():
        raise ValueError("online/rebuild fields differ")
    differences = {}
    for key in first:
        a, b = first[key], second[key]
        equal = a.shape == b.shape and a.dtype == b.dtype
        if equal and a.dtype.kind in "fc":
            finite = np.isfinite(a) & np.isfinite(b)
            differences[key] = float(np.max(np.abs(a[finite] - b[finite]))) if finite.any() else 0.
            if mode == "cross_numpy_tolerance":
                equal = np.allclose(a, b, rtol=1e-12, atol=1e-15, equal_nan=True)
            else:
                # Ignore NaN payloads, but retain bit equality (including signed zero).
                nan = np.isnan(a)
                equal = (np.array_equal(nan, np.isnan(b))
                         and a[~nan].tobytes() == b[~nan].tobytes())
        elif equal:
            equal = np.array_equal(a, b)
        if not equal:
            raise ValueError(f"online/rebuild mismatch: {key}; existing output preserved")
    return {"max_abs_diff": max(differences.values(), default=0.),
            "max_abs_diff_by_array": differences}


def rebuild(trial_dir: str | Path, config: TactileConfig | None = None) -> dict:
    """Compare against preserved online arrays; never change raw rows."""
    directory = Path(trial_dir)
    exists = (directory / "fingertip.npz").exists()
    previous = load_record(directory) if exists else None
    if config is None:
        config = (recording_config(previous["manifest"])
                  if previous else TactileConfig())
    if previous and config.sha256 != recording_config(previous["manifest"]).sha256:
        raise ValueError("rebuild configuration differs from online configuration")
    log_path = directory / "physics-contacts.jsonl"
    # Two streaming passes keep the original contact log out of memory.
    with log_path.open() as stream:
        flagged = any("fingertip_recorded" in json.loads(line) for line in stream if line.strip())
    recorder = Recorder(config)
    with log_path.open() as stream:
        for line in stream:
            if not line.strip():
                continue
            row = json.loads(line)
            if not flagged or row.get("fingertip_recorded") is True:
                recorder.append(row)
    if not previous:
        return recorder.write(directory, comparison="no_online_reference")
    environment = previous["manifest"].get("recording_environment", {})
    mode = ("exact" if environment.get("numpy_version") == np.__version__
            else "cross_numpy_tolerance")
    differences = compare_arrays(previous["arrays"], recorder.arrays(), mode)
    # Preserve the online NPZ and its acquisition provenance, including on repeated rebuilds.
    manifest = previous["manifest"]
    manifest.update(rebuild_comparison=mode, rebuild_environment=runtime_environment(),
                    rebuild_recording_numpy_known=bool(environment.get("numpy_version")),
                    rebuild_difference=differences)
    (directory / "fingertip-manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return previous
