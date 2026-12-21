#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Offline evidence manifests, common episode score and optional tube diagnostics (never imports Isaac)."""
import hashlib
import json
import math
from pathlib import Path
import shutil

import numpy as np
from scipy.spatial import ConvexHull

FORBIDDEN_DIRS = {".git", ".aws", ".codex", ".agents", "node_modules", "__pycache__"}
TEXT_SUFFIXES = {".json", ".jsonl", ".log", ".txt", ".md", ".yaml", ".yml", ".py", ".mjs"}


def forbidden(path):
    return (any(p in FORBIDDEN_DIRS for p in path.parts) or path.name == "model.env"
            or path.name.endswith((".key", ".env", ".local.yaml", ".local.yml"))
            or path.name.startswith(".env"))


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def files(root, excluded=()):
    """Do not follow symlinks or even open credential files."""
    import os
    root = Path(root)
    excluded = {Path(p).resolve() for p in excluded}
    for parent, dirs, names in os.walk(root, followlinks=False):
        dirs[:] = sorted(d for d in dirs if not forbidden(Path(parent) / d)
                         and not (Path(parent) / d).is_symlink())
        for name in sorted(names):
            p = Path(parent) / name
            if not p.is_symlink() and not forbidden(p) and p.resolve() not in excluded:
                yield p


def archive(source, destination, *, excluded=()):
    """Copy AMP artifacts with registered-secret redaction; manifest existing physics too."""
    from amp.trace.redact import DEFAULT
    source, destination = Path(source).resolve(), Path(destination).resolve()
    if source == destination or source in destination.parents:
        raise ValueError("archive destination must be outside AMP output")
    destination.mkdir(parents=True, exist_ok=True)
    copied = destination / "amp-output"
    for p in files(source, excluded):
        target = copied / p.relative_to(source)
        # An existing in-place output can be indexed but must never be rewritten.
        if target.exists() and p.samefile(target):
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        if p.suffix in TEXT_SUFFIXES:
            target.write_text(DEFAULT.text(p.read_text(errors="replace")))
        else:
            shutil.copyfile(p, target)
    manifest = {"schema_version": 1, "files": []}
    for p in files(destination, excluded):
        if p == destination / "manifest.json":
            continue
        manifest["files"].append({"path": str(p.relative_to(destination)),
                                  "bytes": p.stat().st_size, "sha256": sha256(p)})
    required = ["episode.json", "control-steps.jsonl"]
    if (destination / "episode/tacmap").is_dir():
        if not any((destination / "episode/tacmap").glob("*.npz")):
            required.append("tacmap/*.npz")
    else:
        required.extend(("physics-contacts.jsonl", "fingertip.npz", "fingertip-manifest.json"))
    manifest["missing"] = [p for p in required if not (destination / "episode" / p).exists()]
    manifest["missing"] += ["amp-output/summary.json"] if not (copied / "summary.json").exists() else []
    for label, root, pattern in (("episode/cameras/*.jpg", destination / "episode/cameras", "*.jpg"),
                                 ("RoboDojo result", destination / "episode/robodojo", "robodojo_result_*.json"),
                                 ("RoboDojo mp4", destination / "episode/robodojo", "*.mp4")):
        if not any(root.glob(pattern)):
            manifest["missing"].append(label)
    copied_paths = [p.relative_to(copied) for p in files(copied)]
    for name in ("trace", "images"):
        if not any(name in p.parts for p in copied_paths):
            manifest["missing"].append("amp-output/**/" + name)
    (destination / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return manifest


def official_checks(objects, label="tube0"):
    """The pinned Func_Parser semantics, including strict inequalities and origin containment."""
    tube, rack = objects[label], objects["slot"]
    A, B = np.asarray(tube["pose"]), np.asarray(rack["pose"])
    av = np.asarray(tube["bbox_local"]) @ A[:3, :3].T + A[:3, 3]
    bv = np.asarray(rack["bbox_local"]) @ B[:3, :3].T + B[:3, 3]
    if not np.isfinite(np.r_[A.ravel(), B.ravel(), av.ravel(), bv.ravel()]).all():
        raise ValueError("nonfinite scoring geometry")
    hull = ConvexHull(bv[:, :2])
    inside = bool(np.all(hull.equations[:, :2] @ A[:2, 3] + hull.equations[:, 2] < 0))
    tilt = math.degrees(math.acos(float(np.clip(A[2, 1], -1, 1))))
    return {"is_A_depth_in_B": bool(bv[:, 2].max() - av[:, 2].min() > .045),
            "is_A_in_B": inside and bool(bv[:, 2].min() < A[2, 3]),
            "is_axis_up": tilt < 30}


def trace_metrics(root):
    totals, usages, turns = None, 0., set()
    unknown = False
    end_reason = None
    reattach_reasons = []
    reattached = 0
    for p in files(root):
        if p.suffix != ".jsonl" or "trace" not in p.parts:
            continue
        for line in p.read_text(errors="replace").splitlines():
            try:
                event = json.loads(line)
            except ValueError:
                continue
            kind = event.get("kind", event.get("event"))
            data = event.get("data", {})
            if kind == "eval.agent.reattach":
                reattach_reasons.append(data["reason"])
            if kind == "agent.resume.reattach":
                reattached += 1
                totals = end_reason = None
            if kind == "agent.run.end":
                totals = data.get("totals")
                end_reason = data.get("end_reason")
            if kind == "agent.llm.usage":
                turns.add(data.get("turn"))
                cost = data.get("cost_usd")
                unknown |= cost is None
                usages += cost or 0.
    return {"model_turns": totals.get("turns") if totals else len(turns),
            "cost_usd": totals.get("cost_usd") if totals else None if unknown or not turns else usages,
            "end_reason": end_reason, "reattaches": reattached, "reattach_reasons": reattach_reasons}


def rack_metadata(openings):
    holes = [{"id": i, "local": [*h["center_xy_m"], openings["top_z_m"]],
              "radius_m": h["inscribed_radius_m"]} for i, h in enumerate(openings["holes"])
             if h["inscribed_radius_m"] > 1e-6]
    source = {k: openings[k] for k in ("asset", "sha256") if k in openings}
    return {"holes": holes, "rack_geometry": source}


def tube_geometry(objects, label, holes):
    """Rack-local axis intersection, depth and tilt from archived poses and bounding boxes."""
    tube, rack = objects[label], objects["slot"]
    A, B = np.asarray(tube["pose"]), np.asarray(rack["pose"])
    local = np.linalg.solve(B, A)
    axis = local[:3, 1]
    extent = np.asarray(tube["bbox_local"])[:, 1]
    tip, end = (local[:3, 3] + y * axis for y in (extent.min(), extent.max()))
    result = {"tilt_deg": math.degrees(math.acos(float(np.clip(A[2, 1], -1, 1)))),
              "insertion_depth_m": None, "entered_hole": None, "nearest_hole": None,
              "hole_offset_m": None}
    # Old files include zero-radius slivers from the triangulated collision surface.
    holes = [h for h in holes if h["radius_m"] > 1e-6]
    if holes:
        top = holes[0]["local"][2]
        dz = end[2] - tip[2]
        crosses = min(tip[2], end[2]) <= top <= max(tip[2], end[2]) and abs(dz) > 1e-8
        # When the finite tube misses the plane, report its closed (+Y min) end's
        # horizontal offset. Extrapolating a near-horizontal axis can miss by metres.
        point = tip + (end - tip) * ((top - tip[2]) / dz) if crosses else tip
        offsets = [np.linalg.norm(point[:2] - np.asarray(h["local"])[:2]) for h in holes]
        i = int(np.argmin(offsets))
        hole = holes[i]
        depth = max(0., top - min(tip[2], end[2])) if crosses and offsets[i] < hole["radius_m"] else 0.
        result.update(nearest_hole=hole["id"], hole_offset_m=float(offsets[i]),
                      insertion_depth_m=float(depth), entered_hole=hole["id"] if depth > 0 else None)
    return result


def score_rows(rows, holes=()):
    failures = [r for r in rows if r.get("event") == "instrumentation_failure"]
    rows = [r for r in rows if "gt_objects" in r]
    if not rows:
        return {"available": False, "reason": "no_control_records", "instrumentation_failures": failures}
    final = rows[-1]
    tubes = {}
    for label in ("tube0", "tube1", "tube2"):
        checks = official_checks(final["gt_objects"], label)
        recorded = final.get("gt_official_checks", {}).get(label)
        if recorded is not None and {k: bool(v) for k, v in recorded.items()} != checks:
            raise ValueError("offline checks disagree with recorded official checks: " + label)
        tubes[label] = {"official_checks": checks, **tube_geometry(final["gt_objects"], label, holes)}
    return {"available": True, "tubes": tubes, "control_steps": final["control_step"],
            "instrumentation_failures": failures}


def tube_force_peaks(directory, objects):
    """Per-tube pad forces from its contact headers only; never expose object truth to the SDK."""
    from amp.tactile.model import compute_pad
    from amp.tactile.recorder import recording_config

    path = directory / "physics-contacts.jsonl"
    manifest = directory / "fingertip-manifest.json"
    result = {label: {"peak_pad_force_n": None, "peak_pad_force_by_pad_n": {}}
              for label in ("tube0", "tube1", "tube2")}
    if not path.exists() or not manifest.exists():
        return result
    config = recording_config(json.loads(manifest.read_text()))
    roots = {label: objects.get(label, {}).get("prim_path") for label in result}
    peaks = {label: dict.fromkeys(config.pads) for label in result}
    with path.open() as stream:
        for line in stream:
            if not line.strip():
                continue
            row = json.loads(line)
            if row.get("contact_report_received") is not True or any("error" in c for c in row["contacts"]):
                continue
            for label, root in roots.items():
                if not root:
                    continue
                contacts = [c for c in row["contacts"] if any(p == root or p.startswith(root + "/")
                            for p in c.get("actors", []) + c.get("shapes", []))]
                for pad in config.pads:
                    sample = compute_pad({**row, "contacts": contacts}, pad, config)
                    if sample["valid"]["wrench_pad"]:
                        force = float(np.linalg.norm(sample["values"]["wrench_pad"][:3]))
                        peaks[label][pad] = max(peaks[label][pad] or 0., force)
    for label, values in peaks.items():
        finite = [v for v in values.values() if v is not None]
        result[label] = {"peak_pad_force_n": max(finite) if finite else None,
                         "peak_pad_force_by_pad_n": values}
    return result


def tacmap_force_peaks(directory):
    """Maximum resultant force norm across archived native-rate samples, by pad."""
    peaks = {}
    for path in sorted(directory.glob("*.npz")):
        with np.load(path, allow_pickle=False) as frame:
            for key in frame.files:
                if not key.endswith("/force"):
                    continue
                pad = key.removesuffix("/force")
                force = frame[key]
                if force.ndim != 2 or force.shape[1] != 3 or not np.isfinite(force).all():
                    raise ValueError(f"{path.name}: {key} needs finite (N, 3) force samples")
                peaks.setdefault(pad, None)
                if len(force):
                    peaks[pad] = max(peaks[pad] or 0., float(np.linalg.norm(force, axis=1).max()))
    return peaks


def score(directory, task=None):
    directory = Path(directory)
    path = directory / "episode/control-steps.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
    meta = directory / "episode/episode.json"
    metadata = json.loads(meta.read_text()) if meta.exists() else {}
    binding = directory / "task.json"
    config = json.loads(binding.read_text()) if binding.exists() else {}
    archived_task = config.get("task", metadata.get("task"))
    if task and archived_task and task != archived_task:
        raise ValueError("score task differs from archive")
    task = task or archived_task or "insert_tubes"
    controls = [r for r in rows if "gt_objects" in r]
    result = {"task": task, "available": bool(controls),
              "control_steps": controls[-1]["control_step"] if controls else 0,
              "instrumentation_failures": [r for r in rows if r.get("event") == "instrumentation_failure"],
              **trace_metrics(directory / "amp-output")}
    if not controls:
        result["reason"] = "no_control_records"
    if task == "insert_tubes":
        if (controls and not metadata.get("rack_geometry") and config.get("embodiment") == "dual_x5_sharpa"
                and config.get("corpus") == "robodojo-seed0" and config.get("layout") == 0):
            # P6/P7 used a different experiment's opening file for this identical rack asset.
            metadata.update(rack_metadata(json.loads(Path(__file__).with_name("sharpa_rack.json").read_text())))
        holes = metadata.get("holes", [])
        result.update(score_rows(rows, holes))
        if controls and metadata.get("rack_geometry"):
            pose = np.asarray(controls[-1]["gt_objects"]["slot"]["pose"])
            result["rack_geometry"] = {**metadata["rack_geometry"], "world_from_rack": pose.tolist(),
                "holes_world_m": {h["id"]: (pose[:3, :3] @ h["local"] + pose[:3, 3]).tolist() for h in holes}}
    if task == "insert_tube_single":
        summary = directory / "episode/single-tube-score.json"
        result["tube_metrics"] = json.loads(summary.read_text()) if summary.exists() else (
            controls[-1].get("tube_metrics") if controls else None)
        samples = [r["tube_metrics"] for r in controls if r.get("tube_metrics", {}).get("step") is not None]
        held = [r for r in samples if r["held"]]
        result["peak_held_lift_m"] = max((r["lift_m"] for r in held), default=None)
        result["closest_held_hole_m"] = min((r["hole_distance_m"] for r in held), default=None)
        result["peak_insertion_depth_m"] = max((r["insertion_depth_m"] for r in samples), default=None)
    if task == "coffee_station":
        summary = directory / "episode/coffee-score.json"
        result["coffee_metrics"] = json.loads(summary.read_text()) if summary.exists() else (
            controls[-1].get("coffee_metrics") if controls else None)
        metric = result["coffee_metrics"] or {}
        if metric.get("score_version") in ("coffee-v1.0", "coffee-v1.1"):
            result.update(control_steps=sum(x.get("phase")=="control" for x in controls),
                          verification_steps=metric["verification_steps"],
                          score_version=metric["score_version"], single_success=metric["success"],
                          task_completed=metric["task_completed"], attempts=metric["attempts"])
        result["coffee_phases"] = [r["coffee_metrics"] for r in controls if "coffee_metrics" in r]
    if task == "hold_cube":
        summary = directory / "episode/hold-cube-score.json"
        result["cube_metrics"] = json.loads(summary.read_text()) if summary.exists() else (
            controls[-1].get("cube_metrics") if controls else None)
        samples = [r["cube_metrics"] for r in controls if r.get("cube_metrics", {}).get("step") is not None]
        held = [r for r in samples if r["held"]]
        result["peak_held_lift_m"] = max((r["lift_m"] for r in held), default=None)
        result["longest_hold_s"] = max((r["longest_hold_s"] for r in samples), default=0.0)
    run_path = directory / "run.json"
    run = json.loads(run_path.read_text()) if run_path.exists() else {}
    failure_path = directory / "run-failure.json"
    failure = json.loads(failure_path.read_text()) if failure_path.exists() else {}
    result["elapsed_s"] = run.get("elapsed_s")
    result["end_reason"] = result["end_reason"] or failure.get("error") or run.get("reason")
    result["official_results"] = [json.loads(p.read_text()) for p in files(directory / "episode")
                                  if p.name.startswith("robodojo_result_") and p.suffix == ".json"]
    if not result["official_results"]:
        result["official_results"] = [json.loads(p.read_text()) for p in files(directory / "amp-output")
                                      if p.name.startswith("robodojo_result_") and p.suffix == ".json"]
    entries = [entry for record in result["official_results"] for entry in record.get("details", {}).values()
               if entry.get("layout_id") == 0]
    result["official_score"] = float(entries[-1]["score"]) if entries else None
    result["peak_pad_force_n"] = None
    result["peak_pad_force_by_pad_n"] = {}
    recording = directory / "episode/fingertip.npz"
    if recording.exists():
        manifest = json.loads((recording.parent / "fingertip-manifest.json").read_text())
        with np.load(recording, allow_pickle=False) as a:
            valid = a["valid__wrench_pad"]
            force = np.linalg.norm(a["wrench_pad"][..., :3], axis=-1)
            if valid.any():
                result["peak_pad_force_n"] = float(np.max(force[valid]))
            for i, pad in enumerate(manifest["pad_order"]):
                result["peak_pad_force_by_pad_n"][pad] = float(np.max(force[:, i][valid[:, i]])) if valid[:, i].any() else None
    tacmap = directory / "episode/tacmap"
    if tacmap.is_dir():
        peaks = tacmap_force_peaks(tacmap)
        result.update(peak_pad_force_scope="resultant over all filtered task objects per pad",
                      peak_pad_force_by_pad_n=peaks,
                      peak_pad_force_n=max((v for v in peaks.values() if v is not None), default=None))
    final_objects = next((r["gt_objects"] for r in reversed(rows) if "gt_objects" in r), {})
    if task == "insert_tubes":
        for label, peaks in tube_force_peaks(directory / "episode", final_objects).items():
            if label in result.get("tubes", {}):
                result["tubes"][label].update(peaks)
    return result
