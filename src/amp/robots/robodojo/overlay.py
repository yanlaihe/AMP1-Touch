#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""The per-slot overlay root: RoboDojo's read-only checkout, symlinked, plus AMP's writable parts."""

from __future__ import annotations

import hashlib
import json
import os
import shutil
from pathlib import Path

REAL_DIRS = ("eval_result", "env", "env_cfg", "XPolicyLab")
STAMP = ".amp_overlay.json"
LAYOUT = 3
ENV_CFG = "arx_x5_amp.yml"
CAMERA_CFG = "camera_config_amp.yml"
POLICY = "amp"


class OverlayError(RuntimeError):
    """The RoboDojo checkout is not where or what the overlay needs it to be."""


def _link(target: Path, where: Path) -> None:
    where.symlink_to(target)


def _link_entries(src: Path, dest: Path, *, skip: tuple[str, ...] = ()) -> None:
    for entry in sorted(src.iterdir()):
        if entry.name in skip:
            continue
        _link(entry, dest / entry.name)


def _digest(paths: list[Path]) -> str:
    """A fingerprint of AMP's own files, so editing one rebuilds the overlay."""
    h = hashlib.sha256()
    for root in paths:
        h.update(str(root).encode())
        if not root.exists():
            continue
        for p in sorted(root.rglob("*")) if root.is_dir() else [root]:
            if p.is_file():
                st = p.stat()
                h.update(f"|{p.relative_to(root)}|{st.st_size}|{int(st.st_mtime_ns)}".encode())
    return h.hexdigest()


def stamp(robodojo_root: Path, amp_policy_dir: Path, amp_env_cfg_dir: Path) -> dict:
    return {"robodojo_root": str(robodojo_root), "layout": LAYOUT,
            "amp": _digest([amp_policy_dir, amp_env_cfg_dir]), "tactile_robot": tactile_asset()}


def tactile_asset() -> dict | None:
    """Select a run-local asset; never rewrite the shared RoboDojo checkout."""
    name = os.environ.get("AMP_TACTILE_ROBOT_USD")
    if not name:
        return None
    path = Path(name).resolve(strict=True)
    if path.suffix != ".usda":
        raise OverlayError("tactile robot override requires a .usda layer")
    return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def _tactile_robot_config(root: Path, out: Path, asset: dict) -> None:
    """Mirror only the config ancestry, leaving every upstream file untouched."""
    manager = out / "env/robot_manager"
    manager.mkdir()
    source = root / "env/robot_manager"
    _link_entries(source, manager, skip=("robot_config",))
    configs = manager / "robot_config"
    configs.mkdir()
    _link_entries(source / "robot_config", configs, skip=("x5.py",))
    original = (source / "robot_config/x5.py").read_text()
    needle = 'usd_path=f"{ROBOTS_PATH}/x5/ARX.usd"'
    if original.count(needle) != 1:
        raise OverlayError("unexpected X5 asset loader; inspect before adapting")
    (configs / "x5.py").write_text(original.replace(needle, "usd_path=" + repr(asset["path"])))


def build_overlay(robodojo_root: Path | str, overlay: Path | str, *, amp_policy_dir: Path | str,
                  amp_env_cfg_dir: Path | str) -> Path:
    """Build (or keep) the overlay root and return it; idempotent per (checkout, AMP files)."""
    root = Path(robodojo_root).absolute()
    out = Path(overlay).absolute()
    policy_dir, env_cfg_dir = Path(amp_policy_dir).absolute(), Path(amp_env_cfg_dir).absolute()
    for needed in (root, root / "env", root / "env_cfg", root / "XPolicyLab",
                   root / "XPolicyLab" / "policy", root / "scripts"):
        if not needed.is_dir():
            raise OverlayError(f"{needed} is not a directory: {root} is not a RoboDojo checkout")
    if not (policy_dir / "deploy.py").is_file():
        raise OverlayError(f"{policy_dir} has no deploy.py: AMP's policy folder is incomplete")
    want = stamp(root, policy_dir, env_cfg_dir)
    current = out / STAMP
    if current.is_file() and (out / "env").is_dir() and not (out / "env").is_symlink():
        try:
            if json.loads(current.read_text()) == want:
                return out
        except ValueError:
            pass
    if out.exists() or out.is_symlink():
        shutil.rmtree(out, ignore_errors=True) if out.is_dir() and not out.is_symlink() \
            else out.unlink()
    for d in ("eval_result", "env", "env_cfg", "env_cfg/camera", "XPolicyLab",
              "XPolicyLab/policy", "XPolicyLab/utils"):
        (out / d).mkdir(parents=True)
    for entry in sorted(root.iterdir()):
        if entry.name in REAL_DIRS or (entry.name.startswith(".") and entry.name != ".cache"):
            continue
        _link(entry, out / entry.name)
    tactile = want["tactile_robot"]
    _link_entries(root / "env", out / "env", skip=("robot_manager",) if tactile else ())
    if tactile:
        _tactile_robot_config(root, out, tactile)
    _link_entries(root / "env_cfg", out / "env_cfg", skip=("camera",))
    if (root / "env_cfg" / "camera").is_dir():
        _link_entries(root / "env_cfg" / "camera", out / "env_cfg" / "camera")
    _link(env_cfg_dir / ENV_CFG, out / "env_cfg" / ENV_CFG)
    _link(env_cfg_dir / "camera" / CAMERA_CFG, out / "env_cfg" / "camera" / CAMERA_CFG)
    _link_entries(root / "XPolicyLab", out / "XPolicyLab", skip=("policy", "utils"))
    if (root / "XPolicyLab" / "utils").is_dir():
        _link_entries(root / "XPolicyLab" / "utils", out / "XPolicyLab" / "utils")
    _link_entries(root / "XPolicyLab" / "policy", out / "XPolicyLab" / "policy")
    _link(policy_dir, out / "XPolicyLab" / "policy" / POLICY)
    current.write_text(json.dumps(want))
    return out


def assets_dir(overlay: Path | str) -> Path:
    """Where RoboDojo's own paths find the Assets (a symlink into the checkout's .cache)."""
    return Path(overlay) / "Assets"


def policy_dir() -> Path:
    """AMP's XPolicyLab policy folder in this checkout."""
    return Path(__file__).resolve().parent / "xpl_policy" / POLICY


def env_cfg_dir() -> Path:
    """AMP's env_cfg additions in this checkout."""
    return Path(__file__).resolve().parent / "env_cfg"
