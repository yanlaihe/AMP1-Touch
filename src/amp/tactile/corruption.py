#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Read-time sensor imperfections. No defect ever fills a missing input."""
from dataclasses import asdict, dataclass
import hashlib

import numpy as np

from .model import GLOBAL_UNITS, PAD_UNITS


@dataclass(frozen=True)
class SensorConfig:
    seed: int = 0
    cutoff_hz: float = 0.0
    force_noise_n: float = 0.0
    drift_n_per_sqrt_s: float = 0.0
    position_noise_m: float = 0.0
    deadzone_n: float = 0.0
    saturation_n: float = 0.0
    quantum_n: float = 0.0
    delay_steps: int = 0
    dropout_probability: float = 0.0
    taxel_noise_n: float = 0.0
    dead_taxel_fraction: float = 0.0
    taxel_crosstalk_sigma_m: float = 0.0
    taxel_saturation_n: float = 0.0
    torque_noise_nm: float = 0.0

    def __post_init__(self):
        for name, value in asdict(self).items():
            if not isinstance(value, (int, float)) or not np.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        if type(self.seed) is not int or type(self.delay_steps) is not int:
            raise ValueError("seed and delay_steps must be integers")
        if self.dropout_probability > 1 or self.dead_taxel_fraction > 1:
            raise ValueError("probabilities must be in [0,1]")


def _rng(seed: int, name: str) -> np.random.Generator:
    salt = int.from_bytes(hashlib.sha256(name.encode()).digest()[:8], "little")
    return np.random.default_rng(np.random.SeedSequence([seed, salt]))


def _filter(values: np.ndarray, dt: np.ndarray, cutoff: float) -> np.ndarray:
    result = values.copy()
    previous = np.full(values.shape[1:], np.nan)
    for index, current in enumerate(values):
        alpha = -np.expm1(-2 * np.pi * cutoff * dt[index])
        good = np.isfinite(current)
        filtered = np.where(np.isfinite(previous), previous + alpha * (current - previous), current)
        result[index] = np.where(good, filtered, np.nan)
        previous = result[index]  # Reset on gaps; do not bridge missing observations.
    return result


def _crosstalk(values: np.ndarray, sigma_cells: float) -> np.ndarray:
    result = values.copy()
    for axis in (2, 3):  # time, pad, u, v[, component]
        n = values.shape[axis]
        distance = np.arange(n)[:, None] - np.arange(n)[None, :]
        matrix = np.exp(-0.5 * (distance / sigma_cells) ** 2)
        matrix /= matrix.sum(axis=0, keepdims=True)  # conserve total cell force
        result = np.moveaxis(np.tensordot(matrix, result, axes=(1, axis)), 0, axis)
    return result


def corrupt(record: dict, config: SensorConfig) -> dict:
    """Return an independent record; channel RNG streams ignore exposure selection."""
    arrays = {k: v.copy() for k, v in record["arrays"].items()}
    if not any(value for key, value in asdict(config).items() if key != "seed"):
        return {"arrays": arrays, "manifest": record["manifest"]}
    dt = arrays["dt"]
    for name in (*PAD_UNITS, *GLOBAL_UNITS):
        # Rigid transforms remain current; delayed contact counts track delayed lists.
        if name in ("pad_pose", "pad_to_tcp", "tcp_pose"):
            continue
        values = arrays[name].astype(float, copy=True)
        missing = ~np.isfinite(values)
        rng = _rng(config.seed, name)
        force_mask = np.zeros(values.shape[1:], dtype=bool)
        torque_mask = np.zeros_like(force_mask)
        position_mask = np.zeros_like(force_mask)
        is_taxel = name in ("pressure", "shear_field")
        if "wrench" in name:
            force_mask[..., :3], torque_mask[..., 3:] = True, True
        elif name in ("off_face_force", "gripper_drive_force") or is_taxel:
            force_mask[...] = True
        elif name == "contact_points":
            force_mask[..., 3:6], position_mask[..., :3] = True, True
            position_mask[..., 6] = True
        elif name in ("indentation", "marker_disp", "gripper_opening"):
            position_mask[...] = True
        if config.cutoff_hz and name not in ("contact_points", "contact_count", "contact_truncated"):
            values = _filter(values, dt, config.cutoff_hz)
        scale = (config.taxel_noise_n if is_taxel else config.force_noise_n)
        values += rng.normal(size=values.shape) * (
            force_mask * scale + torque_mask * config.torque_noise_nm
            + position_mask * config.position_noise_m)
        if config.drift_n_per_sqrt_s:
            increments = rng.normal(size=values.shape) * np.sqrt(dt).reshape(
                (-1,) + (1,) * (values.ndim - 1)) * config.drift_n_per_sqrt_s
            values += np.cumsum(increments, axis=0) * force_mask
        for threshold, operation in (
                (config.deadzone_n, lambda x, t: np.where(abs(x) < t, 0, x)),
                (config.quantum_n, lambda x, t: np.round(x / t) * t),
                (config.saturation_n, lambda x, t: np.clip(x, -t, t))):
            if threshold:
                values = np.where(force_mask, operation(values, threshold), values)
        if is_taxel:
            if config.taxel_crosstalk_sigma_m:
                values = _crosstalk(values, config.taxel_crosstalk_sigma_m
                                   / record["manifest"]["config"]["cell_size_m"])
            if config.dead_taxel_fraction:
                mask_shape = values.shape[1:4]
                dead = _rng(config.seed, "dead_taxels").random(mask_shape) < config.dead_taxel_fraction
                if values.ndim == 5:
                    dead = dead[..., None]
                values = np.where(dead, 0, values)
            if config.taxel_saturation_n:
                values = np.clip(values, -config.taxel_saturation_n, config.taxel_saturation_n)
        values[missing] = np.nan
        valid = arrays["valid__" + name].copy()
        reasons = arrays["reason__" + name].astype(object)
        if config.delay_steps:
            delay = min(config.delay_steps, len(values))
            values = np.concatenate((np.full_like(values[:delay], np.nan), values[:-delay]))
            valid = np.concatenate((np.zeros_like(valid[:delay]), valid[:-delay]))
            reasons = np.concatenate((np.full(reasons[:delay].shape, "delay_warmup", dtype=object), reasons[:-delay]))
        if config.dropout_probability:
            dropped = rng.random(valid.shape) < config.dropout_probability
            valid[dropped] = False
            reasons[dropped] = "sensor_dropout"
            values[dropped] = np.nan
        arrays[name] = values
        arrays["valid__" + name] = valid
        arrays["reason__" + name] = reasons.astype(str)
    return {"arrays": arrays, "manifest": record["manifest"]}
