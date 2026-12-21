#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""SI configuration and canonical, fully resolved configuration hashes."""
from dataclasses import asdict, dataclass
import hashlib
import json
from pathlib import Path

import numpy as np

@dataclass(frozen=True)
class TactileConfig:
    pads: tuple = ("left/link7", "left/link8", "right/link7", "right/link8")
    wrist_pads: tuple = ("left/link7", "left/link8")
    grid_shape: tuple = (18, 12)
    cell_size_m: float = 0.001
    sigma_m: float = 0.00075
    marker_shape: tuple = (7, 5)
    marker_spacing_m: float = 0.0025
    normal_stiffness_n_per_m: float = 10000.0
    shear_stiffness_n_per_m: float = 1000.0
    max_contacts: int = 32
    length_u_m: float = 0.018
    width_v_m: float = 0.012
    thickness_n_m: float = 0.005
    corner_radius_m: float = 0.002
    edge_bevel_m: float = 0.0005
    face_tolerance_m: float = 0.0005
    contact_on_n: float = 0.30
    contact_off_n: float = 0.15
    cop_min_normal_n: float = 0.30
    zero_when_no_header: bool = True

    def __post_init__(self):
        for name in ("pads", "wrist_pads", "grid_shape", "marker_shape"):
            object.__setattr__(self, name, tuple(getattr(self, name)))
        if not self.pads or len(set(self.pads)) != len(self.pads):
            raise ValueError("pads must be nonempty and unique")
        if len(self.wrist_pads) != 2 or len(set(self.wrist_pads)) != 2:
            raise ValueError("wrist_pads must identify two distinct pads")
        if not set(self.wrist_pads) <= set(self.pads):
            raise ValueError("wrist_pads must be recorded")
        for shape in (self.grid_shape, self.marker_shape):
            if len(shape) != 2 or any(type(x) is not int or x <= 0 for x in shape):
                raise ValueError("grid shapes must contain two positive integers")
        for name, value in asdict(self).items():
            if type(value) in (int, float) and (not np.isfinite(value) or value <= 0):
                raise ValueError(f"{name} must be finite and positive")
        if type(self.zero_when_no_header) is not bool:
            raise ValueError("zero_when_no_header must be a boolean")
        if type(self.max_contacts) is not int:
            raise ValueError("max_contacts must be an integer")
        if not np.allclose(np.array(self.grid_shape) * self.cell_size_m,
                           [self.length_u_m, self.width_v_m], rtol=0, atol=1e-12):
            raise ValueError("array extent must equal pad dimensions")
        if not 0 < self.edge_bevel_m < self.corner_radius_m < self.width_v_m / 2:
            raise ValueError("invalid rounded face geometry")

    @classmethod
    def from_yaml(cls, path: str | Path | None = None):
        if path is None:
            return cls()
        import yaml

        return cls(**yaml.safe_load(Path(path).read_text()))

    def to_dict(self) -> dict:
        return json.loads(json.dumps(asdict(self)))

    @property
    def sha256(self) -> str:
        canonical = json.dumps(self.to_dict(), sort_keys=True, separators=(",", ":"))
        return hashlib.sha256(canonical.encode()).hexdigest()

    def grid(self, markers: bool = False) -> np.ndarray:
        shape = self.marker_shape if markers else self.grid_shape
        spacing = self.marker_spacing_m if markers else self.cell_size_m
        axes = [(np.arange(n) - (n - 1) / 2) * spacing for n in shape]
        return np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1)

    def on_face(self, position: np.ndarray) -> bool:
        core = np.array([self.length_u_m, self.width_v_m]) / 2 - self.corner_radius_m
        rounded = np.maximum(np.abs(position[:2]) - core, 0)
        return bool(abs(position[2]) < self.face_tolerance_m
                    and np.linalg.norm(rounded) <= self.corner_radius_m - self.edge_bevel_m + 1e-12)


# Compatibility for existing calibration scripts and recorded configurations.
FingertipConfig = TactileConfig
