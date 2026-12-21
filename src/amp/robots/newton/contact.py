"""CPU-side checks for Newton rigid contacts and W01 taxel quality."""

import numpy as np
from scipy.spatial.transform import Rotation

OUTSIDE = 255


def penetrating(poses, bodies, a, b, p0, p1, normal, margin0, margin1):
    """Newton contact_surface_separation, using the input pose of this solve.
    World shapes have body -1. A pair in the detection gap is not yet touching.
    """
    if not len(a):
        return np.zeros(0, bool)
    if min(a.min(), b.min()) < 0:
        raise RuntimeError("invalid contact shape")
    rotations = Rotation.from_quat(poses[:, 3:]).as_matrix()

    def world(ids, points):
        indices = bodies[ids]
        fixed = indices == -1
        if np.any(indices < -1):
            raise RuntimeError("invalid shape body")
        result = np.array(points, dtype=float)
        j = indices[~fixed]
        result[~fixed] = poses[j, :3] + np.einsum("nij,nj->ni", rotations[j], points[~fixed])
        return result

    separation = np.sum((world(b, p1) - world(a, p0)) * normal, axis=1) - margin0 - margin1
    if not np.isfinite(separation).all():
        raise RuntimeError("invalid contact separation")
    return separation <= 0


def check_pairs(pairs, pads, readable, labels):
    """Check the actual solver pair list, respecting collision exclusions."""
    for pad in pads:
        neighbors = {int(b if a == pad else a) for a, b in pairs if pad in (a, b)}
        missing = neighbors - set(readable.get(pad, ()))
        if missing or not neighbors:
            names = [labels[i] for i in sorted(missing)]
            raise ValueError(
                f"{labels[pad]} has no readable contact or missing hydroelastic SDFs {names}"
            )


def quality(mask, status):
    """Only NONE and unqualified HIT are resolved. 255 is reserved for non-taxels."""
    codes = np.where(mask, status, np.uint8(OUTSIDE))
    return codes, bool(np.all(status[mask] <= 1))
