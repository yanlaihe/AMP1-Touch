"""W01 measurement tools (SI units except depth in mm). No task-specific policy.
Hand(q) uses the measured 22 joint angles in radians and the palm as origin.
Hand.pose maps link-local points to palm coordinates. Depth is geometric, not pressure.
Forces are on the pad. Only combine measurements expressed in a common frame.
"""

import io
import json
from functools import lru_cache
from itertools import combinations
from pathlib import Path
from urllib.parse import urlencode

import numpy as np

from .control import Action, Record, frozen, snapshot_record


@lru_cache(maxsize=1)
def _geometry():
    with np.load(Path(__file__).with_name("w01.npz"), allow_pickle=False) as z:
        return {k: frozen(z[k]) for k in z.files}


def _axis(a, angle):
    x, y, z = a
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def transform(T, x, vector=False):
    """Rigid transform. Use vector=True for a force or a direction."""
    t = np.asarray(T, float)
    if (
        t.shape != (4, 4)
        or not np.isfinite(t).all()
        or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-6)
        or np.linalg.det(t[:3, :3]) < 0
    ):
        raise ValueError("expected rigid transform")
    return np.asarray(x) @ t[:3, :3].T + (0 if vector else t[:3, 3])


def _closest(points):
    best = None
    for n in range(1, min(4, len(points)) + 1):
        for ix in combinations(range(len(points)), n):
            s = points[list(ix)]
            d = s[1:] - s[0]
            w = np.linalg.lstsq(d.T, -s[0], rcond=None)[0]
            w = np.r_[1 - w.sum(), w]
            if w.min() < -1e-12:
                continue
            v = w @ s
            if best is None or v @ v < best[0]:
                best = (v @ v, v, s[w > 1e-12])
    return best[1:]


def distance(a, b, tol=1e-7):
    """Unsigned convex hull distance in m. Overlap gives zero. A point is a 1-row hull."""
    a, b = (np.atleast_2d(np.asarray(x, float)) for x in (a, b))
    if (
        not all(
            x.ndim == 2 and x.shape[1] == 3 and len(x) and np.isfinite(x).all()
            for x in [a, b]
        )
        or not np.isfinite(tol)
        or tol <= 0
    ):
        raise ValueError("invalid vertices or tolerance")
    simplex = np.array([a[0] - b[0]])
    for _ in range(96):
        d, simplex = _closest(simplex)
        m = np.linalg.norm(d)
        if m <= tol:
            return 0.0
        p = a[np.argmin(a @ d)] - b[np.argmax(b @ d)]
        if m - d @ p / m <= tol:
            return float(m)
        simplex = np.vstack((simplex, p))
    raise ArithmeticError("distance did not converge")


class Hand:
    def __init__(self, q):
        q = np.asarray(q, float)
        if q.shape != (22,) or not np.isfinite(q).all():
            raise ValueError("expected 22 hand angles")
        g = _geometry()
        self.joints = tuple(g["joints"])
        self.pose = {"right_hand_C_MC": np.eye(4), "tcp": g["tcp"]}
        for parent, child, i, axis, base in json.loads(str(g["chain"].item())):
            t = np.asarray(base)
            if i is not None:
                t[:3, :3] = t[:3, :3] @ _axis(axis, q[i])
            self.pose[child] = self.pose[parent] @ t

    def between(self, src, dst):
        return np.linalg.solve(self.pose[dst], self.pose[src])

    def hull(self, link):
        return transform(self.pose[link], _geometry()["vertices_" + link])

    def gap(self, a, b):
        """Link name or palm-frame point for either argument."""
        return distance(*(self.hull(x) if isinstance(x, str) else x for x in (a, b)))


def sensor(finger):
    if finger not in ("thumb", "index", "middle", "ring", "pinky"):
        raise ValueError("unknown finger")
    tag = "TH" if finger == "thumb" else "4F"
    return tuple(_geometry()[tag + k] for k in ("p", "n", "area"))


def patch(finger, depth, valid):
    """Estimate area (m²), centroid (m) and outward normal from positive depth pixels.
    Multiple patches are pooled. Missing and empty maps have no estimated center.
    """
    p, n, area = sensor(finger)
    z = np.asarray(depth)
    if z.shape != area.shape:
        raise ValueError("expected one pad")
    if not valid or not np.isfinite(z).all() or (z < 0).any():
        return Record(valid=False, area=np.nan, center=None, normal=None)
    active = (z > 0) & (area > 0)
    w = area[active]
    if not len(w):
        return Record(valid=False, area=0.0, center=None, normal=None)
    center = np.average(p[active], axis=0, weights=w)
    normal = np.average(n[active], axis=0, weights=w)
    mag = np.linalg.norm(normal)
    return Record(
        valid=bool(mag > 1e-8),
        area=float(w.sum()),
        center=center,
        normal=normal / mag if mag > 1e-8 else None,
    )


def components(force, normal, valid):
    """Signed inward scalar and tangential vector in N. Local plane approximation."""
    f = np.asarray(force, float)
    n = np.asarray(normal, float)
    if (
        not valid
        or f.shape != (3,)
        or n.shape != (3,)
        or not np.isfinite([f, n]).all()
        or np.linalg.norm(n) < 1e-10
    ):
        return Record(valid=False, inward=np.nan, tangent=None, direction=None)
    n = n / np.linalg.norm(n)
    m = np.linalg.norm(f)
    v = float(-f @ n)
    return Record(
        valid=True, inward=v, tangent=f + v * n, direction=f / m if m else None
    )


def distribution(forces, valid):
    """Fraction of summed pad force magnitudes, including all contacts."""
    f = np.asarray(forces, float)
    if (
        f.shape != (5, 3)
        or np.shape(valid) != (5,)
        or not np.all(valid)
        or not np.isfinite(f).all()
    ):
        return np.full(5, np.nan)
    w = np.linalg.norm(f, axis=1)
    return w / w.sum() if w.sum() else np.full(5, np.nan)


def series(t, x, valid, *, window=1, alpha=None):
    """Trailing statistics and backward differences. One validity flag per time.
    Supply alpha in (0,1] to enable exponential smoothing. Gaps reset all filters.
    """
    t, x, ok = np.asarray(t, float), np.asarray(x, float), np.asarray(valid, bool)
    if (
        t.ndim != 1
        or len(t) == 0
        or ok.shape != t.shape
        or x.shape[:1] != t.shape
        or not np.isfinite(t).all()
        or np.any(np.diff(t) <= 0)
    ):
        raise ValueError("invalid series")
    if type(window) != int or window < 1 or (alpha is not None and not 0 < alpha <= 1):
        raise ValueError("invalid filter")
    ok = ok & np.isfinite(x.reshape(len(t), -1)).all(1)
    out = {
        k: np.full_like(x, np.nan)
        for k in ("raw", "mean", "min", "max", "std", "delta", "rate", "filtered")
    }
    start = 0
    for i, v in enumerate(x):
        if not ok[i]:
            start = i + 1
            continue
        out["raw"][i] = v
        out["filtered"][i] = (
            v
            if alpha is None or i == start
            else alpha * v + (1 - alpha) * out["filtered"][i - 1]
        )
        for k in ("mean", "min", "max", "std"):
            out[k][i] = getattr(np, k)(x[max(start, i - window + 1) : i + 1], axis=0)
        if i > start:
            out["delta"][i] = v - x[i - 1]
            out["rate"][i] = out["delta"][i] / (t[i] - t[i - 1])
    return Record(valid=ok, **out)


def correlation(x, valid):
    """Pairwise correlation of a time by finger array; call only on already observed data."""
    x = np.asarray(x, float)
    ok = np.asarray(valid, bool) & np.isfinite(x)
    if x.ndim != 2 or np.shape(valid) != x.shape:
        raise ValueError("unaligned matrix")
    y = np.full((x.shape[1], x.shape[1]), np.nan)
    for i, j in combinations(range(x.shape[1]), 2):
        a = x[ok[:, i] & ok[:, j]][:, [i, j]]
        if len(a) >= 2 and np.all(a.std(axis=0) > 0):
            y[i, j] = y[j, i] = np.corrcoef(a.T)[0, 1]
    for i in range(len(y)):
        a = x[ok[:, i], i]
        if len(a) > 1 and a.std() > 0:
            y[i, i] = 1
    return y


def targets(base, *, arm=None, hand=None):
    """Set selected absolute joint targets on an explicit Action. No clipping."""
    result = []
    for x, change, size in ((base.arm_target, arm, 7), (base.hand_target, hand, 22)):
        v = np.array(x, float, copy=True)
        if v.shape != (size,):
            raise ValueError("wrong target shape")
        for key, value in (change or {}).items():
            if type(key) != int or not 0 <= key < size:
                raise IndexError(key)
            v[key] = value
        if not np.isfinite(v).all():
            raise ValueError("nonfinite target")
        result.append(v)
    return Action(*result)


def page(ep, first, count, seconds, fields):
    status = ep._get("api/control/status")
    if type(count) is not int or not 1 <= count <= status["history_page"]:
        raise ValueError("invalid page size")
    if first is None and seconds is None:
        count = min(count, status["step"] + 1)
        first = status["step"] + 1 - count
    if seconds is not None:
        if first is not None or not np.isfinite(seconds) or seconds < 0:
            raise ValueError("specify one history origin")
        first = status["step"] - int(np.floor(seconds / status["control_dt"] + 1e-9))
    if (
        type(first) != int
        or type(count) != int
        or not 1 <= count <= status["history_page"]
        or not 0 <= first <= status["step"] - count + 1
    ):
        raise ValueError("invalid page")
    query = urlencode(
        {
            "seq": status["seq"],
            "fields": ",".join(fields),
            "first": first,
            "count": count,
        }
    )
    raw, _ = ep._get("api/control/snapshot?" + query, binary=True)
    rows = []
    with np.load(io.BytesIO(raw), allow_pickle=False) as z:
        for j in range(count):
            prefix = str(j) + "/"
            info = json.loads(str(z[prefix + "meta"]))
            if info["step"] != first + j or info["session"] != status["session"]:
                raise RuntimeError("history mismatch")
            data = {
                k[len(prefix) :]: frozen(z[k])
                for k in z.files
                if k.startswith(prefix) and not k.endswith("/meta")
            }
            obs = snapshot_record(info.copy(), data.copy(), {})
            # Keep all legacy flat fields. Arrays are shared, including maps.
            info.update(fingers=obs.fingers, map_fingers=obs.map_fingers)
            rows.append(Record(**info, **{**data, **obs.tactile._items}, observation=obs))
    return tuple(rows)


def plot(times, values, labels, unit, *, limits, size=(850, 340), title="Measured"):
    """Plot scalar columns versus seconds. NaN marks gaps. Choose common limits."""
    from PIL import Image, ImageDraw

    t, v = np.asarray(times, float), np.asarray(values, float)
    lo, hi = limits
    if (
        v.shape != (len(t), len(labels))
        or not len(t)
        or not np.isfinite(t).all()
        or not np.all(np.diff(t) > 0)
        or not lo < hi
    ):
        raise ValueError("bad plot axes")
    canvas = Image.new("RGB", size, "white")
    draw = ImageDraw.Draw(canvas)
    w, h = size
    draw.text(
        (12, 6),
        f"{title} ({unit})   {t[0]:.3f} to {t[-1]:.3f} s   gaps = invalid",
        fill="black",
    )
    for i in range(5):
        y = h - 30 - i * (h - 85) / 4
        draw.line((55, y, w - 10, y), fill="#dedede")
        draw.text((5, y - 7), f"{lo + (hi - lo) * i / 4:.3g}", fill="black")
    for j, name in enumerate(labels):
        color = ("#185c94", "#bc4a1b", "#078364", "#7735a8", "#875400")[j % 5]
        draw.text((55 + j * (w - 60) // len(labels), 29), name, fill=color)
        prev = None
        for a, b in zip(t, v[:, j]):
            if not np.isfinite(b):
                prev = None
                continue
            x = 55 + (a - t[0]) / max(1e-12, t[-1] - t[0]) * (w - 65)
            y = h - 30 - (np.clip(b, lo, hi) - lo) / (hi - lo) * (h - 85)
            if prev is not None:
                draw.line((*prev, x, y), fill=color, width=2)
            if b < lo or b > hi:
                draw.text((x, y), "!", fill="red")
            else:
                draw.point((x, y), fill=color)
            prev = x, y
    draw.text((w // 2 - 24, h - 21), "time (s)", fill="black")
    return canvas


def maps(rows, channel="tacmap", *, fingers=None, side=180, maximum=None, camera=None):
    """Time-ordered page; optional (step, PIL image) for a single synchronized frame."""
    from PIL import Image, ImageDraw

    if (
        channel not in ("depth", "tacmap")
        or not 1 <= len(rows) <= 16
        or not 64 <= side <= 640
    ):
        raise ValueError("invalid map selection")
    limit = (
        (1.0 if channel == "depth" else 255.0) if maximum is None else float(maximum)
    )
    if not np.isfinite(limit) or limit <= 0:
        raise ValueError("invalid display limit")
    names = list(fingers or rows[0].map_fingers)
    if len(set(names)) != len(names) or not 1 <= len(names) <= 5:
        raise ValueError("invalid fingers")
    w = side * len(names)
    out = Image.new("RGB", (w, (side + 22) * len(rows) + 32), "white")
    draw = ImageDraw.Draw(out)
    unit = "mm" if channel == "depth" else "code"
    draw.text((3, 1), f"{channel} 0-{limit:g} {unit}", fill="black")
    draw.text((3, 15), "u right, v down", fill="black")
    for j, row in enumerate(rows):
        y = 32 + (side + 22) * j
        for k, name in enumerate(names):
            idx = list(row.map_fingers).index(name)
            x = k * side
            draw.text((x + 1, y), f"{name} {row.sim_time:.2f}s", fill="black")
            if getattr(row, channel + "_valid")[idx]:
                a = getattr(row, channel)[idx]
                gray = np.clip(a.astype(float) * 255 / limit, 0, 255).astype("uint8")
                out.paste(Image.fromarray(gray).resize((side, side)), (x, y + 20))
            else:
                draw.text((x + 3, y + 40), "INVALID", fill="red")
    if camera is None:
        return out
    step, img = camera
    if len(rows) != 1 or step != rows[0].step:
        raise ValueError("camera and maps must share a step")
    h = round(img.height * w / img.width)
    both = Image.new("RGB", (w, h + out.height))
    both.paste(img.resize((w, h)))
    both.paste(out, (0, h))
    return both


def paths(rows, finger, *, side=360):
    """Local contact center path in three orthogonal projections. Missing steps break lines."""
    from PIL import Image, ImageDraw

    out = Image.new("RGB", (side * 3, side + 50), "white")
    draw = ImageDraw.Draw(out)
    draw.text(
        (8, 5),
        f"{finger} local [mm] {rows[0].sim_time:.2f}-{rows[-1].sim_time:.2f} s",
        fill="black",
    )
    for j, (a, b) in enumerate(((0, 1), (0, 2), (1, 2))):
        draw.text(
            (side * j + 8, 24),
            "xyz"[a] + " right, " + "xyz"[b] + " up, +/-40 mm",
            fill="black",
        )
        prev = None
        last = None
        for r in rows:
            if last != r.step - 1:
                prev = None
            last = r.step
            k = list(r.fingers).index(finger)
            for p, valid in zip(r.contact_pos[:, k], r.contact_pos_valid[:, k]):
                if not valid:
                    prev = None
                    continue
                xy = (side * (j + 0.5 + p[a] / 0.08), 45 + side * (0.5 - p[b] / 0.08))
                if prev is not None:
                    draw.line((*prev, *xy), fill="#185c94", width=2)
                draw.point(xy, fill="black")
                prev = xy
    return out


def hand_view(row, *, pixels=500, newton_mm=5):
    """Measured fingertip forces at valid centers, orthographic views of public hand geometry."""
    from PIL import Image, ImageDraw

    h = Hand(row.hand)
    out = Image.new("RGB", (3 * pixels, pixels + 52), "white")
    d = ImageDraw.Draw(out)
    d.text(
        (5, 4),
        f"palm frame   {row.sim_time:.3f} s   red force line {newton_mm} mm/N, endpoint marked",
        fill="black",
    )
    for j, (a, b) in enumerate(((0, 1), (0, 2), (1, 2))):
        d.text(
            (j * pixels + 7, 22),
            "xyz"[a] + " right, " + "xyz"[b] + " up   +/-220 mm",
            fill="black",
        )

        def project(x, j=j, a=a, b=b):
            return (pixels * (j + 0.5 + x[a] / 0.44), 45 + pixels * (0.5 - x[b] / 0.44))

        for parent, child, *_ in json.loads(str(_geometry()["chain"].item())):
            d.line(
                [project(h.pose[n][:3, 3]) for n in [parent, child]],
                fill="#3f6781",
                width=4,
            )
        if not len(row.sample_steps):
            continue
        for k, f in enumerate(row.fingers):
            if not (row.contact_pos_valid[-1, k] and row.force_valid[-1, k]):
                continue
            t = h.pose["right_" + f + "_elastomer"]
            start = transform(t, row.contact_pos[-1, k])
            end = start + transform(t, row.force[-1, k], True) * newton_mm * 0.001
            x, y = project(end)
            d.line([project(start), (x, y)], fill="red", width=3)
            d.ellipse((x - 3, y - 3, x + 3, y + 3), fill="red")
    return out


def contact_window(row):
    """Summarize one observed W01 window in finger order, without imputing samples.

    Per-finger states are -1 (unknown), 0 (absent) or 1 (present). Rows of load and
    contact correspond to the physical sample IDs. Image states apply only
    to the final sample. A transition is reported only across adjacent valid
    samples. No force threshold is applied to the images. A load transition
    of -1 means unloading, +1 loading, NaN no valid predecessor.
    The loaded fraction excludes unknown samples and is NaN if none are valid.
    """
    data = getattr(row, "tactile", row)
    names = tuple(row.fingers)
    maps = tuple(row.map_fingers)
    steps = np.asarray(data.sample_steps)
    if (len(names) != 5 or len(set(names)) != 5 or not set(maps) <= set(names)
            or len(set(maps)) != len(maps) or steps.ndim != 1
            or steps.dtype.kind not in "iu" or np.any(np.diff(steps.astype(np.int64)) <= 0)):
        raise ValueError("invalid W01 time or finger order")
    shape = (len(steps), len(names))

    def flags(key):
        out = np.full(shape, -1, np.int8)
        values = getattr(data, key, None)
        if values is not None:
            mask = np.asarray(getattr(data, key + "_valid"))
            if mask.dtype.kind != "b":
                raise ValueError("invalid tactile mask")
            values = np.asarray(values)
            if mask.shape != shape or values.shape != shape:
                raise ValueError("misaligned tactile samples")
            ok = mask & ((values == 0) | (values == 1))
            out[ok] = values[ok]
        return frozen(out)

    def spatial(key):
        out = np.full(len(names), -1, np.int8)
        values = getattr(data, key, None)
        if values is not None and len(steps):
            mask = np.asarray(getattr(data, key + "_valid"))
            if mask.dtype.kind != "b":
                raise ValueError("invalid tactile mask")
            values = np.asarray(values)
            if mask.shape != (len(maps),) or values.shape != (len(maps), 240, 240):
                raise ValueError("misaligned tactile maps")
            for name, image, ok in zip(maps, values, mask):
                if ok and np.isfinite(image).all() and image.min() >= 0:
                    out[names.index(name)] = int(image.max() > 0)
        return frozen(out)

    load = flags("loaded")
    changes = np.full(shape, np.nan)
    adjacent = np.diff(steps)[:, None] == 1
    valid = adjacent & (load[:-1] >= 0) & (load[1:] >= 0)
    changes[1:] = np.where(valid, np.diff(load, axis=0), np.nan)
    count = (load >= 0).sum(axis=0)
    fraction = np.divide(
        (load == 1).sum(axis=0), count, out=np.full(len(names), np.nan), where=count > 0
    )
    return Record(
        fingers=names, sample_steps=frozen(steps), loaded=load,
        valid_samples=frozen(count), loaded_fraction=frozen(fraction),
        in_contact=flags("in_contact"), load_change=frozen(changes),
        depth_present=spatial("depth"), code_present=spatial("tacmap"),
    )
