"""Build the SDK bundle before any task objects exist. Only robot-local geometry is exported."""

import json
import os
import xml.etree.ElementTree as ET
from pathlib import Path
from tempfile import NamedTemporaryFile

import newton as n
import numpy as np
from scipy.spatial import ConvexHull

from amp.robots.robodojo.description import _origin
from amp.robots.robodojo.newton_worker import Pads
from amp.robots.robodojo.sharpa_w01 import JOINTS, T_EE_TCP

from .w01 import make_adapter, matrix, robot


def build(path, assets, spec, mount):
    pads = Pads(assets)
    builder = n.ModelBuilder()
    bodies, _, _ = robot(builder, path, assets, pads, spec, mount)
    chain = []
    known = {"right_hand_C_MC"}
    for joint in ET.parse(path / "robot.urdf").findall("joint"):
        parent = joint.find("parent").get("link")
        if parent not in known:
            continue
        child = joint.find("child").get("link")
        known.add(child)
        i = None if joint.get("type") == "fixed" else JOINTS["right"].index(joint.get("name"))
        axis = [] if i is None else list(map(float, joint.find("axis").get("xyz").split()))
        chain.append([parent, child, i, axis, _origin(joint.find("origin")).tolist()])
    if sorted(r[2] for r in chain if r[2] is not None) != list(range(22)):
        raise ValueError("incomplete W01 kinematic chain")
    data = {
        "tcp": np.reshape(T_EE_TCP["right"], (4, 4)),
        "joints": JOINTS["right"],
        "chain": json.dumps(chain),
    }
    # SDK gap() uses one conservative hull per link. Physics retains all convex parts.
    for link in sorted(known):
        parts = []
        for j, body in enumerate(builder.shape_body):
            if body != bodies[link] or not builder.shape_flags[j] & n.ShapeFlags.COLLIDE_SHAPES:
                continue
            t = matrix(np.asarray(builder.shape_transform[j]))
            vertices = builder.shape_source[j].vertices * np.asarray(builder.shape_scale[j])
            parts.append(vertices @ t[:3, :3].T + t[:3, 3])
        if parts:
            vertices = np.concatenate(parts)
            hull = ConvexHull(vertices)
            data[link] = np.unique(hull.equations.round(12), axis=0)
            data["vertices_" + link] = vertices[hull.vertices]
    for tag, family in (("TH", "thumb"), ("4F", "finger")):
        mask = pads.layouts[family + "_mask"]
        p = np.zeros((*mask.shape, 3))
        normals = np.zeros_like(p)
        p[mask] = pads.layouts[family + "_points"]
        normals[mask] = pads.layouts[family + "_normals"]
        normals[mask] /= np.linalg.norm(normals[mask], axis=-1, keepdims=True)
        area = np.zeros(mask.shape)
        for tri in ((0, 1, 2), (1, 2, 3)):
            cells = [(slice(i // 2, 239 + i // 2), slice(i % 2, 239 + i % 2)) for i in tri]
            a, b, c = (p[s] for s in cells)
            share = np.linalg.norm(np.cross(b - a, c - a), axis=-1) / 6
            share[~np.logical_and.reduce([mask[s] for s in cells])] = 0
            for s in cells:
                area[s] += share
        if not np.array_equal(area > 0, mask) or not np.isfinite(normals).all():
            raise ValueError("bad W01 taxel geometry")
        data[tag + "p"], data[tag + "n"], data[tag + "area"] = p, normals, area
    return data


def prepare(output):
    a = make_adapter()
    mount = np.reshape(a.robot[0].joints[0].origin, (4, 4))[:3, 3]
    data = build(
        Path(os.environ["AMP_NEWTON_ROBOT"]).resolve(),
        Path(os.environ["AMP_NEWTON_ASSETS"]),
        a.spec,
        mount,
    )
    path = Path(output)
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        np.savez_compressed(tmp, **data)
    os.replace(tmp.name, path)
    return path
