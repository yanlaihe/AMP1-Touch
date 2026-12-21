"""Extract ONLY the W01 hand geometry. Never inspect the simulation scene."""

import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from amp.robots.robodojo.sharpa_w01 import JOINTS, T_EE_TCP


def bundle(robot, skin, output):
    stage = Usd.Stage.Open(str(robot / "robot.usdc"))
    cache = UsdGeom.XformCache()

    def world(p):
        return np.asarray(cache.GetLocalToWorldTransform(p)).T

    data = {"tcp": np.reshape(T_EE_TCP["right"], (4, 4))}
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        link = str(prim.GetPath()).split("/")[2]
        if not link.startswith("right_") or link in (
            "right_hand_wrist",
            "right_hand_flange",
        ):
            continue
        local = np.linalg.inv(world(stage.GetPrimAtPath("/Robot/" + link))) @ world(
            prim
        )
        vertices = (
            np.asarray(prim.GetAttribute("points").Get()) @ local[:3, :3].T
            + local[:3, 3]
        )
        assert link not in data
        hull = ConvexHull(vertices)
        data[link] = np.unique(hull.equations.round(12), axis=0)
        data["vertices_" + link] = vertices[hull.vertices]
    chain = []
    known = {"right_hand_C_MC"}
    for j in ET.parse(robot / "robot.urdf").findall("joint"):
        parent = j.find("parent").get("link")
        if parent not in known:
            continue
        child = j.find("child").get("link")
        known.add(child)
        origin = j.find("origin")
        T = np.eye(4)
        T[:3, :3] = Rotation.from_euler(
            "xyz", np.fromstring(origin.get("rpy"), sep=" ")
        ).as_matrix()
        T[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
        idx = None if j.get("type") == "fixed" else JOINTS["right"].index(j.get("name"))
        axis = (
            [] if idx is None else list(map(float, j.find("axis").get("xyz").split()))
        )
        chain.append([parent, child, idx, axis, T.tolist()])
    assert sorted(r[2] for r in chain if r[2] is not None) == list(range(22))
    data["chain"] = json.dumps(chain)
    data["joints"] = JOINTS["right"]
    for tag in ("TH", "4F"):
        p, n = [
            np.load(skin / f"tactileSensor_map_{tag}_{k}.npy").astype(float)
            for k in ("point", "normal")
        ]
        ok = np.linalg.norm(n, axis=2) > 0.5
        p *= 0.001
        n[ok] /= np.linalg.norm(n[ok], axis=1)[:, None]
        # Share each valid pixel-grid triangle across its three vertices.
        area = np.zeros(ok.shape)
        for tri in ((0, 1, 2), (1, 2, 3)):
            slices = [
                (slice(i // 2, 239 + i // 2), slice(i % 2, 239 + i % 2)) for i in tri
            ]
            a, b, c = (p[s] for s in slices)
            weight = np.linalg.norm(np.cross(b - a, c - a), axis=2) / 6
            weight[~np.logical_and.reduce([ok[s] for s in slices])] = 0
            for s in slices:
                area[s] += weight
        data[tag + "p"], data[tag + "n"], data[tag + "area"] = p, n, area
    np.savez_compressed(output, **data)


if __name__ == "__main__":
    bundle(*map(Path, sys.argv[1:]))
