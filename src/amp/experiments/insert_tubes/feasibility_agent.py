"""Operator-only scripted P13-D agent. Sends motion and hand commands through Episode."""

import time

import numpy as np
from scipy.spatial.transform import Rotation

from amp.harnesses._sdk_amp1_basic.robolab_harness.geometry import T_to_pose
from amp.harnesses._sdk_amp1_basic.robolab_harness.mobile import Episode as JointEpisode
from amp.robots.robodojo.frames import T_ROOT_WORLD
from amp.robots.robodojo.sharpa_w01 import PRESETS

from .sharpa_agent import CLOSE, PRE, SQUEEZE


def head_visibility(ep, state, hole_geometry):
    """Fraction of target-surface probes in frame with no closer RGB-D return."""
    camera = ep.camera("cam_head", depth=True)
    depth = ep.depth("cam_head")
    holes = hole_geometry["holes"]
    x, y = np.meshgrid(np.linspace(-0.097, 0.097, 51), np.linspace(-0.043, 0.043, 25))
    xy = np.column_stack((x.ravel(), y.ravel()))
    for h in holes:
        xy = xy[
            np.linalg.norm(xy - h["center_xy_m"], axis=1)
            > h["inscribed_radius_m"] + 0.001
        ]
    top = np.column_stack((xy, np.full(len(xy), hole_geometry["top_z_m"])))
    angle = np.linspace(0, 2 * np.pi, 32, endpoint=False)
    z, theta = np.meshgrid(np.linspace(0.012, 0.094, 24), angle)
    body = np.stack((0.014 * np.cos(theta), z, 0.014 * np.sin(theta)), axis=-1).reshape(
        -1, 3
    )
    normals = np.stack(
        (np.cos(theta), np.zeros(theta.shape), np.sin(theta)), axis=-1
    ).reshape(-1, 3)
    result = {}
    for key, local in [("rack", top), ("tube", body)]:
        T = T_ROOT_WORLD @ state[key]
        pts = local @ T[:3, :3].T + T[:3, 3]
        if key == "tube":
            pts = pts[
                np.einsum("ij,ij->i", normals @ T[:3, :3].T, camera.position - pts) > 0
            ]
        uv, dist = camera.project(pts)
        u, v = np.rint(uv).astype(int).T
        inside = (
            (dist > 0) & (u >= 0) & (u < camera.width) & (v >= 0) & (v < camera.height)
        )
        seen = depth[v[inside], u[inside]]
        clear = (seen > 0) & (seen >= dist[inside] - 0.006)
        result[key] = {
            "probes": len(pts),
            "in_frame": int(inside.sum()),
            "visible": int(clear.sum()),
        }
    return result


def exercise(ep, trial, state, results):
    protocol = trial.get("protocol", "guided-v3")
    results["protocol"] = protocol
    deadline = time.monotonic() + 120
    while "tube" not in state:
        if time.monotonic() > deadline:
            raise TimeoutError("initial native sample")
        time.sleep(0.02)
    ep.observe()
    import json
    from importlib.resources import files

    hole_geometry = json.loads(
        files("amp.experiments.insert_tubes").joinpath("sharpa_rack.json").read_text()
    )
    results["head_visibility"] = {"home": head_visibility(ep, state, hole_geometry)}
    hand = ep.ee("left_hand")
    target = state["tube"] @ np.asarray(trial["tube_T_tcp"])

    def move(label, T, duration, grip=None):
        state["phase"] = label
        goal = T_to_pose(T_ROOT_WORLD @ T).tolist()
        refreshed = False
        for _ in range(3 if protocol == "initial" else 4):
            wp = hand.waypoint(duration, goal, hand=grip)
            pv = hand.preview([wp])
            issues = [x for x in pv.get("issues", []) if x.get("severity") == "error"]
            if issues and pv.get("min_duration", 0) > duration:
                duration = pv["min_duration"] * 1.10 + 0.08
                continue
            if (
                protocol != "initial"
                and issues
                and not refreshed
                and any(x.get("kind") == "collision" for x in issues)
            ):
                scene = ep.reperceive()
                results.setdefault("preview_retry", []).append(
                    {
                        "phase": label,
                        "issue": issues[0]["message"],
                        "objects": [o.id for o in scene],
                    }
                )
                refreshed = True
                continue
            if issues and label in ("approach", "above_hole"):
                sols = hand.ik(goal, max=8)["solutions"]
                for sol in sorted(
                    sols, key=lambda s: np.linalg.norm(np.array(s["q"]) - state["q"])
                ):
                    if sol["pos_err_mm"] >= 2 or sol["rot_err_deg"] >= 2:
                        continue
                    try:
                        JointEpisode.move_joints(
                            ep, "left_hand", sol["q"], duration=max(duration, 3.6)
                        )
                        return
                    except RuntimeError:
                        continue
            if issues:
                raise RuntimeError(f"{label}: " + str(issues[:2]))
            hand.execute([wp], timeout_s=300)
            return
        raise RuntimeError(f"{label}: velocity")

    def offset(T, z):
        v = T.copy()
        v[2, 3] += z
        return v

    above = offset(target, 0.10)
    move("approach", above, 2.4)
    state["phase"] = "preshape"
    hand.hand(trial.get("pre", PRE), duration=0.40)
    # Feedback measured after the preshape. Correct static gravity tracking in position.
    correction = np.clip(above[:3, 3] - state["tcp"][:3, 3], -0.022, 0.022)
    goal = target.copy()
    goal[:3, 3] += correction
    move("descend", goal, 1.5, trial.get("pre", PRE))
    for index in range(2):
        error = target[:3, 3] - state["tcp"][:3, 3]
        if np.linalg.norm(error) < 0.002:
            break
        goal[:3, 3] += np.clip(error, -0.012, 0.012)
        move("trim" + str(index), goal, 0.45, trial.get("pre", PRE))
    results["head_visibility"]["approach"] = head_visibility(ep, state, hole_geometry)
    state["phase"] = "close"
    hand.hand(trial.get("close", CLOSE), duration=0.48)
    state["phase"] = "squeeze"
    hand.hand(trial.get("squeeze", SQUEEZE), duration=0.48)

    def evidence():
        t = ep.tactile()
        tips = [t["pads"].index("left_hand." + k) for k in ("thumb", "index")]
        force = np.linalg.norm(t["force"], axis=-1)
        loaded = (
            (t["in_contact"][-2:, tips] > 0)
            & t["valid"]["in_contact"][-2:, tips]
            & t["valid"]["force"][-2:, tips]
            & (force[-2:, tips] >= 0.1)
        )
        return {
            "opposed_contact": bool(len(loaded) == 2 and loaded.all()),
            "pixels": np.count_nonzero(t["tacmap"], axis=(1, 2)).tolist(),
            "forces": np.linalg.norm(t["force"], axis=-1).max(axis=0).tolist(),
            "held": ep.observe()["held"],
        }

    results["close"] = evidence()
    if not (
        results["close"]["opposed_contact"]
        or (results["close"]["held"] or {}).get("object")
    ):
        results["outcome"] = "no_contact_at_close"
        return
    move("lift", offset(goal, 0.13), 1.4, trial.get("squeeze", SQUEEZE))
    results["lift"] = evidence()
    if not (state["metrics"]["held"] and state["metrics"]["lift_m"] > 0.03):
        results["outcome"] = "lost_at_lift"
        return
    grasp = np.linalg.solve(state["tcp"], state["tube"])
    results["T_tcp_tube"] = grasp.tolist()
    results["q_lift"] = state["q"].tolist()
    hole = state["rack"] @ np.r_[trial["hole_xy"], trial["rack_top"], 1.0]
    # Choose yaw by SDK IK; preserve the measured grasp during transport.
    rows = []
    for yaw in range(-180, 180, 15):
        obj = np.eye(4)
        obj[:3, :3] = (
            Rotation.from_euler("Z", yaw, degrees=True).as_matrix()
            @ Rotation.from_euler("X", 90, degrees=True).as_matrix()
        )
        obj[:3, 3] = hole[:3] + [0, 0, 0.075]
        T = obj @ np.linalg.inv(grasp)
        rows.append(T)
    ranked = sorted(
        rows,
        key=lambda t: Rotation.from_matrix(
            t[:3, :3].T @ state["tcp"][:3, :3]
        ).magnitude(),
    )
    for T in ranked:
        try:
            move("above_hole", T, 2.0, trial.get("squeeze", SQUEEZE))
            break
        except RuntimeError:
            continue
    else:
        results["outcome"] = "no_sdk_transport"
        return
    # Correct relative to the *commanded* TCP; otherwise stationary gravity sag
    # is added again at every waypoint. Stop on lost contact or a rejected plan.
    commanded = T.copy()
    stages = [
        ("align", 0.035, 0.7),
        ("axis", 0.020, 0.55),
        ("entry", 0.003, 0.55),
        ("insert", -0.028, 0.78),
        ("seat", -0.051, 0.78),
    ]
    if protocol == "initial":
        stages = [
            ("align", 0.04, 1.0),
            ("entry", 0.002, 1.0),
            ("insert", -0.05, 1.0),
            ("seat", -0.052, 1.0),
        ]
    for label, height, duration in stages:
        measured = state["tube"]
        delta_rot = Rotation.align_vectors([[0, 0, 1]], [measured[:3, 1]])[
            0
        ].as_matrix()
        dest = (state["tcp"] if protocol == "initial" else commanded).copy()
        dest[:3, :3] = delta_rot @ dest[:3, :3]
        arm = state["tcp"][:3, 3] - measured[:3, 3]
        dest[:3, 3] += (
            hole[:3] + [0, 0, height] - measured[:3, 3] + (delta_rot - np.eye(3)) @ arm
        )
        try:
            move(label, dest, duration, trial.get("squeeze", SQUEEZE))
        except RuntimeError as exc:
            # For a vertical, centred tube already at the mouth, reduce squeeze
            # gradually to feed it axially under gravity while the fingers guide it.
            # A rejected arm motion never reaches the native controller.
            dr = float(np.linalg.norm(measured[:2, 3] - hole[:2]))
            tilt = float(np.rad2deg(np.arccos(np.clip(measured[2, 1], -1, 1))))
            height_now = float(measured[2, 3] - hole[2])
            if not (
                protocol == "guided-v3"
                and label in ("insert", "seat")
                and "collision" in str(exc)
                and dr < 0.0025
                and tilt < 3.0
                and -0.04 < height_now < 0.009
            ):
                raise
            results["gravity_feed"] = {
                "radius_mm": dr * 1000,
                "tilt_deg": tilt,
                "above_mm": height_now * 1000,
                "rejected": str(exc),
            }
            squeeze = np.asarray(trial.get("squeeze", SQUEEZE))
            pre = np.asarray(trial.get("pre", PRE))
            for fraction in (0.2, 0.45, 0.7, 1.0):
                state["phase"] = "feed-" + str(fraction)
                hand.hand(
                    (squeeze + fraction * (pre - squeeze)).tolist(), duration=0.36
                )
                if all(state["metrics"]["official"]):
                    break
            if not all(state["metrics"]["official"]):
                results["outcome"] = "gravity_feed_not_seated"
                return
            break
        commanded = dest
        if (
            protocol != "initial"
            and not state["metrics"]["held"]
            and state["metrics"]["score"] < 75
        ):
            results["outcome"] = "lost_at_" + label
            return
    state["phase"] = "release"
    hand.hand(list(PRESETS["open"]), duration=0.6)
    move("retreat", offset(state["tcp"], 0.10), 1.0)
    results["outcome"] = "completed"
