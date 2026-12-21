"""Model-free SDK acceptance check. All motion targets are generic postures or live FK."""
import time
from pathlib import Path

import numpy as np

from amp.experiments.robodojo.recorder import write_json
from amp.harnesses._sdk_amp1_basic import robolab_harness as rh


def exercise(ep, out: Path, *, rgbd=False):
    obs = ep.observe()
    write_json(out / "initial-observation.json", obs)
    names = list(obs["robot"]["hands"])
    left, right = (ep.ee(name) for name in names)
    results = {}

    def run(label, fn):
        try:
            result = fn()
            results[label] = {"ok": True, "result": result}
        except Exception as exc:
            results[label] = {"ok": False, "error": str(exc)}
        write_json(out / "interface.json", results)

    def state():
        o = ep.observe()
        return {"step": o["step"], "hands": o["robot"]["hands"], "held": o["held"],
                "poses": o["robot"]["end_effectors"], "tip_poses": o["robot"].get("tip_poses")}

    def preset(p):
        ep.hand_both(preset=p, duration=.48)
        after = state()
        for name in names:
            np.testing.assert_allclose(after["hands"][name]["cmd"], presets[p], atol=1e-6)
        return after

    def perception_sample():
        ep.reperceive()
        objects = ep.objects()
        return {"step": ep.observe()["step"], "notes": objects.notes,
                "objects": [{"id": o.id, "centroid": o.centroid, "size": o.size}
                            for o in objects]}

    if rgbd:
        run("initial_objects", perception_sample)
    presets = left.hand_presets()
    run("presets", lambda: {n: ep.ee(n).hand_presets() for n in names})
    for p in presets:
        run(p, lambda p=p: preset(p))
    run("pinch2_measure", lambda: preset("pinch2"))

    if rgbd:
        run("flexed_objects", perception_sample)

    def touch(**kwargs):
        start = time.monotonic()
        t = ep.tactile(**kwargs)
        elapsed = time.monotonic() - start

        def size(v):
            if isinstance(v, np.ndarray):
                return v.nbytes
            if isinstance(v, dict):
                return sum(size(a) for a in v.values())
            if isinstance(v, list):
                return sum(map(size, v))
            return 0

        return {"seconds": elapsed, "array_bytes": size(t), "pads": t["pads"], "pose": t["pose"],
                "fields": {k: list(v.shape) for k, v in t.items() if isinstance(v, np.ndarray)},
                "history": len(t["history"]),
                "history_fields": sorted(t["history"][-1]) if t["history"] else [],
                "nonzero_pixels": np.count_nonzero(t["tacmap"], axis=(1, 2))}

    for label, kw in (("all", {}), ("one", {"pad": names[0] + ".thumb"}),
                      ("history", {"history_s": .08}), ("chunk", {"chunk": "last"})):
        run("tactile_" + label, lambda kw=kw: touch(**kw))

    def geometry(name):
        h = ep.ee(name)
        current = h.fk()["tcp_pose"]
        top = h.top_down(current[:3], 30)
        side = h.side_pose(current[:3], 20)
        local = rh.quat_to_mat(current[3:])
        axes = h.pose_from_axes(current[:3], local[:, 0], local[:, 1])
        return {"fk": current, "top_down": top, "side_pose": side, "axes": axes,
                "waypoint_top_down": h.waypoint_top_down(1., current[:3], 30),
                "yaw": h.finger_yaw(top), "approach": h.approach_axis(top),
                "ik": h.ik(axes), "check": h.check(),
                "check_batch": h.check_batch([ep.observe()["robot"]["q"]]),
                "sphere_count": len(h.robot(hand={name: "point"})["spheres"])}
    for name in names:
        run("geometry_" + name, lambda name=name: geometry(name))

    def collision_filter():
        # A temporary perception object at a measured tip exercises the target-ID filter.
        # It has no corresponding simulated body and cannot affect the official scene.
        center = np.asarray(next(iter(state()["tip_poses"].values()))[:3])
        offsets = np.array([[x, y, z] for x in (-.006, .006) for y in (-.006, .006)
                            for z in (-.006, .006)])
        obj = ep.define_object(points=(center + offsets).tolist(), label="audit")
        try:
            return {"id": obj.id, "center": center, "check": left.check(),
                    "ignore": left.check(ignore=[obj.id]),
                    "batch": left.check_batch([ep.observe()["robot"]["q"]], ignore=[obj.id])}
        finally:
            ep.forget_object(obj.id)

    run("collision_filter", collision_filter)

    def single_finger():
        before = left.hand_state()
        reply = left.hand(fingers={"index": [0., 0., .1, 2.]}, duration=.48)
        after = left.hand_state()
        h = obs["embodiment"]["end_effectors"][0]["hand"]
        index = h["fingers"]["index"]
        assert reply["clipped"] == [index[-1]]
        other = [i for i, j in enumerate(h["joints"]) if j not in index]
        np.testing.assert_allclose(np.array(after["cmd"])[other], np.array(before["cmd"])[other])
        return {"before": before, "after": after, "clipped": reply["clipped"]}

    run("single_finger_clip", single_finger)
    for value in (True, False):
        run("compat_" + str(value), lambda value=value: (right.gripper(value, duration=.48), state())[1])

    def move():
        target = left.fk()["tcp_pose"]
        # A small world displacement at the measured orientation.
        target = rh.offset_pose(target, dz=.008)
        left.move_to(target, 1., hand="pinch2")
        return {"target": target, **state()}
    run("move_to", move)
    run("waypoint", lambda: (left.execute([rh.waypoint(.6, left.fk()["tcp_pose"],
                                                       hand={names[0]: "point"})]), state())[1])
    run("move_both", lambda: (ep.move_both({n: ep.ee(n).fk()["tcp_pose"] for n in names}, 1.,
                              hand=dict.fromkeys(names, "pinch2")), state())[1])

    def orient(kind):
        targets = {}
        for n in names:
            h = ep.ee(n)
            pos = h.fk()["tcp_pose"][:3]
            targets[n] = h.top_down(pos, -85) if kind == "top" else h.side_pose(pos, 180, 85)
        ep.move_both(targets, .8)
        return {"targets": targets, **state()}

    for kind in ("top", "side"):
        run("orientation_" + kind, lambda kind=kind: orient(kind))

    def contact_check():
        # A short downward translation from each live TCP with the current hand command held.
        # The test only reads SDK data and never commands a closure on an object.
        starts = {n: ep.ee(n).fk()["tcp_pose"] for n in names}
        samples = []

        def translate(dz, dy=0.):
            # Leave time for the return, home and their controller settling steps.
            if ep.budget()["steps_left"] * obs["control_dt"] < .64 + 1.2 + 1.5 + 3*.36:
                samples.append({"dz": dz, "dy": dy, "skipped": "reserved return and home steps"})
                return False, False
            # Mirror the small lateral workspace test about the robot's sagittal plane.
            targets = {n: rh.offset_pose(starts[n], dz=dz, dy=sign*dy)
                       for n, sign in zip(names, (1, -1))}
            waypoints = {n: [rh.waypoint(.64, p)] for n, p in targets.items()}
            preview = ep.preview_both(waypoints)
            if not preview["ok"]:
                samples.append({"dz": dz, "dy": dy, "refused": rh.explain(preview)})
                return False, False
            ep.execute_both(waypoints)
            t = ep.tactile(chunk="last")
            peaks = np.max([np.max(np.linalg.norm(w["force"], axis=-1), axis=0)
                            for w in t["history"]], axis=0)
            pixels = np.count_nonzero(t["tacmap"], axis=(1, 2))
            samples.append({"dz": dz, "dy": dy, **state(), "check": {n: ep.ee(n).check() for n in names},
                            "pads": t["pads"], "pixels": pixels, "force_peak_N": peaks})
            return True, bool(np.any(pixels) or np.any(peaks >= .5))

        lowest = 0.
        for dz in (-.035, -.050, -.070):
            moved, touched = translate(dz)
            if touched or not moved:
                break
            lowest = dz
        if not touched:
            for dy in (.025, -.025):
                _, touched = translate(lowest, dy)
                if touched:
                    break
        ep.move_both(starts, 1.2)
        return samples

    run("contact_check", contact_check)
    run("home", lambda: (ep.home(1.5), state())[1])

    def cameras():
        result = {}
        for name, c in ep.observe()["cameras"].items():
            rgb = ep.rgb(name)
            result[name] = {"shape": list(rgb.shape), "fields": list(c)}
            if rgbd:
                camera = ep.camera(name)
                depth = ep.depth(name)
                cloud = ep.cloud(cams=name)
                valid = np.isfinite(depth) & (depth > 0)
                if not valid.any() or not len(cloud.xyz) or not np.isfinite(cloud.xyz).all():
                    raise ValueError(f"{name}: no usable depth or cloud")
                result[name].update(K=camera.K, valid_depth_pixels=int(valid.sum()),
                                    depth_shape=depth.shape, cloud_points=len(cloud.xyz))
                continue
            try:
                ep.camera(name)
            except (KeyError, ValueError, rh.HarnessError) as exc:
                result[name]["calibration_error"] = str(exc)
        return result
    run("cameras", cameras)
    run("perception", lambda: {"objects": ep.objects().ids(), "cloud_points": len(ep.cloud().xyz)})
    if rgbd:
        def segment_visible():
            cam = ep.camera("cam_head")
            for obj in ep.objects():
                uv, z = cam.project(np.asarray(obj.centroid)[None])
                if z[0] <= 0 or not (0 <= uv[0, 0] < cam.width and 0 <= uv[0, 1] < cam.height):
                    continue
                try:
                    found = ep.segment(cam.name, *map(float, uv[0]))
                except rh.HarnessError:
                    continue
                ep.forget_object(found.id)
                return {"id": found.id}
            raise ValueError("no visible object could be segmented")
        run("segment", segment_visible)
        return all(r["ok"] for r in results.values())
    cam = next(iter(obs["cameras"]))
    try:
        ep.segment(cam, obs["cameras"][cam]["width"] // 2, obs["cameras"][cam]["height"] // 2)
        results["segment"] = {"ok": False, "error": "unexpected segment from RGB alone"}
    except rh.HarnessError as exc:
        results["segment"] = {"ok": True, "expected_error": str(exc)}
    write_json(out / "interface.json", results)
    return all(r["ok"] for r in results.values())
