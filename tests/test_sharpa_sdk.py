"""Sharpa SDK requests, rendering and materialized prompts, without a live robot or socket."""

import io
import json
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.parse import parse_qs, urlsplit

import numpy as np

from amp.gateway.policy import load_policy
from amp.harnesses import overlays, registry
from amp.harnesses._sdk_amp1_basic import robolab_harness as rh
from amp.harnesses._sdk_amp1_basic.robolab_harness import _robot, client, render, tlf
from amp.robot_server import task_notes
from amp.robots.robodojo.embodiment import robodojo_dual_x5
from amp.robots.robodojo.sharpa_w01 import robodojo_dual_x5_sharpa
from tools.generate_sharpa_references import generate

CONTROL = "amp1_basic_rgb_only_nocal_rdrecipe_rdnotes_hand_sharpa"
TOUCH = CONTROL + "_touch_tacmap"
POSE = [.2, 0., .3, 1., 0., 0., 0.]


class Wire:
    """In-memory urllib opener. Keep the server's hand command until the next action."""

    def __init__(self, spec, single=False):
        self.calls = []
        self.links = {}
        self.geometry = {"ok": True, "spheres": []}
        emb = spec.to_dict()
        if single:
            emb["end_effectors"] = emb["end_effectors"][:1]
        self.specs = {e.name: e.hand for e in spec.end_effectors if e.hand}
        robot = {"tcp_pose": POSE, "ee_pose": POSE, "end_effectors": {}}
        for e in emb["end_effectors"]:
            name = e["name"]
            state = {"tcp_pose": POSE, "ee_pose": POSE}
            if e.get("hand"):
                hand = self.specs[name]
                e["hand"] = {k: getattr(hand, k) for k in
                             ("joints", "fingers", "tips", "lower", "upper",
                              "soft_lower", "soft_upper", "default_preset")}
                e["hand"]["presets"] = list(hand.presets)
                initial = list(hand.presets[hand.default_preset])
                robot.setdefault("hands", {})[name] = {"q": initial, "cmd": initial}
                for i, (tip, elastomer) in enumerate(hand.tips.values()):
                    self.links[tip] = [.28, i * .01, .32, *POSE[3:]]
                    self.links[elastomer] = [.27, i * .01, .32, *POSE[3:]]
                    self.links[tip.removesuffix("_fingertip") + "_PP"] = [.23, i * .01, .31, *POSE[3:]]
            else:
                state.update(gripper_measured=.4, gripper_cmd=1)
            robot["end_effectors"][name] = state
        self.obs = {"robot": robot, "embodiment": emb, "cameras": {}, "last_chunk": None}

    def open(self, req, timeout):
        url = urlsplit(req.full_url)
        path = url.path.lstrip("/")
        body = json.loads(req.data) if req.data else None
        self.calls.append((req.method, path, body, parse_qs(url.query), dict(req.header_items())))
        try:
            reply = self.dispatch(path, body, parse_qs(url.query))
        except ValueError as e:
            msg = json.dumps({"message": str(e)}).encode()
            raise HTTPError(req.full_url, 400, str(e), {}, io.BytesIO(msg)) from None
        stream = io.BytesIO(reply if isinstance(reply, bytes) else json.dumps(reply).encode())
        stream.status, stream.headers = 200, {}
        return stream

    def dispatch(self, path, body, query):
        if path == "api/agent/observation":
            return self.obs
        if path == "api/agent/wait":
            return {"observation": self.obs}
        if path == "api/agent/fk":
            return {"link_poses": self.links}
        if path == "api/agent/robot":
            return self.geometry
        if path == "api/scene":
            return tlf.encode({})
        if path == "api/gripper":
            states = self.obs["robot"].get("hands", {})
            selected = body.get("ee") or next(iter(self.obs["robot"]["end_effectors"]))
            for name in states if selected == "*" else (selected,):
                if name in states:
                    preset = "power" if body["closed"] else "open"
                    states[name]["cmd"] = list(self.specs[name].presets[preset])
            return {"ok": True}
        if path in ("api/plan/execute", "api/plan/preview"):
            return {"ok": True}
        if path not in ("api/hand", "api/hand/presets"):
            raise AssertionError(path)
        states = self.obs["robot"].get("hands", {})
        ee = body["ee"] if body else query.get("ee", [None])[0]
        if ee is None and len(states) == 1:
            ee = next(iter(states))
        if ee not in states:
            raise ValueError("specify a hand ee")
        spec = self.specs[ee]
        if path.endswith("/presets"):
            return spec.presets
        if set(body) != {"ee", "q", "fingers", "preset", "duration"}:
            raise AssertionError(body)
        if sum(body[k] is not None for k in ("q", "fingers", "preset")) != 1:
            raise ValueError("choose one hand target")
        if body["fingers"] is not None:
            target = list(states[ee]["cmd"])
            for finger, part in body["fingers"].items():
                for joint, value in zip(spec.fingers[finger], part, strict=True):
                    target[spec.joints.index(joint)] = value
        elif body["preset"] is not None:
            target = spec.presets[body["preset"]]
        else:
            target = body["q"]
        if len(target) != len(spec.joints):
            raise ValueError("wrong hand q length")
        clipped = np.clip(target, spec.soft_lower, spec.soft_upper)
        states[ee].update(cmd=clipped.tolist(), q=(clipped * .95).tolist())
        self.obs["last_chunk"] = {"chunk_id": 7, "status": "done"}
        return {"ok": True, "chunk_id": 7,
                "clipped": [j for j, a, b in zip(spec.joints, target, clipped) if a != b]}


class SDKTests(unittest.TestCase):
    def episode(self, spec=None, single=False):
        transport = Wire(spec or robodojo_dual_x5_sharpa(), single)
        self.addCleanup(_robot.activate, _robot.DROID)
        self.enterContext(patch.object(client, "_OPENER", transport))
        ep = rh.Episode("http://memory/", info={"action_receipts": True})
        ep.observe()
        return ep, transport

    def test_hand_round_trip_and_bound_ee(self):
        ep, wire = self.episode()
        right = ep.ee("right_hand")
        self.assertEqual(ep.hand_presets("right_hand"), right.hand_presets())
        self.assertEqual(wire.calls[-1][:4], ("GET", "api/hand/presets", None, {"ee": ["right_hand"]}))
        presets = right.hand_presets()
        right.hand(preset="power")
        old = right.hand_state()["cmd"]
        reply = right.hand(fingers={"index": np.full(4, 3.)}, duration=.3)
        self.assertEqual(wire.calls[-2][:4], ("POST", "api/hand", {
            "ee": "right_hand", "q": None, "fingers": {"index": [3.] * 4},
            "preset": None, "duration": .3}, {}))
        self.assertIn("X-amp-action-id", wire.calls[-2][4])
        self.assertEqual(reply["last_chunk"], {"chunk_id": 7, "status": "done"})
        hand = ep._robot.end_effectors[1].hand
        self.assertEqual(tuple(reply["clipped"]), hand.fingers["index"])
        state = ep.hand_state("right_hand")
        self.assertNotEqual(state["cmd"], state["q"])
        for i, name in enumerate(hand.joints):
            expected = hand.soft_upper[i] if name in reply["clipped"] else old[i]
            self.assertEqual(state["cmd"][i], expected)
        self.assertEqual(ep.hand_state("left_hand")["cmd"], presets["open"])
        wire.obs["held"] = {"object": "part", "reason": "tacmap", "ees": ["right_hand"]}
        self.assertEqual(set(right.hand_state()), {"cmd", "q"})
        self.assertEqual(ep.observe()["held"], wire.obs["held"])
        right.hand(np.array(presets["point"]))
        self.assertEqual(right.hand_state()["cmd"], presets["point"])

    def test_selection_and_errors(self):
        ep, wire = self.episode()
        for method in (lambda: ep.hand(preset="open"), ep.hand_presets):
            with self.assertRaisesRegex(rh.HarnessError, "specify a hand ee"):
                method()
        with self.assertRaisesRegex(ValueError, "select ee"):
            ep.hand_state()
        before = len(wire.calls)
        for kwargs in ({}, {"q": [0.], "preset": "open"}, {"fingers": {}}):
            with self.assertRaises(ValueError):
                ep.hand(**kwargs)
        self.assertEqual(len(wire.calls), before)
        with self.assertRaisesRegex(rh.HarnessError, "wrong hand q length"):
            ep.hand([0.], ee="right_hand")
        ep, wire = self.episode(single=True)
        ep.hand(preset="point")
        self.assertIsNone(wire.calls[-2][2]["ee"])
        self.assertEqual(ep.hand_state()["cmd"], ep.hand_presets()["point"])
        ep.hand_both(preset="open", wait=False)
        self.assertEqual(wire.calls[-1][2]["waypoints"][0]["hand"], {"left_hand": "open"})

    def test_plans_geometry_and_compatibility_commands(self):
        ep, wire = self.episode()
        name = "right_hand"
        h = ep.ee(name)
        q = np.arange(22) / 20
        self.assertEqual(rh.waypoint(1, POSE, hand={name: q})["hand"], {name: q.tolist()})
        self.assertEqual(h.waypoint(1, POSE, hand="point")["hand"], {name: "point"})
        h.move_to(POSE, 1, hand="pinch2", wait=False)
        for _, _, plan, _, _ in [c for c in wire.calls if c[1].startswith("api/plan/")]:
            self.assertEqual(plan["ee"], name)
            self.assertEqual(plan["waypoints"][0]["hand"], {name: "pinch2"})
            self.assertNotIn("gripper", plan["waypoints"][0])
        hands = {"left_hand": "open", name: q}
        ep.hand_both(hands, wait=False)
        wps = wire.calls[-1][2]["ee_waypoints"]
        self.assertEqual(wps[name][0]["hand"], {name: q.tolist()})
        self.assertEqual(wps["left_hand"][0]["hand"], {"left_hand": "open"})
        ep.move_both(dict.fromkeys(hands, POSE), 1, hand={name: "open"}, wait=False)
        self.assertNotIn("hand", wire.calls[-1][2]["ee_waypoints"]["left_hand"][0])
        h.robot([0] * 6, hand=q)
        self.assertEqual(wire.calls[-1][2], {"ee": name, "q": [0.] * 6, "hand": {name: q.tolist()}})
        h.gripper(True, wait=False)
        self.assertEqual(wire.calls[-1][1:3], ("api/gripper", {"closed": True, "duration": 1., "ee": name}))
        self.assertEqual(h.hand_state()["cmd"], h.hand_presets()["power"])
        ep.gripper_both(False, wait=False)
        self.assertEqual(wire.calls[-1][1:3], ("api/gripper", {"closed": False, "duration": 1., "ee": "*"}))
        self.assertEqual(h.hand_state()["cmd"], h.hand_presets()["open"])

    def test_signed_w01_geometry_for_each_hand(self):
        ep, _ = self.episode()
        for ee in robodojo_dual_x5_sharpa().end_effectors:
            h = ep.ee(ee.name)
            top = h.top_down([0, 0, 0], 30)
            R = rh.quat_to_mat(top[3:])
            closing = -np.array([np.cos(np.pi/6), np.sin(np.pi/6), 0.])
            np.testing.assert_allclose(R[:, 1], closing, atol=1e-12)
            np.testing.assert_allclose(h.approach_axis(top), [0, 0, -1], atol=1e-12)
            self.assertAlmostEqual(h.finger_yaw(top), 30.)
            np.testing.assert_allclose(h.waypoint_top_down(1, top[:3], 30)["quat"], top[3:])
            axes = h.pose_from_axes(top[:3], [0, 0, -1], closing + [0, 0, .3])
            np.testing.assert_allclose(rh.quat_to_mat(axes[3:]), R, atol=1e-12)
            s = ee.hand.thumb_axis_sign
            np.testing.assert_allclose(s * R[:, 1], closing * (-1 if ee.arm == "left" else 1),
                                       atol=1e-12)

    def test_scene_uses_finger_links(self):
        ep, wire = self.episode()
        wire.obs["cameras"]["head"] = {"width": 8, "height": 6}
        scene = ep.scene(with_cloud=False)
        self.assertEqual(len(scene.hand_chains), 10)
        self.assertEqual(scene.hand_chains[0], [POSE[:3], wire.links["left_thumb_PP"][:3],
                         wire.links["left_thumb_elastomer"][:3], wire.links["left_thumb_fingertip"][:3]])
        with patch.object(render, "gripper_tris", side_effect=AssertionError("two-finger glyph")):
            with_hand = ep.render(scene=scene, layers=["gripper"], size=(160, 120))
            without = ep.render(scene=scene, layers=[], size=(160, 120))
        self.assertTrue(np.any(np.asarray(with_hand) != np.asarray(without)))
        # When robot geometry includes the link poses, use the same sample for both layers.
        wire.calls.clear()
        wire.geometry["link_poses"] = wire.links
        self.assertEqual(ep.scene(with_cloud=False).hand_chains, scene.hand_chains)
        self.assertFalse(any(c[1] == "api/agent/fk" for c in wire.calls))

    def test_parallel_gripper_paths(self):
        ep, wire = self.episode(robodojo_dual_x5())
        self.assertNotIn("hands", ep.observe()["robot"])
        right = ep.ee("right_hand")
        right.move_to(POSE, 2, wait=False)
        self.assertEqual(wire.calls[-1][2]["waypoints"], [rh.waypoint(2, POSE, 1)])
        ep.gripper(False, wait=False)
        self.assertEqual(wire.calls[-1][1:3], ("api/gripper", {"closed": False, "duration": 1.}))
        ep.gripper_both(True, wait=False)
        self.assertEqual(wire.calls[-1][2]["ee"], "*")
        right.robot([0.] * 6, gripper=.4)
        self.assertEqual(wire.calls[-1][2], {"ee": "right_hand", "q": [0.] * 6, "gripper": .4})
        scene = ep.scene(with_cloud=False)
        self.assertFalse(scene.hand_chains)
        self.assertFalse(any(c[1] == "api/agent/fk" for c in wire.calls))
        with patch.object(render, "gripper_tris", wraps=render.gripper_tris) as glyph:
            ep.render(scene=scene, layers=["gripper"], size=(160, 120))
        self.assertEqual(glyph.call_count, 2)


class TacMapTests(unittest.TestCase):
    def test_actual_spec_current_and_archived_tlf(self):
        from tactile.test_api import sdk, server
        from tactile.test_temporal import capture, completed_chunk

        spec, srv = robodojo_dual_x5_sharpa(tactile=True), server()
        srv.ingest(capture(spec, 1))
        srv.ingest(capture(spec, 2))
        completed_chunk(srv, 1, 1)
        ep = sdk(srv)
        reading = ep.tactile(pad="left_hand", chunk="last")
        image = reading["tacmap"]
        self.assertEqual((image.dtype, image.shape), (np.uint8, (5, 240, 240)))
        self.assertEqual(reading["depth"].dtype, np.float32)
        self.assertEqual(reading["hand_force_ees"], ["left_hand"])
        archived, = reading["history"]
        self.assertNotIn("tacmap", archived)
        np.testing.assert_array_equal(archived["sample_steps"], np.arange(1, 11))
        self.assertEqual(archived["hand_force"].shape, (10, 1, 3))
        self.assertTrue(archived["valid"]["hand_force"].all())
        recent = ep.tactile(history_s=.04)["history"][-1]
        self.assertEqual(recent["force"].shape, (10, 10, 3))


class OverlayTests(unittest.TestCase):
    def test_generated_references_are_current(self):
        with tempfile.TemporaryDirectory() as tmp:
            generate(Path(tmp))
            for name in ("hand_sharpa", "touch_tacmap"):
                path = Path(name) / "reference.md"
                self.assertEqual((Path(tmp) / path).read_bytes(), (overlays.ROOT / path).read_bytes())
        headings = {"hand_sharpa": ["## Sharpa W01 hand control", "### `left_hand`", "### `right_hand`"],
                    "touch_tacmap": ["## TacMap fingertip sensing"]}
        for name, expected in headings.items():
            doc = (overlays.ROOT / name / "reference.md").read_text()
            self.assertEqual([line for line in doc.splitlines() if line.startswith("#")], expected)

    def test_materialized_pair_and_task_text(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            shutil.copytree(registry.ROOT / "amp1_basic", root / "amp1_basic")
            touch_only = overlays.materialize("amp1_basic_touch_tacmap", root)
            policy = load_policy(touch_only / "routes.json")
            self.assertIsNone(policy.key("POST", "api/hand"))
            self.assertIsNone(policy.key("GET", "api/hand/presets"))
            self.assertNotIn("api/hand", policy.executes)
            for name in (CONTROL, TOUCH):
                fresh = overlays.materialize(name, root)
                committed = registry.ROOT / name
                for p in fresh.iterdir():
                    self.assertEqual(p.read_bytes(), (committed / p.name).read_bytes(), p.name)
                spec = registry.load(name)
                from amp.agents.prompt import system_text
                template = spec.prompt_overrides.get("amp1", "amp1")
                prompt = system_text(template, registry.reference_text(spec))
                for term in ("gripper pointing down", "held_below", "closed_empty", "max_width_m",
                             "pinch_tube"):
                    self.assertNotIn(term, prompt)
                self.assertIn("### Physical facts and limits", prompt)
                self.assertIn("thumb_axis_sign", prompt)
                self.assertEqual("ep.tactile(" in prompt, name == TOUCH)
                self.assertEqual(spec.server.env.get("tactile"), "true" if name == TOUCH else None)
                policy = load_policy(fresh / "routes.json")
                for method, path, execute in (("POST", "api/hand", True), ("GET", "api/hand/presets", False)):
                    self.assertEqual(policy.key(method, path), path)
                    self.assertEqual(path in policy.executes, execute)
                self.assertIsNone(policy.key("GET", "api/hand"))
                self.assertIsNone(policy.key("POST", "api/hand/presets"))
                base = CONTROL.removesuffix("_hand_sharpa")
                overlays.materialize(base, registry.ROOT)
                tasks = set()
                for directory in task_notes.roots(base):
                    tasks.update(p.stem for p in directory.glob("*.md"))
                    aliases = directory / "aliases.json"
                    if aliases.exists():
                        tasks.update(json.loads(aliases.read_text()))
                self.assertIn("insert_tubes", tasks)
                for task in sorted(tasks):
                    with self.subTest(harness=name, task=task):
                        original = task_notes.recipe(base, task)
                        expected = original.replace("gripper", "hand").replace("jaws", "fingers")
                        self.assertEqual(task_notes.recipe(name, task), expected)
                self.assertEqual("ep.tactile(" in (fresh / "perception.md").read_text(), name == TOUCH)
