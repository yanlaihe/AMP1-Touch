"""Declared TacMap channels through the link, history buffer and in-memory SDK."""
from dataclasses import replace
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from amp.contracts.embodiment import (ActionSegment, ArmSpec, CameraSpec, EmbodimentSpec,
                                     EndEffectorSpec, Kinematics, TactileSpec)
from amp.contracts.tactile import MAX_CHANNEL_ELEMENTS, TactileFrame, parse_frame
from amp.link import wire
from amp.link.obs import unpack_observation
from amp.robot_server.tactile import HISTORY_SECONDS, MAX_HISTORY_BYTES
from .helpers import observation, packed
from .test_api import dispatch, sdk, server


def embodiment():
    spatial = dict(dtype="float32", unit="mm", frame="pad")
    temporal = dict(dtype="float32", unit="N", frame="pad", temporal=True)
    channels = {"depth": dict(spatial, shape=(240, 240), temporal=False),
                "pose": dict(spatial, shape=(7,), unit="m,quaternion", frame="world"),
                "force": dict(temporal, shape=(3,)),
                "contact_pos": dict(temporal, shape=(3,), unit="m"),
                "in_contact": dict(temporal, shape=(), unit="bool")}
    eye = tuple(np.eye(4).ravel())
    arms, ees, pads, actions = [], [], [], []
    for side in ("right", "left"):
        ee = side + "_hand"
        arms.append(ArmSpec(side, (side + "_joint",), (-1.,), (1.,), (1.,), (0.,),
                            side + "_base", ee, Kinematics("dh_craig")))
        ees.append(EndEffectorSpec(ee, side, ee, eye, eye, None))
        actions.append(ActionSegment("joint_pos_abs", side, 1))
        for finger in ("thumb", "index", "middle", "ring", "pinky"):
            pads.append(TactileSpec(f"{ee}.{finger}", ee, f"{side}_{finger}", channels=channels))
    return EmbodimentSpec("fixture", arms, ees, (CameraSpec("cam", 8, 6),), actions, .04, tactile=pads)


def capture(spec, step=1, corrupt=None):
    ids = np.arange(10 * step - 9, 10 * step + 1)
    frames = {}
    for pad in spec.tactile:
        arrays = {"t_rel_s": ((ids - ids[-1]) * .004).astype(np.float32), "sample_steps": ids,
                  "sample_dt_s": np.full(10, .004, np.float32)}
        for k, c in pad.channels.items():
            lead = (10,) if c.get("temporal") else ()
            arrays[k] = np.full(lead + c["shape"], step, c["dtype"])
        pose = np.eye(4, dtype=np.float32)
        pose[:3, 3] = [1, 2, 3]
        if "force" in arrays:
            arrays["force"][:, 0] = ids
            arrays["force"][:, 1:] = 0
            arrays["contact_pos"][:, 0] = ids * .001
            arrays["in_contact"][:] = ids % 2
            if pad.end_effector == "right_hand" or pad.name.endswith(".thumb"):
                sign = 1 if step % 2 else -1
                pose[:2, :2] = [[0, -sign], [sign, 0]]
        valid = {k: np.ones(10, bool) if c.get("temporal") else np.array(True)
                 for k, c in pad.channels.items()}
        frames[pad.name] = TactileFrame(True, None, pose, arrays, valid, image=True)
    h, b, e = packed(frames, step)
    if corrupt:
        b.update(corrupt)
    h, b = wire.unpack_frame(wire.pack_frame(h, b, e))
    return unpack_observation(h, b, tactile_specs=spec.tactile)


def completed_chunk(srv, first, last):
    entry = dict(chunk_id=7, frame_seq_range=[first, last], sim_time_range_s=[first*.04, last*.04])
    srv.executor.chunk = srv.executor._frame_pending = None
    srv.executor.history = [entry]


class TemporalTests(unittest.TestCase):
    def test_declaration_round_trip_and_default(self):
        spec = embodiment()
        data = spec.to_dict()
        channels = data["tactile"][0]["channels"]
        self.assertNotIn("temporal", channels["depth"])
        self.assertNotIn("temporal", channels["pose"])
        self.assertTrue(channels["in_contact"]["temporal"])
        self.assertEqual(channels["in_contact"]["shape"], ())
        self.assertEqual(spec, EmbodimentSpec.from_dict(json.loads(json.dumps(data))))
        for value in (1, "false", None):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "temporal"):
                replace(spec.tactile[0], channels={"force": dict(channels["force"], temporal=value)})

    def test_malformed_pad_isolated_even_when_first(self):
        spec = embodiment()
        # One pad from each EE suffices to exercise isolation.
        spec = replace(spec, tactile=(spec.tactile[0], spec.tactile[5]))
        name, other = (p.name for p in spec.tactile)
        for key, bad in (("force", np.ones((9, 3), np.float32)),
                         ("force", np.ones((10, 2), np.float32)),
                         ("pose", np.ones((10, 7), np.float32)),
                         ("sample_steps", np.arange(9)), ("t_rel_s", np.zeros(9, np.float32)),
                         ("sample_dt_s", np.ones(9, np.float32)), ("valid/force", np.array(True))):
            with self.subTest(key=key, shape=bad.shape):
                obs = capture(spec, corrupt={f"tactile/{name}/{key}": bad})
                self.assertIn("invalid_tactile_data", obs.tactile[name].reason)
                self.assertFalse(obs.tactile[name].available)
                self.assertTrue(obs.tactile[other].available)
                self.assertTrue(obs.cameras["cam"].image)
                srv = server()
                srv.ingest(obs)
                w, = sdk(srv).tactile(history_s=1)["history"]
                np.testing.assert_array_equal(w["sample_steps"], np.arange(1, 11))
                self.assertFalse(w["valid"]["force"][:, 0].any())
                self.assertTrue(w["valid"]["force"][:, 1].all())
                self.assertTrue(np.isnan(w["hand_force"][:, 0]).all())
                self.assertTrue(w["valid"]["hand_force"][:, 1].all())

    def test_ten_pads_current_history_and_chunk(self):
        spec, srv = embodiment(), server()
        for step in (1, 2, 3):
            srv.ingest(capture(spec, step))
        completed_chunk(srv, 1, 2)
        ep = sdk(srv)
        current = ep.tactile(chunk="last")
        self.assertEqual(current["pads"], [p.name for p in spec.tactile])
        self.assertEqual(current["depth"].shape, (10, 240, 240))
        np.testing.assert_array_equal(current["depth"], 3)
        self.assertEqual(current["pose"].shape, (10, 7))
        self.assertEqual(current["force"].shape, (10, 10, 3))
        self.assertEqual(current["in_contact"].shape, (10, 10))
        self.assertEqual(current["valid"]["force"].shape, (10, 10))
        self.assertNotIn("wrist_wrench_tcp", current)
        self.assertEqual([w["frame_seq"] for w in current["history"]], [1, 2])
        for windows, ids in ((current["history"], np.arange(1, 21)),
                             (ep.tactile(history_s=.045)["history"], np.arange(19, 31))):
            np.testing.assert_array_equal(np.concatenate([w["sample_steps"] for w in windows]), ids)
            np.testing.assert_allclose(np.concatenate([w["t_rel_s"] for w in windows]),
                                       (ids - 30) * .004, atol=1e-8)
            for w in windows:
                for key in ("depth", "pose", "pad_to_tcp", "wrist_wrench_tcp"):
                    self.assertNotIn(key, w)
                samples = w["sample_steps"]
                self.assertEqual(w["hand_force_ees"], ["right_hand", "left_hand"])
                self.assertEqual(w["hand_force"].shape, (len(samples), 2, 3))
                self.assertEqual(w["hand_force"].dtype, np.float32)
                self.assertTrue(w["valid"]["hand_force"].all())
                sign = 1 if ((samples[-1] - 1) // 10) % 2 == 0 else -1
                for i in range(10):
                    np.testing.assert_array_equal(w["force"][:, i, 0], samples)
                    np.testing.assert_allclose(w["contact_pos"][:, i, 0], samples * .001)
                    np.testing.assert_array_equal(w["in_contact"][:, i], samples % 2)
                zeros = np.zeros_like(samples)
                np.testing.assert_array_equal(w["hand_force"][:, 0], np.c_[zeros, 5*sign*samples, zeros])
                np.testing.assert_array_equal(w["hand_force"][:, 1], np.c_[4*samples, sign*samples, zeros])
        left = ep.tactile(chunk=7, pad="left_hand")
        self.assertEqual(left["pads"], current["pads"][5:])
        self.assertEqual(left["hand_force_ees"], ["left_hand"])
        for w, both in zip(left["history"], current["history"]):
            np.testing.assert_array_equal(w["hand_force"], both["hand_force"][:, 1:])
        srv.ingest(observation(step=4))
        archived = ep.tactile(chunk=7)
        self.assertNotIn("wrist_wrench_tcp", archived)
        self.assertEqual(archived["hand_force"].shape, (0, 2, 3))
        np.testing.assert_array_equal(archived["history"][0]["hand_force"], current["history"][0]["hand_force"])

    def test_hand_force_uses_declared_ee_and_per_sample_validity(self):
        spec = embodiment()
        pad = replace(spec.tactile[0], name="sensor")
        spec = replace(spec, tactile=(pad, spec.tactile[5]))
        mask = np.arange(10) != 2
        obs = capture(spec, corrupt={"tactile/sensor/valid/force": mask})
        obs.tactile[spec.tactile[1].name].T_tcp_pad = None
        srv = server()
        srv.ingest(obs)
        current = sdk(srv).tactile(history_s=1)
        for w in (current, *current["history"]):
            self.assertEqual(w["hand_force_ees"], ["right_hand", "left_hand"])
            np.testing.assert_array_equal(w["valid"]["hand_force"][:, 0], mask)
            self.assertFalse(w["valid"]["hand_force"][:, 1].any())
            self.assertTrue(np.isnan(w["hand_force"][~w["valid"]["hand_force"]]).all())

    def test_spatial_only_history_rejected(self):
        spec = embodiment()
        pad = spec.tactile[0]
        spec = replace(spec, tactile=(replace(pad, channels={"depth": pad.channels["depth"]}),))
        frame = parse_frame(pad.name, {"available": True}, {"depth": np.ones((240, 240), np.float32)},
                            {"depth": True}, spec.tactile[0])
        srv = server()
        h, b, e = packed({pad.name: frame})
        srv.ingest(unpack_observation(*wire.unpack_frame(wire.pack_frame(h, b, e)), tactile_specs=spec.tactile))
        completed_chunk(srv, 1, 1)
        self.assertEqual(sdk(srv).tactile()["depth"].shape, (1, 240, 240))
        self.assertEqual(dispatch(srv, "api/agent/tactile?history_s=1").status, 400)
        self.assertEqual(dispatch(srv, "api/agent/tactile?chunk=last").status, 400)

    def test_arbitrary_temporal_channel_and_chunk_longer_than_ten_seconds(self):
        pad = TactileSpec("pad", "ee", "link", channels={
            "counts": dict(shape=(), dtype="uint8", unit="count", frame="pad", temporal=True)})
        srv = server()
        srv.ingest(observation())
        for seq in range(2, 303):
            steps = np.arange(seq * 10 - 9, seq * 10 + 1)
            arrays = dict(counts=steps.astype(np.uint8), t_rel_s=((steps - steps[-1]) * .004).astype(np.float32),
                          sample_steps=steps, sample_dt_s=np.full(10, .004))
            frame = parse_frame(pad.name, {"available": True}, arrays, {"counts": np.ones(10, bool)}, pad)
            srv.obs.tactile.ingest({pad.name: frame}, frame_seq=seq, step=seq, sim_time=seq * .04)
        completed_chunk(srv, 2, 302)
        ep = sdk(srv)
        history = ep.tactile(history_s=10)["history"]
        self.assertEqual(sum(len(w["counts"]) for w in history), 2500)
        windows = ep.tactile(chunk=7)["history"]
        steps = np.arange(11, 3021)
        np.testing.assert_array_equal(np.concatenate([w["sample_steps"] for w in windows]), steps)
        counts = np.concatenate([w["counts"] for w in windows])
        self.assertEqual(counts.dtype, np.uint8)
        np.testing.assert_array_equal(counts, steps.astype(np.uint8)[:, None])
        self.assertNotIn("hand_force", windows[0])
        self.assertNotIn("wrist_wrench_tcp", windows[0])

    def test_retention_budget_and_chunk_errors(self):
        spec, srv = embodiment(), server()
        obs = capture(spec)
        srv.ingest(obs)
        state = srv.obs.tactile
        frame_bytes = 10 * (10 * (7*4 + 3 + 8 + 2*4) + 16*4)
        self.assertEqual(state.history_bytes, frame_bytes)
        self.assertLess(frame_bytes * (1 + HISTORY_SECONDS * 25), MAX_HISTORY_BYTES)
        completed_chunk(srv, 1, 1)
        self.assertEqual(dispatch(srv, "api/agent/tactile?chunk=8").status, 404)
        self.assertEqual(dispatch(srv, "api/agent/tactile?pad=missing").status, 404)
        srv.executor._frame_pending = SimpleNamespace(chunk_id=7)
        self.assertEqual(dispatch(srv, "api/agent/tactile?chunk=7").status, 409)
        srv.executor._frame_pending = None
        with patch("amp.robot_server.tactile.MAX_HISTORY_BYTES", 2 * frame_bytes):
            for seq in (2, 3):
                state.ingest(obs.tactile, frame_seq=seq, step=seq, sim_time=seq * .04)
            self.assertEqual(state.history_bytes, 2 * frame_bytes)
            self.assertEqual(state.evicted_through, 1)
            self.assertEqual(dispatch(srv, "api/agent/tactile?chunk=7").status, 410)
        with patch("amp.robot_server.tactile.MAX_HISTORY_BYTES", frame_bytes - 1):
            state.ingest(obs.tactile, frame_seq=4, step=4, sim_time=.16)
            self.assertEqual(state.evicted_through, 4)
            self.assertEqual(state.history_bytes, 0)
            self.assertFalse(state.history)
        self.assertTrue(sdk(srv).tactile()["available"])
        state.reset()
        self.assertEqual(state.history_bytes, 0)
        # Exercise the nominal full buffer with 240x240 spatial inputs.
        windows = 1 + int(HISTORY_SECONDS * 25)
        for seq in range(1, windows + 2):
            state.ingest(obs.tactile, frame_seq=seq, step=seq, sim_time=seq / 25)
        self.assertEqual(state.evicted_through, 1)
        self.assertEqual(len(state.history), windows)
        self.assertEqual(state.history_bytes, windows * frame_bytes)
        for stored in state.history[0][2].values():
            self.assertEqual(set(stored.arrays), {"force", "contact_pos", "in_contact",
                                                 "t_rel_s", "sample_steps", "sample_dt_s"})

    def test_oversized_temporal_channel_rejected_before_allocation(self):
        channel = dict(dtype="float32", unit="m", frame="pad", shape=(MAX_CHANNEL_ELEMENTS,), temporal=True)
        spec = TactileSpec("pad", "ee", "link", channels={"signal": channel})
        timing = dict(t_rel_s=np.zeros(2, np.float32), sample_steps=np.arange(2), sample_dt_s=np.ones(2))
        with self.assertRaisesRegex(ValueError, "signal exceeds"):
            parse_frame("pad", {"available": True}, timing, {}, spec)
