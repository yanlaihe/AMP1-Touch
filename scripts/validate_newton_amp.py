"""GPU integration check. Local AMP server, gateway and SDK, no external model."""

import json
import os
import secrets
import shutil
import subprocess
import sys
import time
from contextlib import contextmanager
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread

import numpy as np
import warp as wp
from PIL import Image, ImageDraw

import amp
from amp.agents.run import install_sdk, install_w01_geometry
from amp.contracts.feedback import binding
from amp.contracts.server import ServerConfig
from amp.gateway.app import start_in_thread
from amp.gateway.claims import Gateway
from amp.gateway.policy import PolicyStore
from amp.harnesses import registry
from amp.kernel.sandbox.relay import Relay, episode_view
from amp.robot_server.app import RobotHTTPServer
from amp.robot_server.core import Server
from amp.robots.newton.__main__ import serve
from amp.robots.newton.geometry import prepare
from amp.robots.newton.w01 import DIGITS, ProbeScene, make_adapter, w01_adapter


class Check:
    """Advance each finger until measured load, then retract it independently."""

    def __init__(self):
        self.frames = []
        self.hit = np.zeros(5, bool)
        self.delta = np.zeros(5)

    def update(self, o):
        from robolab_harness.control import Action

        self.frames.append(o)
        if o.step:
            self.hit |= np.linalg.norm(o.tactile.force, axis=-1).max(0) > 0.003
        self.delta = np.maximum(0, self.delta + np.where(self.hit, -0.009, 0.009))
        q = self.frames[0].hand.q.copy()
        q[[2, 5, 9, 13, 18]] += self.delta
        return Action(self.frames[0].arm.q, q)


def verify(frames, scene, out):
    depth = np.stack([f.tactile.depth for f in frames])
    codes = np.stack([f.tactile.tacmap for f in frames])
    forces = np.stack([f.tactile.force for f in frames[1:]])
    steps = np.concatenate([f.tactile.sample_steps for f in frames])
    assert depth.shape == (15, 5, 240, 240) and depth.dtype == np.float32
    assert codes.shape == depth.shape and codes.dtype == np.uint8
    assert forces.shape == (14, 10, 5, 3) and np.array_equal(steps, np.arange(1, 141))
    assert not depth[0].any() and not depth[-1].any() and not forces[-1].any()
    assert np.isfinite(depth).all() and np.isfinite(forces).all()
    assert not depth[:, ~scene.pads.mask].any()
    peaks = depth.max((2, 3))
    force = np.linalg.norm(forces, axis=-1).max(1)
    displacement = 1000 * (scene.state.body_q.numpy()[-5:, :3] - scene.initial[-5:, :3])
    outward = (displacement * np.array(scene.normals)).sum(1)
    assert (outward > 0).all() and scene.pipe.hydroelastic_sdf is not None
    assert np.max(np.abs(frames[5].hand.q - frames[0].hand.q)) > 0.01
    assert not scene.solver._use_mujoco_contacts
    # Opposing pad impulse vs independent Newton momentum of each free sphere.
    # Each force is expressed in its instantaneous elastomer basis.
    rotations = np.asarray(scene.pad_rotations)
    impulse = -np.einsum("tfij,tfj->fi", rotations, forces.reshape(-1, 5, 3)) * scene.dt
    momentum = scene.model.body_mass.numpy()[-5:, None] * scene.state.body_qd.numpy()[-5:, :3]
    residual = np.linalg.norm(impulse - momentum, axis=1) / np.linalg.norm(momentum, axis=1)
    assert (np.sum(impulse * scene.normals, axis=1) > 0).all()
    assert (residual < 0.02).all(), residual
    assert not any(key.startswith(("isaacsim", "isaaclab", "omni.physx")) for key in sys.modules)
    report = {}
    image = Image.new("RGB", (1200, 272), "#142339")
    draw = ImageDraw.Draw(image)
    for i, name in enumerate(DIGITS):
        t = int(peaks[:, i].argmax())
        assert peaks[t, i] > 0 and force[:, i].max() > 0.003 and codes[t, i].any()
        report[name] = {
            "momentum_error_pct": float(residual[i] * 100),
            "peak_mm": float(peaks[t, i]),
            "step": t,
            "peak_N": float(force[:, i].max()),
            "outward_mm": float(outward[i]),
            "taxels": int((depth[t, i] > 0).sum()),
        }
        d = np.clip(depth[t, i] / 0.2, 0, 1)
        rgb = np.stack([d, d**0.5, 0.23 + 0.72 * d], axis=-1)
        rgb[~scene.pads.mask[i]] = 0
        image.paste(Image.fromarray((255 * rgb).astype("uint8")), (240 * i, 32))
        draw.text((240 * i + 10, 9), f"{name.title()}    step {t}    {peaks[t, i]:.3f} mm", fill="white")
    image.save(out / "depth.png")
    np.savez_compressed(
        out / "signals.npz",
        depth=depth,
        tacmap=codes,
        force=forces,
        steps=steps,
        mask=scene.pads.mask,
        delta_mm=displacement,
        impulse=impulse,
        momentum=momentum,
        pad_rotations=rotations,
    )
    (out / "result.json").write_text(json.dumps(report, indent=2))
    print(report)


def check_object_coverage():
    """Independent free box test. No pose or contact information drives the hand."""
    from amp.robots.newton.w01 import PADS, matrix

    class Box(ProbeScene):
        hydro = True

        def populate(self, b, q, episode):
            self.pad_rotations = []
            t = matrix(q[self.bodies["right_index_elastomer"]])
            p, normal = np.asarray(PADS["index"])
            x = t[:3, 3] + t[:3, :3] @ (p + 0.010 * normal)
            body = b.add_body(
                xform=wp.transform(wp.vec3(*x), wp.quat(*q[self.bodies["right_index_elastomer"], 3:])),
                label="free_box",
            )
            options = (
                {
                    "is_hydroelastic": True,
                    "kh": 1.0e10,
                    "sdf_max_resolution": 64,
                    "sdf_narrow_band_range": (-0.005, 0.005),
                }
                if self.hydro
                else {}
            )
            cfg = b.ShapeConfig(density=5000.0, gap=0.001, margin=0.0, **options)
            b.add_shape_box(body, hx=0.007, hy=0.007, hz=0.007, cfg=cfg, label="box_collider")

    class Bad(Box):
        hydro = False

    trial = w01_adapter([("coverage", "Check geometry.", 1, Bad), ("box", "Move box.", 10, Box)])
    try:
        trial.load("coverage")
        try:
            trial.reset(0)
        except ValueError as e:
            if "box_collider" not in str(e):
                raise
        else:
            raise AssertionError("non-hydroelastic contact was silently accepted")
        print("Incompatible object rejected: PASS")
        trial.load("box")
        trial.reset(0)
        scene = trial.scene
        active = set()
        peak = 0.0
        for i in range(10):
            cmd = scene.home.copy()
            cmd[12] += 0.009 * (i + 1)
            trial.apply(cmd)
            for name, pad in trial.observe().tactile.items():
                if pad.arrays["in_contact"].any():
                    active.add(name)
                peak = max(peak, float(pad.arrays["depth"].max()))
        dx = np.linalg.norm(scene.state.body_q.numpy()[-1, :3] - scene.initial[-1, :3])
        assert active == {"right_hand.index"} and peak > 0 and dx > 0 and scene.touch[1], (
            active,
            peak,
            dx,
            scene.touch,
        )
        print("Free box: PASS", active, peak, dx)
    finally:
        trial.close()


@contextmanager
def sdk_session(a, out, d):
    """Local worker behind the same Gateway and Relay as a regular AMP controller."""
    h = binding().harness
    prepared = prepare(Path(d) / "w01.npz")
    harness = registry.load(h)
    sdk = install_sdk(harness, registry.sdk_source(harness), Path(d))
    install_w01_geometry({**os.environ, "AMP_NEWTON_GEOMETRY": str(prepared)}, sdk)
    sys.path.insert(0, str(sdk))
    from robolab_harness.control import Episode

    root = Path(amp.__file__).parent / "harnesses"
    cfg = json.loads((root / h / "manifest.json").read_text())
    server = Server(
        ServerConfig(
            port=0,
            state_dir=d + "/worker",
            embodiments=(a.spec.name,),
            harness=h,
            extra={**cfg["server"]["env"], "task_notes": "false"},
        )
    )
    http = RobotHTTPServer(("127.0.0.1", 0), server)
    Thread(target=http.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{http.server_port}"
    gw = Gateway([("gpu", url)], PolicyStore(root), secrets.token_urlsafe(), d + "/gw", poll_s=0.1)
    ghttp, port = start_in_thread(gw)

    def drive():
        wp.set_device("cuda:0")
        serve(a, url, d + "/results")

    thread = Thread(target=drive, daemon=True)
    thread.start()
    relay = None
    try:
        deadline = time.monotonic() + 120
        while not server.results.catalog:
            if not thread.is_alive() or time.monotonic() > deadline:
                raise RuntimeError("no Newton catalog")
            time.sleep(0.1)
        claim = gw.claim(
            {
                "task": binding().task,
                "agent": "sdk",
                "episode": 0,
                "harness": h,
                "official": {"trial_timeout_s": 600, "attempt": 1, "max_attempts": 1},
            }
        )
        entry = gw.lookup(claim["token"])
        deadline = time.monotonic() + 900
        while not entry.ready_at:
            if entry.over or not thread.is_alive() or time.monotonic() > deadline:
                raise RuntimeError("Newton scene failed to load")
            time.sleep(0.1)
        gw.official_start({"token": claim["token"], "op": "start"})
        cell = gw.official_cell(entry, {"op": "begin"})
        relay = Relay(f"http://127.0.0.1:{port}", claim["token"]).start()
        relay.action_recovery = lambda rid: False
        relay.action_event = lambda event: None
        relay.action_can_send = lambda session: entry.state == "ready"
        info = episode_view(claim, relay, relay.url)
        ep = Episode(relay.url + "/" + info["base"], info=info)
        for name in binding().cameras:
            rgb = np.asarray(ep.rgb(name))
            assert rgb.shape == (480, 640, 3) and np.std(rgb) > 1 and (ep.depth(name) > 0).any()
            Image.fromarray(rgb).save(out / (name + ".png"))
        yield ep
        assert gw.official_cell(entry, {"op": "end", "cell": cell["cell"]})["ok"]
        assert ep.finish()["ok"]
        for _ in range(1200):
            if list(Path(d + "/results").rglob("episode_results.jsonl")):
                break
            time.sleep(0.1)
        (_record,) = Path(d + "/results").rglob("episode_results.jsonl")
        server.episode.select(None, "quit", False, None)
        thread.join(10)
        assert not thread.is_alive()
    finally:
        if thread.is_alive():
            server.episode.select(None, "quit", True, None)
            thread.join(10)
        if relay:
            relay.close()
        ghttp.close()
        http.close()
        if not thread.is_alive():
            a.close()


def validate(out, d):
    check_object_coverage()
    a = make_adapter()

    class Gap(ProbeScene):
        clearance = 0.001

    test = w01_adapter([("gap", "Static clearance check.", 1, Gap)])
    test.load("gap")
    test.reset(0)
    try:
        test.apply(test.scene.home)
        for pad in test.observe().tactile.values():
            assert not pad.valid["contact_pos"].any()
            for key in ("in_contact", "loaded", "depth", "force"):
                assert not pad.arrays[key].any(), key
        print("1 mm clearance: PASS")
    finally:
        test.close()
    with sdk_session(a, out, d) as ep:
        from robolab_harness import w01

        check = Check()
        result = ep.run_controller(
            check, max_steps=14, fields=("joints", "tactile_force", "depth", "tacmap")
        )
        assert result.steps == 14 and check.hit.all() and np.allclose(check.delta, 0)
        frames = check.frames + [result.observation]
        verify(frames, a.scene, out)
        rows = ep.sensor_page(
            first=0, count=len(frames), fields=("joints", "tactile_force", "tacmap", "depth")
        )
        for frame, row in zip(frames, rows, strict=True):
            for k in (
                "force",
                "force_tcp",
                "contact_pos",
                "in_contact",
                "loaded",
                "taxel_status",
                "depth",
                "tacmap",
                "pose",
                "sample_steps",
            ):
                np.testing.assert_array_equal(
                    getattr(frame.tactile, k), getattr(row.observation.tactile, k)
                )
            t = frame.tactile
            np.testing.assert_array_equal(t.contact_pos_valid, t.in_contact.astype(bool))
            np.testing.assert_array_equal(t.loaded, np.linalg.norm(t.force, axis=-1) > 0.01)
            np.testing.assert_array_equal(t.taxel_status == 255, ~a.scene.pads.mask)
            assert not np.any((t.depth > 0) & (t.taxel_status != 1))
        for j, name in enumerate(DIGITS):
            points, normals, area = w01.sensor(name)
            mask = a.scene.pads.mask[j]
            family = "thumb" if j == 0 else "finger"
            np.testing.assert_array_equal(area > 0, mask)
            np.testing.assert_allclose(points[mask], a.scene.pads.layouts[family + "_points"])
            reference = a.scene.pads.layouts[family + "_normals"]
            np.testing.assert_allclose(
                normals[mask], reference / np.linalg.norm(reference, axis=-1, keepdims=True), atol=1e-6
            )
            best = max(rows, key=lambda r: r.depth[j].max())
            assert w01.patch(name, best.depth[j], best.depth_valid[j]).valid
        assert len(ep.tactile(history_s=0.56)["history"]) == 14
        assert ep.control_observe(fields=("map.thumb",)).tactile.taxel_status.shape == (1, 240, 240)
        path = a.last_recording
    (record,) = Path(d + "/results").rglob("episode_results.jsonl")
    assert json.loads(record.read_text())["success"]
    assert json.loads((path / "end.json").read_text())["last_frame"] == 14
    assert len(list(path.glob("*.npz"))) == 15
    for i, frame in enumerate(frames):
        with np.load(path / f"{i:06d}.npz", allow_pickle=False) as stored:
            np.testing.assert_array_equal(stored["q"], frame.arm.q)
            for j, name in enumerate(DIGITS):
                key = f"right_hand.{name}."
                np.testing.assert_array_equal(stored[key + "force"], frame.tactile.force[:, j])
                np.testing.assert_array_equal(
                    stored[key + "taxel_status"], frame.tactile.taxel_status[j]
                )
                np.testing.assert_array_equal(stored[key + "depth"], frame.tactile.depth[j])
            if i:
                np.testing.assert_allclose(stored["target"], result.history[i - 1].sent)
    count = subprocess.check_output(
        [
            "ffprobe",
            "-v",
            "error",
            "-count_frames",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=nb_read_frames",
            "-of",
            "csv=p=0",
            str(path / "operation.mp4"),
        ]
    )
    assert int(count) == 15
    shutil.copytree(path, out / path.name)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("validation requires assertions")
    os.environ.update(AMP_C1="1", AMP_C2="1", AMP_CV1="1", AMP_CV11="1", AMP_CONTROL_TASK="w01_reach")
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory() as d:
        validate(out, d)
    print("PASS")
