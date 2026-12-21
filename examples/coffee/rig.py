"""Offline integration rig: real slot, gateway, relay and right-hand SDK. No model calls."""

import json
import os
import sys
import threading
import time
import uuid
from contextlib import ExitStack
from pathlib import Path

import numpy as np

from amp.contracts.server import ServerConfig
from amp.contracts.feedback import binding
from amp.gateway.app import GatewayServer
from amp.gateway.claims import Episode, Gateway
from amp.gateway.official import Official
from amp.gateway.policy import PolicyStore
from amp.kernel.sandbox.relay import Relay
from amp.link.client import LinkClient
from amp.robot_server.app import RobotHTTPServer
from amp.robot_server.core import Server
from amp.robots.capgym.adapter import CameraImage, Frame
from amp.robots.capgym.client import run_episode
from amp.contracts.embodiment import JointSpec, LinkSpec, RobotDescription
from amp.link.robot import description_sha256
from amp.robots.robodojo.embodiment import ROOT as ROBOT_ROOT
from amp.robots.robodojo.sharpa_w01 import robodojo_franka_sharpa_right
from amp.robots.robodojo.tacmap import pack_pad

ROOT = Path(__file__).resolve().parents[2]
HARNESS = ROOT / "src/amp/harnesses"
NAME = "amp1_basic_rdrecipe_rdnotes_hand_franka_sharpa_right_touch_tacmap"
sys.path.insert(0, str(HARNESS / "_sdk_amp1_basic"))
from robolab_harness import control as rh


def fixture_tree(spec):
    """Meshless joint topology for the transport test only. No FK or grasp claims."""
    arm, ee = spec.arms[0], spec.end_effectors[0]
    links = [LinkSpec(ROBOT_ROOT)]
    joints = []

    def add(parent, child, name, limits=None):
        links.append(LinkSpec(child))
        joints.append(JointSpec(name, "fixed" if limits is None else "revolute",
                                parent, child, tuple(np.eye(4).ravel()),
                                limits=limits or (0., 0.)))
        return child

    link = add(ROBOT_ROOT, arm.base_link, "mount")
    for i, name in enumerate(arm.joints):
        link = add(link, f"panda_link{i+1}", name, (arm.q_min[i], arm.q_max[i]))
    add(link, arm.flange_link, "flange")
    add(arm.flange_link, ee.ee_link, "palm")
    hand = ee.hand
    for finger, names in hand.fingers.items():
        link = ee.ee_link
        for name in names:
            j = hand.joints.index(name)
            link = add(link, name+"_link", name, (hand.lower[j], hand.upper[j]))
        tip, pad = hand.tips[finger]
        add(link, pad, finger+"_pad")
        add(pad, tip, finger+"_tip")
    return RobotDescription(ROBOT_ROOT, tuple(links), tuple(joints))


def fixture_spec():
    tree = fixture_tree(robodojo_franka_sharpa_right(tactile=True))
    return robodojo_franka_sharpa_right(description_sha256(tree, {}), tactile=True)


class Rig(ExitStack):
    def __init__(self, out, sim=None):
        super().__init__()
        self.out = Path(out)
        self.out.mkdir(exist_ok=True, parents=True)
        self.config = binding()
        self.spec = sim.spec if sim is not None else fixture_spec()
        cfg = json.loads((HARNESS / NAME / "manifest.json").read_text())["server"]
        self.srv = Server(
            ServerConfig(
                0,
                str(self.out / "server"),
                harness=NAME,
                embodiments=("*",),
                extra=cfg["env"],
                obstacles=cfg["obstacles"],
            )
        )

        def serve(obj):
            threading.Thread(target=obj.serve_forever, daemon=True).start()
            self.callback(obj.close)
            return "http://127.0.0.1:" + str(obj.server_address[1])

        self.url = serve(RobotHTTPServer(("127.0.0.1", 0), self.srv))
        self.gw = Gateway(
            [("rig", self.url)], PolicyStore(HARNESS), "test", self.out / "gw"
        )
        self.gwurl = serve(GatewayServer(("127.0.0.1", 0), self.gw))
        token = uuid.uuid4().hex
        self.ep = Episode(
            token,
            uuid.uuid4().hex,
            "offline",
            NAME,
            "rig",
            self.config.task,
            "test",
            time.time(),
            ready_at=time.time(),
            official=Official(10800, 1, 1, ""),
        )
        self.gw.episodes[token] = self.ep
        self.ep.official.start(time.monotonic(), time.time())
        self.relay = self.enter_context(Relay(self.gwurl, token))
        self.relay.action_recovery = lambda aid: False
        self.relay.action_event = lambda e: None
        self.sdk = rh.Episode(
            self.relay.url + "/" + self.relay.relay_base, info={"action_receipts": True}
        )
        robot = fixture_tree(self.spec), {}
        self.link = LinkClient(
            self.url,
            embodiment=self.spec,
            robot=robot,
            **(
                dict(client="robodojo")
                if hasattr(sim, "out")
                else dict(features=("grade",))
            ),
        )
        self.link.hello()
        self.sim = sim or Fixture(self.spec)
        self.error = None
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()
        self.callback(self.abort)
        with self.srv.cond:
            if not self.srv.cond.wait_for(
                lambda: (
                    self.error
                    or self.srv.control.last_step == 0
                    or (not self.srv.control.enabled and self.srv.obs.obs is not None)
                ),
                30,
            ):
                raise TimeoutError("initial frame")
        if self.error:
            raise self.error
        self.begin()

    def begin(self):
        return self.gw.official_cell(self.ep, dict(op="begin"))

    def end(self, interrupted=False):
        return self.gw.official_cell(
            self.ep, dict(op="end", cell=self.ep.official.cell, interrupted=interrupted)
        )

    def abort(self):
        with self.srv.cond:
            self.srv.episode.abort = "rig close"
            self.srv.cond.notify_all()
        self.thread.join(3)

    def run(self):
        try:
            self.result = run_episode(
                self.link,
                self.sim,
                task=self.config.task,
                instruction="test",
                max_steps=self.config.horizon,
                depth_stride=1,
            )
        except BaseException as exc:
            with self.srv.cond:
                self.error = exc
                self.srv.cond.notify_all()


class Fixture:
    def __init__(self, spec, limit=3):
        self.spec = spec
        self.limit = limit
        self.actions = []
        self.force = 0.0
        self.gate = threading.Event()
        self.gate.set()
        self.q = np.r_[spec.arms[0].q_home, np.zeros(22)]
        self.c1_fresh = True

    def control_dt(self):
        return 1 / binding().control_hz

    def embodiment(self):
        return self.spec

    def success_checks(self):
        return "end"

    def success(self):
        return False, 0.0

    def ended(self):
        return len(self.actions) >= self.limit

    def apply(self, a):
        self.actions.append(a.copy())
        assert self.gate.wait(10)
        self.q = a.copy()

    def contact(self, finger):
        return (np.zeros((240, 240), np.uint8), np.zeros((240, 240), np.float32),
                np.array([self.force, 0., 0.]), np.zeros(3))

    def observe(self):
        n = len(self.actions)
        cams = {
            c.name: CameraImage(
                np.zeros((48, 64, 3), np.uint8),
                np.ones((48, 64), np.float32),
                np.diag([100.0, 100.0, 1.0]),
                np.eye(4),
            )
            for c in self.spec.cameras
        }
        pose = np.array([0.2, 0.2, 0.3, 1.0, 0.0, 0.0, 0.0])
        pads = {}
        count = binding().samples
        for pad in self.spec.tactile:
            code, depth, force, position = self.contact(pad.name.split(".")[-1])
            magnitude = np.linalg.norm(force)
            sample = (force, position, float(magnitude > 0), float(magnitude > .01), force)
            pads[pad.name] = pack_pad(
                pad, code, depth, pose, np.eye(4), [sample] * (count if n else 0),
                count * n, self.control_dt() / count,
            )
        return Frame(
            self.q[:7],
            {},
            {"right_hand": (pose[:3], pose[3:])},
            cams,
            hands={"right_hand": self.q[7:]},
            tactile=pads,
        )


def enable():
    for flag in ("AMP_C1", "AMP_C2", "AMP_CV1", "AMP_CV11"):
        os.environ[flag] = "1"
    os.environ["AMP_CONTROL_TASK"] = "coffee_station"


if __name__ == "__main__":
    enable()
    with Rig(sys.argv[1]) as r:
        print(r.sdk.control_observe().step)
