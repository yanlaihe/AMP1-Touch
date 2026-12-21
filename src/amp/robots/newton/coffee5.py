"""Newton coffee station: V9 assets, native W01 contacts, coupled five-cup shell solver."""

import os
import xml.etree.ElementTree as ET
from pathlib import Path

import newton as n
import numpy as np
import trimesh
import warp as wp
import yaml
from newton._src.geometry.sdf_hydroelastic import HydroelasticSDF
from scipy.spatial.transform import Rotation as Rot
from score.coffee_v1 import VERIFY, GroupScore
from station_solver import Stack

from amp.robots.capgym.adapter import CameraImage
from amp.robots.robodojo.sharpa_w01 import PRESETS

from .w01 import DIGITS, Cameras, W01Scene, matrix, w01_adapter

ROOT = Path(os.environ["AMP_CUP5_ROOT"])
SCENE = ROOT / "mjcoffee/scene"
XML = ET.parse(SCENE / "shell-v2.xml")
WORLD = XML.find("worldbody")
ASSET = {i.get("name"): SCENE / i.get("file") for i in XML.findall("asset/mesh")}
NAME = "w01_coffee5"
INSTRUCTION = yaml.safe_load((ROOT / "newton_cup5/score/instruction.yaml").read_text())["instruction"]
TR = np.array([[0.0, 1, 0, 0.45], [-1.0, 0, 0, 0], [0, 0, 1, -0.765], [0, 0, 0, 1]])
INV = np.linalg.inv(TR)
WHITE = (0.954, 0.942, 0.892)


def vals(e, k, default=""):
    return np.fromstring(e.get(k, default), sep=" ")


def tx(e):
    return matrix(np.r_[vals(e, "pos", "0 0 0"), np.roll(vals(e, "quat", "1 0 0 0"), -1)])


def tf(t):
    return wp.transform(wp.vec3(*t[:3, 3]), wp.quat(*Rot.from_matrix(t[:3, :3]).as_quat()))


def shift(x, y, z):
    t = np.eye(4)
    t[:3, 3] = [x, y, z]
    return t


class Rig(Cameras):
    def __init__(self, model, flange):
        super().__init__(model, flange)
        self.rays = []
        self.K = []
        for i, name in enumerate(("cam_head", "cam_right_wrist")):
            e = WORLD.find(f'.//camera[@name="{name}"]')
            t = tx(e) @ np.diag([1, -1, -1, 1])
            if i:
                self.mount = t
            else:
                self.head = TR @ t
            angle = np.deg2rad(float(e.get("fovy")))
            f = 240 / np.tan(angle / 2)
            self.K.append(np.array([[f, 0, 320], [0, f, 240], [0, 0, 1.0]]))
            self.rays.append(
                self.cam.compute_camera_rays_pinhole(640, 480, fov=float(angle), device=model.device)
            )
        self.rgb = self.cam.allocate_image_color(1, 640, 480)
        self.z = self.cam.allocate_image_depth_forward(1, 640, 480)

    def read(self, state, flange):
        result = {}
        for i, (name, t) in enumerate(
            zip(("cam_head", "cam_right_wrist"), [self.head, flange @ self.mount])
        ):
            poses = wp.array([tf(t @ np.diag([1, -1, -1, 1]))], dtype=wp.transform, device=self.z.device)
            self.cam.update(
                state,
                poses,
                self.rays[i],
                color_image=self.rgb,
                forward_depth_image=self.z,
                world_indices=wp.array([0], dtype=wp.int32, device=self.z.device),
            )
            rgb = self.rgb.numpy().view(np.uint8).reshape(480, 640, 4)
            z = self.z.numpy().reshape(480, 640)
            result[name] = CameraImage(
                rgb[:, :, :3].copy(), np.where((z > 0) & (z < 10), z, 0.0), self.K[i], t
            )
        return result


def cfg(b, mu=0.45, group=1, res=32, visible=False, density=0.0, band=0.004):
    return b.ShapeConfig(
        is_hydroelastic=True,
        kh=1.0e10,
        mu=mu,
        sdf_max_resolution=res,
        sdf_narrow_band_range=(-band, band),
        gap=0.0003,
        margin=0.0,
        density=density,
        is_visible=visible,
        collision_group=group,
    )


def station(b):
    visual = b.ShapeConfig(has_shape_collision=False, has_particle_collision=False, density=0.0)

    def geom(e, body=-1, base=TR):
        name = e.get("name")
        vis = e.get("contype") == "0"
        t = base @ tx(e)
        size = vals(e, "size")
        color = tuple(vals(e, "rgba", "0.8 0.8 0.8 1")[:3])
        kind = e.get("type")
        if name in ("pedestal_cap", "rear_cap"):
            return
        if name.startswith("pedestal_contact"):
            size[1] += 0.5 * 15 * 0.0057
            t[2, 3] += 0.5 * 15 * 0.0057
        group = -2 if name.startswith("pedestal") else 1
        if name == "pedestal_paper_vis":
            # Extend by duplicating 15 rim bands, retaining the original exposed cap.
            m = trimesh.load(ASSET[e.get("mesh")], process=False)
            z = m.vertices[:, 2]
            cuts = m.triangles_center[:, 2]
            band = m.submesh([np.flatnonzero(cuts < 0.0057 * 15)], append=True)
            m.apply_translation([0, 0, 0.0057 * 15])
            m = trimesh.util.concatenate([m, band])
        elif kind == "mesh":
            m = trimesh.load(ASSET[e.get("mesh")], process=False)
        if kind == "mesh":
            assert vis
            b.add_shape_mesh(
                body,
                xform=tf(t),
                mesh=n.Mesh(np.array(m.vertices), np.array(m.faces).ravel(), compute_inertia=False),
                cfg=visual,
                color=color,
                label=name,
            )
            return
        mu = float(vals(e, "friction", ".5")[0])
        conf = visual if vis else cfg(b, mu, group, 64 if max(size) > 0.07 else 32)
        if body != -1 and not vis:
            conf.density = float(
                float(e.get("mass")) / (np.pi * size[0] ** 2 * (2 * size[1] + 4 * size[0] / 3))
            )
        kw = dict(xform=tf(t), cfg=conf, color=color, label=name)
        if kind == "box":
            b.add_shape_box(body, hx=size[0], hy=size[1], hz=size[2], **kw)
        else:
            getattr(b, "add_shape_" + kind)(
                body, radius=float(size[0]), half_height=float(size[1]), **kw
            )

    for e in WORLD.findall("geom"):
        geom(e)
    for x, y, num, group in [(0.174, 0.19, 55, -2), (0.174, 0.282, 60, 1)]:
        for j in range(8):
            t = TR @ shift(x, y, 0.779 + num * 0.0057 + 0.08876 * (j + 0.5) / 8)
            b.add_shape_cylinder(
                -1,
                xform=tf(t),
                radius=0.037 - 0.0097 * j / 7,
                half_height=0.08876 / 16,
                cfg=cfg(b, 0.38, group),
            )
    for body in WORLD.findall("body"):
        if not body.get("name").startswith("wrapped_"):
            continue
        i = b.add_body(xform=tf(TR @ tx(body)), label=body.get("name"))
        for e in body.findall("geom"):
            geom(e, i, np.eye(4))


class Coffee(W01Scene):
    camera_type = Rig
    capacity = 16384
    collision_options = {
        "sdf_hydroelastic_config": HydroelasticSDF.Config(buffer_fraction=0.0006, buffer_mult_broad=48)
    }
    sectors = 32
    layers = 4

    def populate(self, b, q, episode):
        self.stack = s = Stack(ROOT / ".cache/amp5")
        s.step(0.12)
        self.cups = []
        self.tiles = []
        self.rings = []
        self.floors = []
        self.mode_idx = []
        self.angles = np.arange(self.sectors) * 2 * np.pi / self.sectors
        theta = s.b["th"]
        self.cols = np.abs(np.angle(np.exp(1j * (self.angles[:, None] - theta)))).argmin(1)
        self.center = s.b["center"]
        for i in range(1, 6):
            p = matrix(s.pose()[i])
            body = b.add_body(
                xform=tf(p),
                mass=s.c["mass"],
                inertia=wp.mat33(*s.b["I"].ravel()),
                lock_inertia=True,
                label=f"cup_0_{55 + i}",
            )
            self.cups.append(body)
            for j in range(self.layers):
                r = 0.03665 - (j + 0.5) * (0.03665 - 0.027275) / self.layers
                for a in self.angles:
                    self.tiles.append(
                        b.add_shape_box(
                            body,
                            hx=0.000176,
                            hy=r * np.tan(np.pi / self.sectors),
                            hz=0.08236 / self.layers / 2,
                            cfg=cfg(b, 0.38, -2 - i, 64, True, band=0.0015),
                            color=WHITE,
                        )
                    )
            for a in self.angles:
                for r, z, rad in [(0.03827, 0.001445, 0.001445), (0.026525, 0.086, 0.0005)]:
                    t = shift(*(np.array([r * np.cos(a), r * np.sin(a), z]) - self.center))
                    t[:3, :3] = Rot.from_euler("ZY", [a + np.pi / 2, np.pi / 2]).as_matrix()
                    self.rings.append(
                        b.add_shape_capsule(
                            body,
                            xform=tf(t),
                            radius=rad,
                            half_height=r * np.tan(np.pi / self.sectors),
                            cfg=cfg(b, 0.38, -2 - i, 32, True, band=0.002),
                            color=WHITE,
                        )
                    )
            self.floors.append(
                b.add_shape_cylinder(
                    body,
                    xform=tf(shift(*([0, 0, 0.08326] - self.center))),
                    radius=0.027275,
                    half_height=0.0002,
                    cfg=cfg(b, 0.38, -2 - i, 64, True, band=0.002),
                    color=WHITE,
                )
            )
        station(b)
        print(
            "Newton shapes",
            len(b.shape_body),
            "bodies",
            len(b.body_label),
            "cups",
            self.cups,
            flush=True,
        )

    def __init__(self, *args):
        super().__init__(*args)
        forces = np.zeros((self.model.body_count, 6), np.float32)
        ids = list(self.bodies.values())
        forces[ids, :3] = -self.model.body_mass.numpy()[ids, None] * np.asarray(self.gravity)
        self.gravity_feedforward = forces
        self.xforms = self.model.shape_transform.numpy().copy()
        self.rigid0 = self.xforms[self.rings, :3].copy()
        self.all_pairs = self.pipe.shape_pairs_filtered.numpy().copy().reshape(-1, 2)
        groups = -self.model.shape_collision_group.numpy() - 2
        self.pair_groups = groups[self.all_pairs]
        self.connected = None
        self.sync()
        self.trace = []
        self.results = []
        self.score = GroupScore()
        self.initial_rim = self.stack.rims()
        self.contacts_on = set()
        self.pad_forces = np.zeros(5)
        self.update_score(0)

    def sync(self):
        s = self.stack
        p = s.pose()[1:]
        # While nested, only the shell solver handles inter-cup forces. On
        # separation, restore general 3D collisions between disconnected groups.
        T = s.pose()
        rot = Rot.from_quat(T[:, 3:]).as_matrix()
        relative = np.einsum("kji,kj->ki", rot[1:], np.diff(T[:, :3], axis=0))
        linked = (
            (relative[:, 2] >= -0.001)
            & (relative[:, 2] <= s.c["height"])
            & (np.linalg.norm(relative[:, :2], axis=1) <= 0.02)
            & (np.sum(rot[1:, :, 2] * rot[:-1, :, 2], axis=1) >= 0.92)
        )
        if self.connected != tuple(linked):
            group = np.r_[0, np.cumsum(~linked)]
            a, b = self.pair_groups.T
            keep = (a < 0) | (b < 0) | (group[np.maximum(a, 0)] != group[np.maximum(b, 0)])
            self.pipe.shape_pairs_filtered = wp.array(
                self.all_pairs[keep], dtype=wp.vec2i, device=self.model.device
            )
            self.connected = tuple(linked)
        v = s.s.body_qd.numpy()[1:]
        for attr, first, x in [
            ("body_q", self.cups[0], p),
            ("body_qd", self.cups[0], v),
            ("joint_q", 29, p.ravel()),
            ("joint_qd", 29, v.ravel()),
        ]:
            buf = getattr(self.state, attr)
            a = buf.numpy().copy()
            a[first : first + len(x)] = x
            buf.assign(a)
        # Approximate each deformed shell by tangent contact patches.
        ncol = len(s.b["th"])
        dz = (0.08326 - 0.001445) / self.layers
        angles = self.angles
        z = 0.001445 + np.arange(self.layers + 1) * dz
        rad = np.linspace(0.03665, 0.027275, self.layers + 1)
        v = (
            np.stack(
                [
                    np.outer(rad, np.cos(angles)),
                    np.outer(rad, np.sin(angles)),
                    np.tile(z[:, None], (1, self.sectors)),
                ],
                axis=2,
            )
            - self.center
        )
        idx = np.arange(self.layers + 1)[:, None] * (s.c["nz"] // self.layers) * ncol + self.cols
        modal = s.mat.q[1:]
        dev = np.einsum("ijm,km->kij", s.modes[idx.ravel()], modal).reshape(5, *v.shape)
        end = v[None] + dev
        mid = (end[:, 1:] + end[:, :-1]) / 2
        vertical = np.diff(end, axis=1)
        vertical /= np.linalg.norm(vertical, axis=-1, keepdims=True)
        tan = np.roll(mid, -1, axis=2) - np.roll(mid, 1, axis=2)
        radial = np.cross(tan, vertical)
        radial /= np.linalg.norm(radial, axis=-1, keepdims=True)
        rot = np.stack([radial, np.cross(vertical, radial), vertical], axis=-1)
        self.xforms[self.tiles, :3] = mid.reshape(-1, 3)
        self.xforms[self.tiles, 3:] = Rot.from_matrix(rot.reshape(-1, 3, 3)).as_quat()
        offsets = np.stack(
            [np.einsum("ijm,km->kij", s.modes[-ncol:][self.cols], modal), dev[:, -1]], axis=2
        )
        self.xforms[self.rings, :3] = self.rigid0 + offsets.reshape(-1, 3)
        self.xforms[self.floors, :3] = (
            np.array([0, 0, 0.08326]) - self.center + modal @ s.modes[-ncol - 1].T
        )
        self.model.shape_transform.assign(self.xforms)

    def advance(self, target, i, substeps, dt):
        if not i:
            self.contacts_on = set()
            self.pad_forces = np.zeros(5)
        super().advance(target, i, substeps, dt)
        c = self.contacts
        count = len(self.touching_rows)
        a, b = c.rigid_contact_shape0.numpy()[:count], c.rigid_contact_shape1.numpy()[:count]
        bodies = self.shape_bodies
        f = self.obs.contact_f.numpy()[:count, :3]
        loads = []
        pad = np.zeros((5, 3))
        for x, y, point, force in [
            (a, b, c.rigid_contact_point0, f),
            (b, a, c.rigid_contact_point1, -f),
        ]:
            mask = np.isin(bodies[x], self.cups)
            if not mask.any():
                continue
            p = point.numpy()[:count]
            for j in np.flatnonzero(mask):
                idx = int(bodies[x[j]] - self.cups[0] + 1)
                if bodies[y[j]] in self.bodies.values() and (
                    self.touching_rows[j] or np.linalg.norm(force[j]) > 0.01
                ):
                    self.contacts_on.add(idx + 55)
                    if idx == 5 and y[j] in self.ids:
                        pad[self.ids.index(y[j])] -= force[j]
                if np.any(force[j]):
                    loads.append((idx, p[j], force[j]))
        self.pad_forces = np.maximum(self.pad_forces, np.linalg.norm(pad, axis=1))
        self.stack.step(dt, loads)
        self.sync()
        if i + 1 == substeps:
            self.update_score(self.count // 10)

    def update_score(self, k):
        q = self.state.body_q.numpy()
        poses = {55 + i: INV @ t for i, t in enumerate(self.stack.rims())}
        palm = INV @ matrix(q[self.bodies["right_hand_C_MC"]])
        disp = {
            f"cup_0_{55 + i}": float(np.linalg.norm(t[:3, 3] - self.initial_rim[i, :3, 3]))
            for i, t in enumerate(self.stack.rims())
        }
        hand = self.state.joint_q.numpy()[7:29]
        power = np.asarray(PRESETS["power"])
        closure = np.clip(np.divide(hand, power, out=np.zeros(22), where=power != 0), 0, 1)
        limits = [5, 9, 13, 17]
        openness = 1.0 - max(
            d[mask].mean() for d, mask in zip(np.split(closure, limits), np.split(power != 0, limits))
        )
        m = self.score.update(
            k,
            poses,
            palm,
            dict(zip(DIGITS, self.pad_forces.tolist())),
            self.contacts_on,
            float(openness),
            disp,
        )
        m["pressure_pa"] = self.stack.mat.pressure.tolist()
        m["modal_coordinates"] = self.stack.mat.q[1:].tolist()
        self.results.append(m)
        if getattr(self, "audit_file", None) is not None:
            import json

            with self.audit_file.open("a") as log:
                print(json.dumps(m, default=lambda x: x.item(), allow_nan=False), file=log)
        self.trace.append([k, *self.stack.rims()[1:, :3, 3].ravel(), *self.pad_forces, m["score"]])

    def verify_terminal(self, path):
        import json

        self.score.begin_verification()
        for _ in range(VERIFY):
            for i in range(10):
                self.advance(self.target, i, 10, 0.004)
        with (path / "score.jsonl").open("w") as f:
            for row in self.results:
                print(json.dumps(row, default=lambda x: x.item(), allow_nan=False), file=f)
        return self.success()

    def success(self):
        m = self.score.metrics()
        return m["success"], m["score"] / 100


def make_adapter():
    return w01_adapter([(NAME, INSTRUCTION, 500, Coffee)])
