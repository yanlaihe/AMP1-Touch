"""PhysX force sampling and Newton spatial sensing for the right W01."""

import numpy as np
import os
import time
from pathlib import Path
from scipy.spatial.transform import Rotation
from scipy.spatial import ConvexHull
from scipy.ndimage import gaussian_filter
from .sharpa_w01 import T_EE_TCP
from .newton_touch import NewtonTouch, encode, pose, triangulate
from .tacmap import pack_pad, matrix


def pose7(q):
    return q[[0, 1, 2, 6, 3, 4, 5]]


def section(geom):
    """Return native vertices of convex collisions. Round primitives use inscribed polygons."""
    kind = geom.GetTypeName()

    def val(k):
        return geom.GetAttribute(k).Get()

    if kind == "Mesh":
        return np.asarray(val("points"), dtype=float)
    if kind == "Cube":
        return (np.indices((2, 2, 2)).reshape(3, -1).T - 0.5) * val("size")
    if kind in ("Capsule", "Cylinder", "Sphere"):
        r = val("radius")
        h = 0 if kind == "Sphere" else val("height") / 2
        angle = np.arange(48) * np.pi / 24
        rings = []
        for sign in [-1, 1]:
            for phi in [0] if kind == "Cylinder" else np.linspace(0, np.pi / 2, 10):
                rings.append(
                    np.stack(
                        [
                            r * np.cos(phi) * np.cos(angle),
                            r * np.cos(phi) * np.sin(angle),
                            np.full_like(angle, sign * (h + r * np.sin(phi))),
                        ],
                        axis=1,
                    )
                )
        return np.roll(np.vstack(rings), "XYZ".index(val("axis") or "Z") - 2, axis=1)
    raise ValueError(f"Unsupported collider {geom.GetPath()}: {kind}")


class Skin:
    """Reference geometry for the CPU tutorial and legacy offline diagnostics only."""
    def __init__(self, folder, tag):
        base = folder / ("tactileSensor_map_" + tag)
        x, n = [
            np.load(str(base) + "_" + k + ".npy").reshape(-1, 3).astype(float)
            for k in ("point", "normal")
        ]
        self.ok = np.linalg.norm(n, axis=1) > 0.5
        self.p = x[self.ok] * 0.001
        self.n = n[self.ok] / np.linalg.norm(n[self.ok], axis=1)[:, None]
        if not np.isfinite(self.p).all() or not np.isfinite(self.n).all():
            raise ValueError("taxel calibration")

    def draw(self, pose, objects):
        # Test taxels against actual colliding solids. Cast inward to the exit
        # plane. Never map a force threshold or an object label to an image.
        depth = np.zeros(57600, np.float32)
        if objects:
            P = self.p @ pose[:3, :3].T + pose[:3, 3]
            D = -self.n @ pose[:3, :3].T
            out = np.zeros(len(P))
            for T, shapes in objects:
                inv = np.linalg.inv(T[:3, :3])
                x = (P - T[:3, 3]) @ inv.T
                u = D @ inv.T
                lo = x.min(0)
                hi = x.max(0)
                for low, high, planes in shapes:
                    if np.any(high < lo) or np.any(low > hi):
                        continue
                    ids = np.flatnonzero(((x >= low) & (x <= high)).all(1))
                    for start in range(0, len(ids), max(16, 300000 // len(planes))):
                        ii = ids[start : start + max(16, 300000 // len(planes))]
                        gap = -(x[ii] @ planes[:, :3].T + planes[:, 3])
                        inside = gap.min(axis=1) >= -1e-10
                        if not inside.any():
                            continue
                        jj = ii[inside]
                        dot = u[jj] @ planes[:, :3].T
                        hit = np.divide(
                            gap[inside], dot, out=np.full_like(dot, np.inf), where=dot > 1e-10
                        ).min(axis=1)
                        out[jj] = np.maximum(out[jj], np.where(hit <= 0.015, hit, 0))
            depth[self.ok] = out * 1000
        depth = depth.reshape(240, 240)
        raw = np.clip(np.where(depth < 0.5, depth / 0.005, 100 + (depth - 0.5) / 0.03), 0, 255).astype(
            np.uint8
        )
        return np.rint(gaussian_filter(raw.astype(np.float32), 1.5, radius=4, mode="mirror")).astype(
            np.uint8
        ), depth


class Contacts:
    def __init__(self, env, pads):
        from pxr import UsdPhysics

        self.env = env
        if getattr(env, "station", None) is not None:
            self.cups = env.station.bind()
        else:
            from omni.physics.tensors import create_simulation_view
            from types import SimpleNamespace
            sim = create_simulation_view("torch")
            sim.set_subspace_roots("/")
            self.cups = SimpleNamespace(sim=sim, paths=[], straws=SimpleNamespace(prim_paths=[]))
        self.rigid_views = {}
        self.stage = env.stage
        self.paths = []
        self.parts = {}
        for geom in self.stage.Traverse():
            if (
                not geom.HasAPI(UsdPhysics.CollisionAPI)
                or geom.GetAttribute("physics:collisionEnabled").Get() is False
            ):
                continue
            body = geom
            while body and not body.HasAPI(UsdPhysics.RigidBodyAPI):
                body = body.GetParent()
            path = str((body if body else geom).GetPath())
            self.parts.setdefault(path, []).append(geom)
        self.paths = list(self.parts)
        self.links = ["/World/envs/env_0/robot0/" + pad.link for pad in pads]
        self.rebind()
        self.art = env.robot_manager.robot_key[0]
        self.link = {name: i for i, name in enumerate(self.art.body_names)}
        self.pad_ids = [self.link[p.link] for p in pads]
        self.kinematics()
        self.shapes = {}
        self.cup_index = {p: i for i, p in enumerate(self.cups.paths)}
        self.straw_index = {p: i for i, p in enumerate(self.cups.straws.prim_paths)}
        self.active = [[] for _ in pads]
        self.events = []
        self.residual = 0.0
        self.pose_error = 0.0
        self.tcp_error = 0.0
        self.last_forces = np.zeros((len(pads), len(self.paths), 3))
        self.tick = 0

    def rebind(self):
        if getattr(self, "sim", None) is self.cups.sim:
            return
        self.rigid_views = {}
        self.sim = self.cups.sim
        self.view = self.cups.sim.create_rigid_contact_view(
            "/World/envs/env_0/robot0/right_*_elastomer",
            filter_patterns=self.paths,
            max_contact_data_count=4096,
        )
        self.order = [self.view.sensor_paths.index(p) for p in self.links]

        rows = list(self.view.filter_paths)
        if not rows or not all(row == rows[0] for row in rows):
            raise RuntimeError("different PhysX filters per pad")
        actual = list(rows[0])
        if len(actual) != len(self.paths) or set(actual) != set(self.paths):
            raise RuntimeError(
                f"PhysX filter mismatch {len(actual)} {len(self.paths)} {str(actual[:3])}"
            )
        if hasattr(self, "view_paths") and self.view_paths != actual:
            raise RuntimeError("PhysX contact order changed")
        self.paths = self.view_paths = actual

    def kinematics(self):
        q = self.art.root_physx_view.get_link_transforms()[0].cpu().numpy()
        self.q = q.copy()
        self.pose = [pose7(q[i]) for i in self.pad_ids]
        self.tcp = matrix(pose7(q[self.link["right_hand_C_MC"]])) @ np.reshape(T_EE_TCP["right"], (4, 4))

    def sample(self):
        v = self.view
        self.kinematics()
        self.tick += 1
        to_np = lambda seq: [x.cpu().numpy() for x in seq]
        F, P, normal, sep, count, offset = to_np(v.get_contact_data(0.004))
        # Isaac Sim 5.1 reuses the count and offset tensors for friction patches.
        count, offset = count.copy(), offset.copy()
        shear, _, size, start = to_np(v.get_friction_data(0.004))
        if count.sum() >= len(F) or size.sum() >= len(shear):
            raise RuntimeError("contact buffer saturated")
        force = v.get_contact_force_matrix(0.004).cpu().numpy().copy()
        net = v.get_net_contact_forces(0.004).cpu().numpy()
        self.residual = max(self.residual, float(np.abs(force.sum(1) - net).max()))
        for i, j in zip(*np.nonzero(size)):
            force[i, j] += shear[start[i, j] : start[i, j] + size[i, j]].sum(0)
        self.last_forces = force[self.order]
        samples = []
        for k, i in enumerate(self.order):
            points = []
            weights = []
            self.active[k] = []
            T = matrix(self.pose[k])
            for j in np.flatnonzero(count[i]):
                sl = slice(offset[i, j], offset[i, j] + count[i, j])
                points.append(P[sl])
                weights.append(np.abs(F[sl].reshape(-1)))
                self.active[k].append(self.paths[j])
                self.events.append(
                    (
                        self.tick,
                        k,
                        int(j),
                        force[i, j].tolist(),
                        P[sl].tolist(),
                        sep[sl].ravel().tolist(),
                    )
                )
            pos = np.zeros(3)
            if points:
                w = np.concatenate(weights)
                loc = np.average(
                    np.vstack(points).astype(float), axis=0, weights=w if w.sum() > 0 else None
                )
                pos = T[:3, :3].T @ (loc - T[:3, 3])
                self.pose_error = max(
                    self.pose_error, float(np.linalg.norm(T[:3, :3] @ pos + T[:3, 3] - loc))
                )
            world = self.last_forces[k].sum(0)
            local = T[:3, :3].T @ world
            tcp = self.tcp[:3, :3].T @ world
            self.tcp_error = max(
                self.tcp_error, float(np.linalg.norm(T[:3, :3] @ local - self.tcp[:3, :3] @ tcp))
            )
            samples.append((local, pos, float(bool(points)), float(np.linalg.norm(world) > 0.01), tcp))
        return samples

    def objects(self):
        """Use all PhysX counterparts at the spatial sampling instant, including self-contact."""
        from pxr import UsdGeom, UsdPhysics
        active = {}
        for k, paths in enumerate(self.active):
            for path in paths:
                active.setdefault(path, []).append(k)
        cache = UsdGeom.XformCache()
        for path, indices in active.items():
            cup = self.cup_index.get(path)
            straw = self.straw_index.get(path)
            body = self.stage.GetPrimAtPath(path)
            if path not in self.shapes:
                t = np.asarray(cache.GetLocalToWorldTransform(body)).T
                basis = np.eye(4)
                basis[:3, 3] = t[:3, 3]
                basis[:3, :3] = t[:3, :3] / np.linalg.norm(t[:3, :3], axis=0)
                rel = np.linalg.inv(basis)
                if cup is not None:
                    scale = np.array(body.GetChild("shell").GetAttribute("xformOp:scale").Get())
                    rel[:3] /= scale[:, None]
                pieces = []
                for geom in self.parts[path]:
                    tf = rel @ np.asarray(cache.GetLocalToWorldTransform(geom)).T
                    xyz = section(geom) @ tf[:3, :3].T + tf[:3, 3]
                    faces = triangulate(geom, xyz)
                    if np.linalg.det(tf[:3, :3]) < 0 and geom.GetTypeName()=="Mesh":
                        faces = faces[:, ::-1]
                    pieces.append((xyz, faces))
                self.shapes[path] = basis, pieces
            T, pieces = self.shapes[path]
            scale = 1.
            if cup is not None:
                T = matrix(pose7(self.cups.q[0, cup]))
                scale = self.cups.wall.live[cup]
            elif straw is not None:
                T = matrix(pose7(self.cups.straws.get_transforms()[straw].cpu().numpy()))
            elif path.startswith("/World/envs/env_0/robot0/"):
                T = matrix(pose7(self.q[self.link[path.split("/")[-1]]]))
            elif body.HasAPI(UsdPhysics.RigidBodyAPI):
                if path not in self.rigid_views:
                    self.rigid_views[path] = self.sim.create_rigid_body_view(path)
                T = matrix(pose7(self.rigid_views[path].get_transforms()[0].cpu().numpy()))
            centers = (np.array([self.pose[i][:3] for i in indices]) - T[:3, 3]) @ T[:3, :3]
            for vertices, faces in pieces:
                xyz = vertices * scale
                # The largest W01 taxel radius is under 35 mm.
                near = ((centers >= xyz.min(0)-.045) & (centers <= xyz.max(0)+.045)).all(1)
                if near.any():
                    yield pose(T), xyz, faces, np.asarray(indices)[near]


class CoffeeTouch:
    def __init__(self, env, archive):
        from .sharpa_w01 import robodojo_franka_sharpa_right

        self.env = env
        if env.num_envs != 1 or not np.isclose(env.dt, 0.004) or env.sim.cfg.decimation != 1:
            raise ValueError("CoffeeTouch requires a single 250 Hz environment")
        self.pads = tuple(robodojo_franka_sharpa_right(tactile=True).tactile)
        self.c = Contacts(env, self.pads)
        self.station = getattr(env, "station", None)
        if self.station is not None and self.station.touch is not None:
            raise RuntimeError("Touch already installed")
        expected = ["thumb", "index", "middle", "ring", "pinky"]
        if [p.name.split(".")[-1] for p in self.pads] != expected:
            raise RuntimeError("W01 pad order mismatch")
        self.archive = Path(archive) / "tacmap" if archive else None
        if self.archive:
            self.archive.mkdir(parents=True, exist_ok=True)
        self.ledger = None
        if self.station is not None and archive and os.getenv("AMP_CV11") == "1":
            from scripts.coffee.contact_ledger import Ledger
            self.ledger = Ledger(archive, self.c)
        self.samples = [[] for p in self.pads]
        self.cache = None
        self.newton = NewtonTouch()
        if self.station is not None:
            self.station.touch = self
        else:
            self.original = env.sim_step
            self.override = env.__dict__.get("sim_step")
            env.sim_step = self.recorded_step

    def recorded_step(self, *args, **kwargs):
        result = self.original(*args, **kwargs)
        self.capture()
        return result

    @property
    def steps(self):
        return self.c.tick

    def capture(self):
        start = time.monotonic()
        for rows, item in zip(self.samples, self.c.sample(), strict=True):
            rows.append(item)
        if getattr(self, "ledger", None) is not None:
            self.ledger.capture()
        self.sample_time = getattr(self, "sample_time", 0.) + time.monotonic()-start

    def action(self, action):
        self.sample_time = 0.
        self.cache = None
        self.c.events.clear()
        for row in self.samples:
            row.clear()
        self.env.take_action(action)
        if any(len(row) != 10 for row in self.samples):
            raise RuntimeError("Expected 10 physics samples")

    def observe(self, obs):
        if self.cache is None:
            start = time.monotonic()
            frames = {}
            poses = np.asarray(self.c.pose)[:, [0, 1, 2, 4, 5, 6, 3]]
            depths, status = self.newton.read(poses, self.c.objects())
            for k, pad in enumerate(self.pads):
                depth = depths[k]
                code = encode(depth, self.newton.mask[k])
                frames[pad.name] = pack_pad(
                    pad, code, depth, self.c.pose[k], self.c.tcp, self.samples[k], self.c.tick, 0.004
                )
            self.render_time = time.monotonic()-start
            if self.archive:
                np.savez_compressed(
                    self.archive / f"{self.c.tick:06d}.npz",
                    **{
                        f"{n}/{k}": v
                        for n, f in frames.items()
                        for k, v in {
                            **f.arrays,
                            "newton_status": status[list(frames).index(n)],
                            "T_tcp_pad": f.T_tcp_pad,
                            **{k+"_valid": v for k,v in f.valid.items()},
                        }.items()
                    },
                )
            self.cache = frames
        return {**obs, "tactile": self.cache}

    def close(self):
        if self.station is not None:
            self.station.touch = None
        elif self.override is None:
            del self.env.sim_step
        else:
            self.env.sim_step = self.override
        self.newton.close()
        if getattr(self, "ledger", None) is not None:
            self.ledger.flush()
