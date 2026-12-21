"""Reference Panda/W01 environment. Newton world = AMP robot root, SI, xyzw internally."""

import os
from dataclasses import replace
from pathlib import Path

import newton as n
import numpy as np
import warp as wp
from newton.sensors import SensorCamera
from scipy.spatial.transform import Rotation

from amp.link.robot import description_sha256
from amp.robots.capgym.adapter import CameraImage, Frame
from amp.robots.newton import NewtonAdapter, Task
from amp.robots.newton.contact import check_pairs, penetrating, quality
from amp.robots.robodojo.description import description
from amp.robots.robodojo.newton_touch import encode
from amp.robots.robodojo.newton_worker import DIGITS, PadReader, Pads
from amp.robots.robodojo.sharpa_w01 import PADS, robodojo_franka_sharpa_right
from amp.robots.robodojo.tacmap import pack_pad


def matrix(q):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat(q[3:]).as_matrix()
    t[:3, 3] = q[:3]
    return t


def pose(t):
    return np.r_[t[:3, 3], Rotation.from_matrix(t[:3, :3]).as_quat(scalar_first=True)]


def robot(b, path, assets, pads, spec, mount):
    b.add_urdf(
        str(path / "robot.urdf"),
        floating=False,
        enable_self_collisions=False,
        xform=wp.transform(wp.vec3(*mount), wp.quat_identity()),
    )
    bodies = {k.split("/")[-1]: i for i, k in enumerate(b.body_label)}
    joints = [k.split("/")[-1] for k, j in zip(b.joint_label, b.joint_type) if j == n.JointType.REVOLUTE]
    if joints != list(spec.arms[0].joints + spec.end_effectors[0].hand.joints):
        raise ValueError(joints)
    home = [
        *spec.arms[0].q_home,
        0.34,
        0.055,
        0.12,
        0.015,
        0.12,
        0.14,
        0.0,
        0.21,
        0.10,
        0.17,
        0.0,
        0.25,
        0.12,
        0.20,
        0.0,
        0.28,
        0.15,
        0.03,
        0.23,
        0.0,
        0.31,
        0.16,
    ]
    b.joint_q[:] = home
    b.joint_target_q[:] = home
    b.joint_target_ke[:] = [1500.0] * 7 + [4.0] * 22
    b.joint_target_kd[:] = [100.0] * 7 + [0.055] * 22
    b.joint_armature[:] = [0.1] * 7 + [0.0002] * 22
    coll = n.ShapeFlags.COLLIDE_SHAPES
    hulls = []
    for i, body in enumerate(b.shape_body):
        if b.body_label[body].endswith(("_elastomer", "_DP")):
            b.shape_flags[i] &= ~int(coll | n.ShapeFlags.COLLIDE_PARTICLES)
        elif b.shape_flags[i] & coll and b.shape_type[i] == n.GeoType.MESH:
            hulls.append(i)
    if hulls:
        b.approximate_meshes(method="convex_hull", shape_indices=hulls, keep_visual_shapes=True)
    cfg = b.ShapeConfig(
        is_hydroelastic=True, kh=1.0e9, margin=0.0, gap=0.001, density=0.0, mu=0.8, is_visible=False
    )
    ids = []
    for digit in DIGITS:
        family = "thumb" if digit == "thumb" else "4f"
        dp = bodies[f"right_{digit}_DP"]
        pad = bodies[f"right_{digit}_elastomer"]
        with np.load(assets / "distals" / f"{family}_parts.npz") as data:
            vs = np.split(data["vertices"], np.cumsum(data["part_vertex_counts"])[:-1])
            fs = np.split(data["faces"], np.cumsum(data["part_face_counts"])[:-1])
        for v, f in zip(vs, fs, strict=True):
            b.add_shape_convex_hull(
                dp,
                mesh=n.Mesh(v, f.ravel(), compute_inertia=False),
                cfg=b.ShapeConfig(density=0.0, is_visible=False),
            )
        ids.append(b.add_shape_mesh(pad, mesh=pads.meshes[family], cfg=cfg, label=digit + "_pad"))
    b.shape_collision_group[:] = [-1] * len(b.shape_collision_group)
    return bodies, ids, np.array(home)


def look(eye, target):
    z = np.subtract(target, eye)
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    t = np.eye(4)
    t[:3, :3] = np.column_stack([x, np.cross(z, x), z])
    t[:3, 3] = eye
    return t


class Cameras:
    def __init__(self, model, flange):
        self.cam = SensorCamera(model)
        self.cam.create_default_light(enable_shadows=False)
        self.rgb = self.cam.allocate_image_color(2, 640, 480)
        self.z = self.cam.allocate_image_depth_forward(2, 640, 480)
        self.rays = self.cam.compute_camera_rays_pinhole(640, 480, fov=1.0, device=model.device)
        self.head = look([0.94, 0.34, 0.66], [0.5, -0.065, 0.46])
        self.mount = np.linalg.solve(flange, look([0.425, 0.042, 0.49], [0.62, -0.055, 0.46]))

    def read(self, state, flange):
        views = [self.head, flange @ self.mount]
        gl = [t @ np.diag([1.0, -1.0, -1.0, 1.0]) for t in views]
        transforms = wp.array(
            [
                wp.transform(wp.vec3(*t[:3, 3]), wp.quat(*Rotation.from_matrix(t[:3, :3]).as_quat()))
                for t in gl
            ],
            dtype=wp.transform,
            device=self.z.device,
        )
        self.cam.update(
            state,
            transforms,
            self.rays,
            color_image=self.rgb,
            forward_depth_image=self.z,
            world_indices=wp.array([0, 0], dtype=wp.int32, device=self.z.device),
        )
        rgb = self.rgb.numpy().view(np.uint8).reshape(2, 480, 640, 4)
        z = self.z.numpy().reshape(2, 480, 640)
        f = 240.0 / np.tan(0.5)
        k = np.array([[f, 0.0, 320.0], [0.0, f, 240.0], [0.0, 0.0, 1.0]])
        return {
            name: CameraImage(
                rgb[i, :, :, :3].copy(), np.where((z[i] > 0) & (z[i] < 10.0), z[i], 0.0), k, views[i]
            )
            for i, name in enumerate(("cam_head", "cam_right_wrist"))
        }


class W01Scene:
    """Subclass populate and success to reuse the robot, dynamics, cameras and tactile path."""

    gravity = (0.0, 0.0, -9.81)
    camera_type = Cameras
    capacity = 512
    gravity_feedforward = None

    def configure_robot(self, b):
        pass

    def populate(self, builder, body_q, episode):
        raise NotImplementedError

    def __init__(self, path, assets, spec, mount, episode):
        self.spec = spec
        pads = self.pads = Pads(assets)
        b = n.ModelBuilder(gravity=self.gravity)
        b.rigid_gap = 0.0002
        bodies, ids, home = robot(b, path, assets, pads, spec, mount)
        self.bodies, self.ids, self.home = bodies, ids, home
        self.configure_robot(b)
        model = b.finalize()
        state = model.state()
        n.eval_fk(model, state.joint_q, state.joint_qd, state)
        q = state.body_q.numpy()
        self.populate(b, q, episode)
        world = n.ModelBuilder(gravity=self.gravity)
        world.add_world(b)
        self.model = model = world.finalize()
        self.pipe = n.CollisionPipeline(
            model, reduce_contacts=True, broad_phase="explicit", rigid_contact_max=self.capacity, **getattr(self, "collision_options", {})
        )
        hydro = np.flatnonzero(model.shape_flags.numpy() & int(n.ShapeFlags.HYDROELASTIC))
        check_pairs(
            self.pipe.shape_pairs_filtered.numpy().reshape(-1, 2),
            ids,
            dict.fromkeys(ids, hydro),
            model.shape_label,
        )
        self.reader = PadReader(pads, model, self.pipe, ids)
        readable = {}
        for sensor, rows, _ in self.reader.sensors:
            if list(sensor.sensing_indices) != [ids[i] for i in rows]:
                raise RuntimeError("W01 sensor order mismatch")
            readable.update(zip(sensor.sensing_indices, sensor.counterpart_indices, strict=True))
        check_pairs(
            self.pipe.shape_pairs_filtered.numpy().reshape(-1, 2), ids, readable, model.shape_label
        )
        self.shape_bodies = model.shape_body.numpy().copy()
        self.contacts = self.pipe.contacts()
        self.solver = n.solvers.SolverMuJoCo(
            model,
            use_mujoco_contacts=False,
            disable_sensors=True,
            solver="newton",
            integrator="implicitfast",
            cone="elliptic",
            strict_capacity=True,
            njmax=2 * self.capacity,
            nconmax=self.capacity,
            iterations=50,
            tolerance=1e-10,
            ls_iterations=100,
            ls_tolerance=1e-5,
        )
        # MuJoCo Warp 4.1 clamps tolerance to 1e-6 on import. Restore the requested
        # convergence tolerance on the device for millinewton-scale fingertip loads.
        self.solver.mjw_model.opt.tolerance.fill_(1e-10)
        self.obs = self.solver.observables(
            kinds=[self.solver.ObservableKind.CONTACT_F], contacts=self.contacts
        )
        self.state, self.out = model.state(), model.state()
        self.ctrl = model.control()
        n.eval_fk(model, self.state.joint_q, self.state.joint_qd, self.state)
        self.initial = self.state.body_q.numpy().copy()
        self.camera = self.camera_type(model, matrix(q[bodies["panda_link8"]]))
        self.samples = [[] for _ in ids]
        self.count = 0
        self.dt = 0.004
        self.touch = np.zeros(5, bool)
        self.target = home.copy()

    def validate(self, target):
        arm = self.spec.arms[0]
        hand = self.spec.end_effectors[0].hand
        if np.any(target < np.r_[arm.q_min, hand.lower] - 1e-6) or np.any(
            target > np.r_[arm.q_max, hand.upper] + 1e-6
        ):
            raise ValueError("target outside joint limits")

    def tcp(self, q):
        ee = self.spec.end_effectors[0]
        return matrix(q[self.bodies[ee.ee_link]]) @ np.reshape(ee.T_ee_tcp, (4, 4))

    def advance(self, target, i, substeps, dt):
        if not i:
            self.samples = [[] for _ in self.ids]
        self.dt = dt
        cmd = self.ctrl.joint_target_q.numpy().copy()
        cmd[:29] = self.target + (target - self.target) * ((i + 1) / substeps)
        self.ctrl.joint_target_q.assign(cmd)
        s, c = self.state, self.contacts
        s.clear_forces()
        if self.gravity_feedforward is not None:
            s.body_f.assign(self.gravity_feedforward)
        self.pipe.collide(s, c)
        count = int(c.rigid_contact_count.numpy()[0])
        if count >= c.rigid_contact_max:
            raise RuntimeError("contact buffer saturated")
        self.solver.step(s, self.out, self.ctrl, c, dt, observables=self.obs)
        a, b = c.rigid_contact_shape0.numpy()[:count], c.rigid_contact_shape1.numpy()[:count]
        f = self.obs.contact_f.numpy()[:count, :3]
        p0, p1 = c.rigid_contact_point0.numpy()[:count], c.rigid_contact_point1.numpy()[:count]
        q = s.body_q.numpy()
        tcp = self.tcp(q)
        if not np.isfinite(f).all() or not np.isfinite(self.out.joint_q.numpy()).all():
            raise RuntimeError("nonfinite physics state")
        touching = penetrating(
            q,
            self.shape_bodies,
            a,
            b,
            p0,
            p1,
            c.rigid_contact_normal.numpy()[:count],
            c.rigid_contact_margin0.numpy()[:count],
            c.rigid_contact_margin1.numpy()[:count],
        )
        self.touching_rows = touching
        for j, idx in enumerate(self.ids):
            row = touching & ((a == idx) | (b == idx))
            force = f[a == idx].sum(0) - f[b == idx].sum(0)
            weight = np.linalg.norm(f[row], axis=1)
            pos = np.zeros(3)
            if row.any():
                points = np.where((a[row] == idx)[:, None], p0[row], p1[row])
                pos = np.average(points, axis=0, weights=weight if weight.sum() else None)
            rot = matrix(q[self.bodies[f"right_{DIGITS[j]}_elastomer"]])[:3, :3]
            loaded = np.linalg.norm(force) > 0.01
            self.touch[j] |= loaded
            self.samples[j].append(
                (rot.T @ force, pos, float(row.any()), float(loaded), tcp[:3, :3].T @ force)
            )
        self.count += 1
        self.state, self.out = self.out, s
        if i + 1 == substeps:
            self.target = target.copy()

    def observe(self):
        q = self.state.body_q.numpy()
        joints = self.state.joint_q.numpy().copy()
        ee = self.spec.end_effectors[0]
        tcp = self.tcp(q)
        depth, self.status = self.reader.read(self.state)
        tactile, tips = {}, {}
        for j, pad in enumerate(self.spec.tactile):
            tip, elastomer = ee.hand.tips[DIGITS[j]]
            tips[tip] = pose(matrix(q[self.bodies[tip]]))
            pp = pose(matrix(q[self.bodies[elastomer]]))
            code = encode(depth[j], self.pads.mask[j])
            flags, resolved = quality(self.pads.mask[j], self.status[j])
            tactile[pad.name] = pack_pad(
                pad,
                code,
                depth[j],
                pp,
                tcp,
                self.samples[j],
                self.count,
                self.dt,
                in_root=True,
                taxel_status=flags,
                resolved=resolved,
            )
        palm = pose(matrix(q[self.bodies[ee.ee_link]]))
        self.model.bvh_refit_shapes(self.state)
        cameras = self.camera.read(self.state, matrix(q[self.bodies["panda_link8"]]))
        return Frame(
            q=joints[:7],
            hands={ee.name: joints[7:29]},
            grippers={},
            ee={ee.name: (palm[:3], palm[3:])},
            cameras=cameras,
            tactile=tactile,
            tip_poses=tips,
            T_world_base=np.eye(4),
            contacts_unavailable=True,
        )

    def success(self):
        raise NotImplementedError

    def close(self):
        wp.synchronize_device(self.model.device)


class ProbeScene(W01Scene):
    """Zero-gravity diagnostic. Five unconstrained spheres initially clear of the pads."""

    gravity = (0.0, 0.0, 0.0)
    clearance = 0.003

    def populate(self, b, q, episode):
        bodies = self.bodies
        self.normals = []
        self.pad_rotations = []
        for digit in DIGITS:
            t = matrix(q[bodies[f"right_{digit}_elastomer"]])
            p, normal = np.asarray(PADS[digit])
            self.normals.append(t[:3, :3] @ normal)
            x = t[:3, 3] + t[:3, :3] @ (p + (0.007 + self.clearance) * normal)
            ball = b.add_body(
                xform=wp.transform(wp.vec3(*x), wp.quat_identity()), label=digit + "_probe"
            )
            cfg = b.ShapeConfig(
                is_hydroelastic=True,
                kh=1.0e10,
                sdf_max_resolution=64,
                sdf_narrow_band_range=(-0.005, 0.005),
                density=12000.0,
                gap=0.001,
                margin=0.0,
            )
            b.add_shape_sphere(ball, radius=0.007, cfg=cfg, color=(0.8, 0.2, 0.1))

    def advance(self, target, i, substeps, dt):
        # Operator-only basis for the conservation check. The SDK sees only the usual observation.
        q = self.state.body_q.numpy()
        self.pad_rotations.append(
            [matrix(q[self.bodies[f"right_{k}_elastomer"]])[:3, :3] for k in DIGITS]
        )
        super().advance(target, i, substeps, dt)

    def success(self):
        return self.touch.all(), self.touch.mean()


def w01_adapter(tasks, *, arm_home=None):
    """Tasks are (name, instruction, control horizon, W01Scene subclass) tuples."""
    assets = Path(os.environ["AMP_NEWTON_ASSETS"])
    path = Path(os.environ["AMP_NEWTON_ROBOT"]).resolve()
    desc, meshes = description(path, franka=True, right=True, sharpa=True)
    spec = robodojo_franka_sharpa_right(description_sha256(desc, meshes), tactile=True)
    if arm_home is not None:
        spec = replace(spec, arms=(replace(spec.arms[0], q_home=tuple(map(float, arm_home))),))
    status = {"shape": (240, 240), "dtype": "uint8", "unit": "flags", "frame": "elastomer_normal"}
    spec = replace(
        spec,
        tactile=tuple(replace(p, channels={**p.channels, "taxel_status": status}) for p in spec.tactile),
    )
    mount = np.reshape(desc.joints[0].origin, (4, 4))[:3, 3]
    return NewtonAdapter(
        spec,
        (desc, meshes),
        [
            Task(
                name,
                instruction,
                horizon,
                lambda episode, cls=cls: cls(path, assets, spec, mount, episode),
            )
            for name, instruction, horizon, cls in tasks
        ],
    )


def make_adapter():
    return w01_adapter(
        [("w01_reach", "Touch the five free spheres with the fingertips.", 50, ProbeScene)]
    )
