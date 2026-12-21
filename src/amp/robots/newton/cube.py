"""Gravity tabletop grasp with an unconstrained 50 mm cube."""

import numpy as np
import warp as wp

from .w01 import Cameras, W01Scene, look, matrix, w01_adapter

NAME = "w01_cube"
INSTRUCTION = "Grasp the orange cube and lift it. For the final second, maintain at least 5 cm of vertical clearance between the lowest point of the cube and the tabletop, with at least two fingertips continuously bearing load."
HOME = np.array(
    [
        0.03754,
        -0.30461,
        -0.02939,
        -2.54457,
        2.47013,
        2.85699,
        0.36439,
        1.80,
        -0.21266,
        0.075,
        0.30,
        0.01,
        0.595,
        0.257,
        0.10,
        0.369,
        0.503,
        0.30,
        0.513,
        0.074,
        0.14,
        0.10,
        0.28,
        0.15,
        0.05,
        0.18,
        0.14,
        0.25,
        0.20,
    ]
)


class CubeCameras(Cameras):
    def __init__(self, model, flange):
        super().__init__(model, flange)
        self.head = look([0.55, 0.31, 0.17], [0.33, -0.087, 0.034])
        self.mount = np.linalg.solve(flange, look([0.216, 0.036, 0.217], [0.343, -0.087, -0.037]))


class Cube(W01Scene):
    camera_type = CubeCameras

    def configure_robot(self, b):
        self.home[:] = HOME
        b.joint_q[:] = HOME.tolist()
        b.joint_target_q[:] = HOME.tolist()

    def populate(self, b, q, episode):
        self.table_z = -0.04695
        self.half = 0.025

        def pose(z):
            return wp.transform(wp.vec3(0.33785, -0.087, z), wp.quat_identity())

        cfg = b.ShapeConfig(
            is_hydroelastic=True,
            kh=1e10,
            mu=0.6,
            sdf_max_resolution=128,
            sdf_narrow_band_range=(-0.008, 0.008),
            density=0.0,
            gap=0.001,
            margin=0.0,
        )
        b.add_shape_box(
            -1,
            xform=pose(self.table_z - 0.025),
            hx=0.21,
            hy=0.21,
            hz=0.025,
            cfg=cfg,
            color=(0.34, 0.43, 0.52),
            label="table",
        )
        self.obj = b.add_body(xform=pose(self.table_z + self.half + 0.0005), label="cube")
        cfg = b.ShapeConfig(
            is_hydroelastic=True,
            kh=1e10,
            mu=0.6,
            sdf_max_resolution=64,
            sdf_narrow_band_range=(-0.005, 0.005),
            density=400.0,
            gap=0.001,
            margin=0.0,
        )
        self.collider = b.add_shape_box(
            self.obj,
            hx=self.half,
            hy=self.half,
            hz=self.half,
            cfg=cfg,
            label="orange_cube",
            color=(1.0, 0.17, 0.02),
        )
        self.trace = []
        self.streak = 0

    def __init__(self, *args):
        super().__init__(*args)
        # Ideal gravity compensation of the robot links only.
        f = np.zeros((self.model.body_count, 6), np.float32)
        links = list(self.bodies.values())
        f[links, :3] = -self.model.body_mass.numpy()[links, None] * np.asarray(self.gravity)
        self.gravity_feedforward = f

    def advance(self, target, i, substeps, dt):
        previous = self.trace[-1][1] if self.trace else 0.0
        super().advance(target, i, substeps, dt)
        t = matrix(self.state.body_q.numpy()[self.obj])
        h = t[2, 3] - self.half * abs(t[2, :3]).sum() - self.table_z
        c = self.contacts
        n = int(c.rigid_contact_count.numpy()[0])
        a, b = c.rigid_contact_shape0.numpy()[:n], c.rigid_contact_shape1.numpy()[:n]
        f = self.obs.contact_f.numpy()[:n, :3]
        active = []
        for pad in self.ids:
            mask = ((a == pad) & (b == self.collider)) | ((b == pad) & (a == self.collider))
            active.append(np.linalg.norm(f[mask & self.touching_rows].sum(0)) > 0.01)
        self.streak = self.streak + 1 if min(previous, h) >= 0.05 and sum(active) >= 2 else 0
        self.trace.append([self.count, h, *t[:3, 3], *active, self.streak])

    def success(self):
        ok = self.streak * self.dt >= 1.0
        return ok, float(ok)


def make_adapter():
    return w01_adapter([(NAME, INSTRUCTION, 200, Cube)], arm_home=HOME[:7])
