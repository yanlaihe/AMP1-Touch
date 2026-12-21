"""Isolated Newton process. No Isaac modules or agent data in this interpreter."""
from functools import lru_cache
from multiprocessing.connection import Connection
from pathlib import Path
import sys
import traceback

import newton
from newton.sensors import SensorTactile
import numpy as np
import warp as wp

DIGITS = ("thumb", "index", "middle", "ring", "pinky")
# Settings from Newton's example_sensor_tactile.py, in SI units.
SDF_OPTIONS = dict(max_resolution=64, narrow_band_range=(-0.005, 0.005), margin=0.0101)


class Pads:
    def __init__(self, assets):
        if not wp.get_device().is_cuda:
            raise RuntimeError("Newton texture SDFs require CUDA. Check the Warp build and driver.")
        self.meshes = {}
        folder = Path(assets) / "pads"
        with np.load(folder / "taxel_layouts.npz") as data:
            self.layouts = dict(data)
        for family in ("thumb", "4f"):
            sdf = newton.SDF.create_from_file(folder / f"{family}.newton_sdf.npz")
            with np.load(folder / f"{family}_mesh.npz") as mesh:
                self.meshes[family] = newton.Mesh(mesh["vertices"], mesh["faces"].ravel(),
                                                  compute_inertia=False, sdf=sdf)
        self.mask = np.stack([self.layouts[k+"_mask"] for k in ("thumb", *["finger"]*4)])
        if self.mask.shape != (5, 240, 240) or self.mask.dtype != bool:
            raise ValueError("unexpected W01 layout")


class PadReader:
    """Read official W01 taxels directly from a Newton state without advancing it."""
    def __init__(self, pads, model, pipeline, ids, counterparts=None):
        self.sensors = []
        for family, rows in (("thumb", [0]), ("finger", [1, 2, 3, 4])):
            sensor = SensorTactile(model, pipeline, [ids[i] for i in rows],
                                    pads.layouts[family+"_points"], pads.layouts[family+"_normals"],
                                    counterpart_shapes=counterparts, reference_search=.002)
            self.sensors.append((sensor, rows, pads.layouts[family+"_mask"]))

    def read(self, state):
        depth = np.zeros((5, 240, 240), np.float32)
        status = np.zeros_like(depth, dtype=np.uint8)
        flag = SensorTactile.Status
        for sensor, rows, mask in self.sensors:
            sensor.update(state)
            mm = sensor.deformation.numpy() * 1000.
            flags = sensor.status.numpy()
            if not np.isfinite(mm).all() or np.any(flags & flag.NO_REFERENCE) or np.any(mm < 0):
                raise RuntimeError("invalid SensorTactile reading")
            mm[(flags & (flag.GEOMETRIC_MISS | flag.UNRESOLVED | flag.DEPTH_LIMIT)) != 0] = 0.
            for i, row in enumerate(rows):
                depth[row, mask] = mm[i]
                status[row, mask] = flags[i]
        return depth, status


class Scene:
    """Five official pads and one counterpart, driven by measured world poses (xyzw)."""
    def __init__(self, pads, vertices, triangles):
        builder = newton.ModelBuilder()
        cfg = builder.ShapeConfig(is_hydroelastic=True, kh=1.e9, margin=0., gap=.001, density=0.)
        other = newton.Mesh(vertices, triangles.ravel(), compute_inertia=False)
        other.build_sdf(**SDF_OPTIONS)
        target = builder.add_shape_mesh(builder.add_body(label="other"), mesh=other, cfg=cfg)
        ids = []
        for name in DIGITS:
            body = builder.add_body(label=name)
            mesh = pads.meshes["thumb" if name == "thumb" else "4f"]
            ids.append(builder.add_shape_mesh(body, mesh=mesh, cfg=cfg, label=name+"_pad"))
        self.model = builder.finalize()
        self.state = self.model.state()
        self.pipeline = newton.CollisionPipeline(self.model)
        self.reader = PadReader(pads, self.model, self.pipeline, ids, [target])

    def read(self, poses):
        poses = np.ascontiguousarray(poses, dtype=np.float32)
        if (poses.shape != (6, 7) or not np.isfinite(poses).all()
                or not np.allclose(np.linalg.norm(poses[:, 3:], axis=1), 1, atol=1e-5)):
            raise ValueError("invalid counterpart or pad transform")
        self.state.body_q.assign(poses)
        return self.reader.read(self.state)


def serve(conn, assets):
    pads = Pads(assets)
    conn.send_bytes(pads.mask.tobytes())
    # Each entry owns the collision pipeline and SDF. Never reuse a changed mesh.
    @lru_cache(maxsize=8)
    def build(v, f):
        return Scene(pads, np.frombuffer(v, np.float32).reshape(-1, 3).copy(),
                     np.frombuffer(f, np.int32).copy())

    while True:
        try:
            poses = conn.recv_bytes()
        except EOFError:
            return
        scene = build(conn.recv_bytes(), conn.recv_bytes())
        depth, status = scene.read(np.frombuffer(poses, np.float32).reshape(6, 7))
        conn.send_bytes(depth.tobytes())
        conn.send_bytes(status.tobytes())


if __name__ == "__main__":
    with Connection(int(sys.argv[1])) as connection:
        try:
            serve(connection, sys.argv[2])
        except Exception:
            traceback.print_exc()
            raise
