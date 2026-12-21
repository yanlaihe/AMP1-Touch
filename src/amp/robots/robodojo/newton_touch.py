"""Synchronous right W01 spatial sensing. Isaac drives the poses, Newton reads them."""
from multiprocessing import Pipe
import os
from pathlib import Path
import subprocess
import numpy as np
from scipy.ndimage import gaussian_filter
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def encode(depth, mask):
    """Legacy display encoding only. Physical deformation stays float32 mm."""
    value = np.where(depth < .5, depth / .005, 100 + (depth - .5) / .03)
    raw = np.clip(value, 0, 255).astype(np.uint8)
    blurred = gaussian_filter(raw.astype(np.float32), 1.5, radius=4, mode="mirror")
    return np.where(mask, np.rint(blurred), 0).astype(np.uint8)


def triangulate(geom, xyz):
    """Retain authored mesh cavities. Primitives and explicit convex hulls are convex."""
    if geom.GetTypeName() == "Mesh" and geom.GetAttribute("physics:approximation").Get() != "convexHull":
        counts = np.asarray(geom.GetAttribute("faceVertexCounts").Get(), dtype=int)
        indices = np.asarray(geom.GetAttribute("faceVertexIndices").Get(), dtype=np.int32)
        if np.all(counts == 3):
            faces = indices.reshape(-1, 3)
        else:
            first = np.repeat(counts.cumsum() - counts, counts - 2)
            second = np.arange(len(first)) - np.repeat((counts-2).cumsum() - counts + 2, counts-2) + first + 1
            faces = indices[np.column_stack((first, second, second+1))]
        if geom.GetAttribute("orientation").Get() == "leftHanded":
            faces = faces[:, ::-1]
        return faces
    hull = ConvexHull(xyz)
    faces = hull.simplices.copy()
    a, b, c = xyz[faces].transpose(1, 0, 2)
    reverse = (np.cross(b-a, c-a) * hull.equations[:, :3]).sum(axis=1) < 0
    faces[reverse] = faces[reverse, ::-1]
    return faces


def pose(T):
    return np.r_[T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_quat()]


class NewtonTouch:
    def __init__(self, root=None):
        if root is None:
            root = os.environ.get("AMP_NEWTON_ROOT") or Path(os.environ["AMP_SHARPA_EXTERNAL"]) / "newton-w01"
        root = Path(root).resolve()
        python = root / "venv/bin/python"
        asset = root / "flexiv_rizon4s_sharpa_wave"
        if not python.is_file() or not (asset/"pads/taxel_layouts.npz").is_file():
            raise FileNotFoundError(f"Install Newton W01 runtime in {root} (see docs/newton-w01.md)")
        # Keep Isaac's Warp, Python paths and shared libraries out of this process.
        env = {k: os.environ[k] for k in ("HOME", "PATH", "CUDA_VISIBLE_DEVICES", "TMPDIR", "LANG",
                                          "CUDA_DEVICE_ORDER", "XDG_CACHE_HOME") if k in os.environ}
        self.conn, child = Pipe()
        with child:
            self.proc = subprocess.Popen([str(python), "-I", str(Path(__file__).with_name("newton_worker.py")),
                                          str(child.fileno()), str(asset)], env=env,
                                         pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL)
        try:
            self.mask = self.receive(np.bool_)
        except BaseException:
            self.close()
            raise

    def receive(self, dtype):
        if not self.conn.poll(180):
            raise TimeoutError("Newton W01 worker timed out")
        return np.frombuffer(self.conn.recv_bytes(), dtype).reshape(5, 240, 240)

    def read(self, pad_poses, objects):
        """objects yields (rigid pose, local mesh vertices, triangles, active finger indices)."""
        depth = np.zeros(self.mask.shape, np.float32)
        status = np.zeros(self.mask.shape, np.uint8)
        for transform, xyz, faces, indices in objects:
            for array, dtype in ((np.vstack((transform, pad_poses)), np.float32),
                                 (xyz, np.float32), (faces, np.int32)):
                self.conn.send_bytes(np.ascontiguousarray(array, dtype).tobytes())
            mm = self.receive(np.float32)
            flags = self.receive(np.uint8)
            for i in indices:
                np.maximum(depth[i], mm[i], out=depth[i])
                status[i] |= flags[i]
        return depth, status

    def close(self):
        self.conn.close()
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
