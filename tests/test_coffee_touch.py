import unittest
import os
from pathlib import Path
from amp.robots.robodojo.coffee_touch import Skin, ConvexHull, np
from amp.robots.robodojo.sharpa_w01 import PADS
from scipy.spatial.transform import Rotation


class TestSkin(unittest.TestCase):
    @unittest.skipUnless(os.getenv("AMP_SHARPA_EXTERNAL"), "requires vendor taxel maps")
    def test_reference_surface(self):
        folder = Path(os.environ["AMP_SHARPA_EXTERNAL"]) / "sharpa-tactile-sensor-assets/wave_01"
        for finger, (p, n) in PADS.items():
            tag = "TH" if finger == "thumb" else "4F"
            s = Skin(folder, tag)
            n = np.array(n)
            n /= np.linalg.norm(n)
            p = np.array(p)
            b = np.flatnonzero(s.ok).tolist().index(120 * 240 + 120)
            np.testing.assert_allclose(p, s.p[b], atol=1e-6)
            np.testing.assert_allclose(n, s.n[b], atol=1e-5)
            # A flat reference coupon with known depth, rigid transformation
            x = np.cross(n, [1, 0, 0])
            x /= np.linalg.norm(x)
            y = np.cross(n, x)
            V = (np.indices((2, 2, 2)).reshape(3, -1).T - 0.5) * [0.012, 0.012, 0.002]
            V = V @ np.array([x, y, n]) + p + 0.0005 * n
            C = ConvexHull(V)
            X = np.eye(4)
            X[:3, :3] = Rotation.from_rotvec([0.36, -1.8, 0.134]).as_matrix()
            X[:3, 3] = [0.174, 0.19, 1.16]
            for offset in (0, 0.00025, 0.001):
                Y = X.copy()
                Y[:3, 3] += Y[:3, :3] @ n * offset
                code, d = s.draw(X, [(Y, [(V.min(0), V.max(0), C.equations)])])
                assert abs(d[120, 120] - max(0, 0.5 - 1000 * offset)) < 0.0001, d[120, 120]
                assert np.isfinite(d).all()


class TestSharedBuffers(unittest.TestCase):
    def test_friction_query_reuses_pair_indices(self):
        from amp.robots.robodojo.coffee_touch import Contacts
        from types import SimpleNamespace

        class Tensor:
            def __init__(self, data):
                self.data = np.asarray(data)

            def cpu(self):
                return self

            def numpy(self):
                return self.data

        offsets = Tensor([[0]])

        class View:
            def get_contact_data(self, dt):
                return (
                    Tensor([[1], [0]]),
                    Tensor([[0, 0, 0.002], [0.08, 0, 0]]),
                    Tensor([]),
                    Tensor([[0], [0]]),
                    Tensor([[1]]),
                    offsets,
                )

            def get_friction_data(self, dt):
                offsets.data[:] = 1
                return Tensor([[0, 0, 0], [0.2, 0, 0]]), Tensor([]), Tensor([[1]]), offsets

            def get_contact_force_matrix(self, dt):
                return Tensor([[[0.0, 0.0, 1.0]]])

            def get_net_contact_forces(self, dt):
                return Tensor([[0.0, 0.0, 1.0]])

        c = SimpleNamespace(
            view=View(),
            kinematics=lambda: None,
            tick=0,
            residual=0,
            order=[0],
            active=[[]],
            pose=[np.array([0, 0, 0, 1, 0, 0, 0])],
            paths=["table"],
            events=[],
            pose_error=0,
            tcp_error=0,
            tcp=np.eye(4),
        )
        force, point, contact, loaded, tcp = Contacts.sample(c)[0]
        np.testing.assert_allclose(point, [0, 0, 0.002])
        np.testing.assert_allclose(force, [0.2, 0, 1])
        self.assertEqual((contact, loaded), (1, 1))
