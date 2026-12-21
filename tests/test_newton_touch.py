import numpy as np
from amp.robots.robodojo.newton_touch import NewtonTouch, encode, pose, triangulate


def test_off_skin_stays_zero_and_depth_unmodified():
    data = np.zeros((240, 240), np.float32)
    data[120:, :] = 0.5
    mask = data > 0
    code = encode(data, mask)
    assert code.dtype == np.uint8 and code[150, 120] == 100
    assert not code[~mask].any() and data[120, 120] == .5


def test_orientation_and_pose():
    vertices = np.indices((2,2,2)).reshape(3,-1).T - .5
    geom = type("Box", (), {"GetTypeName": lambda self: "Cube"})()
    faces = triangulate(geom, vertices)
    a, b, c = vertices[faces].transpose(1,0,2)
    assert np.all(np.sum(a*np.cross(b-a,c-a),axis=1)>0)
    np.testing.assert_allclose(pose(np.eye(4)), [0,0,0,0,0,0,1])


def test_pair_mask_and_max():
    class Sink:
        def send_bytes(self, b):
            pass
    s = object.__new__(NewtonTouch)
    s.conn = Sink()
    s.mask = np.ones((5,240,240),bool)
    reply = iter([.4,1,.2,4])
    s.receive = lambda dtype: np.full(s.mask.shape, next(reply), dtype)
    q = np.array([0,0,0,0,0,0,1])
    pads = np.tile(q,(5,1))
    depth, flags = s.read(pads, [(q,[],[],[0,2]),(q,[],[],[2,3])])
    np.testing.assert_allclose(depth[:,0,0],[.4,0,.4,.2,0])
    np.testing.assert_array_equal(flags[:,0,0],[1,0,5,4,0])
    clear, _ = s.read(pads, [])
    assert not clear.any()
