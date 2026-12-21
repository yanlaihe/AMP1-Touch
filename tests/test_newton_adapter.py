"""CPU contract tests. The GPU suite lives in scripts/validate_newton_amp.py."""

from types import SimpleNamespace

import pytest

from amp.robots.newton import NewtonAdapter, Task


class Scene:
    def __init__(self, episode):
        self.episode = episode
        self.samples = []
        self.closed = False

    def observe(self):
        return self.episode, len(self.samples)

    def validate(self, q):
        if abs(q[0]) > 1:
            raise ValueError("limits")

    def advance(self, target, i, total, dt):
        if self.episode == 1 and i == 2:
            raise RuntimeError("solver")
        self.samples.append((target[0], i, total, dt))

    def success(self):
        return False, 0.0

    def close(self):
        self.closed = True


def adapter(*tasks):
    return NewtonAdapter(SimpleNamespace(action_dim=1), None, tasks or [Task("demo", "Move.", 2, Scene)])


def test_substeps_only_advance_with_action():
    a = adapter()
    a.load("demo")
    a.reset(0)
    assert a.control_dt() == 0.04
    for bad in ([], [1, 2], [float("nan")], [1.01]):
        with pytest.raises(ValueError):
            a.apply(bad)
    assert a.observe() == (0, 0)
    a.apply([0.1])
    assert a.scene.samples == [(0.1, i, 10, 0.004) for i in range(10)]
    assert a.observe() == a.observe() == (0, 10)
    assert a.success() == (False, 0)
    a.apply([0.2])
    with pytest.raises(RuntimeError):
        a.apply([0])
    prev = a.scene
    a.reset(4)
    assert prev.closed and a.observe() == (4, 0)
    a.close()
    a.close()


def test_no_retry_of_partial_action():
    a = adapter()
    a.load("demo")
    a.reset(1)
    broken = a.scene
    with pytest.raises(RuntimeError, match="solver"):
        a.apply([0])
    assert broken.closed and len(broken.samples) == 2
    with pytest.raises(RuntimeError, match="reset"):
        a.apply([0])
    a.reset(2)
    assert a.observe() == (2, 0)


def test_registration():
    one = Task("a", "A", 20, Scene, dt=0.002, substeps=4)
    assert adapter(one).tasks()[0]["episode_length_s"] == 0.16
    for tasks in (
        [one, one],
        [Task("../a", "A", 1, Scene)],
        [Task("a", "A", 0, Scene)],
    ):
        with pytest.raises(ValueError):
            adapter(*tasks)


def test_rotated_pad_gap_and_static_world():
    import numpy as np

    from amp.robots.newton.contact import penetrating

    r = np.sqrt(0.5)
    # Rotate pad X into world Y. Effective pad thickness is 0.5 mm.
    poses = np.array([[0.0, 1.0, 0.0, 0.0, 0.0, r, r]])
    bodies = np.array([0, -1])
    p0 = np.tile([0.01, 0.0, 0.0], (3, 1))
    p1 = np.array([[0, 1.0115, 0], [0, 1.0104, 0], [0, 1.009, 0]])
    normal = np.tile([0.0, 1.0, 0.0], (3, 1))
    a, b = np.zeros(3, int), np.ones(3, int)
    for args in ((a, b, p0, p1, normal, 0.0005, 0.0), (b, a, p1, p0, -normal, 0.0, 0.0005)):
        assert penetrating(poses, bodies, *args).tolist() == [False, True, True]


def test_taxel_quality():
    import numpy as np

    from amp.robots.newton.contact import quality

    mask = np.array([True, True, False])
    for status in (0, 1, 4, 5, 64, 128):
        codes, ok = quality(mask, np.array([0, status, 0], np.uint8))
        assert codes.tolist() == [0, status, 255]
        assert ok == (status in (0, 1))


def test_asset_coverage():
    from amp.robots.newton.contact import check_pairs

    labels = ["thumb", "index", "box", "table"]
    pairs = [(0, 2), (2, 1), (0, 3)]
    check_pairs(pairs, [0, 1], {0: [2, 3], 1: [2]}, labels)
    with pytest.raises(ValueError, match="table"):
        check_pairs(pairs, [0, 1], {0: [2], 1: [2]}, labels)
    with pytest.raises(ValueError, match="index"):
        check_pairs([(0, 2)], [0, 1], {0: [2]}, labels)


def test_partial_archive_marks_uncertain_dispatch(tmp_path):
    import json

    import numpy as np

    from amp.robots.capgym.adapter import Frame

    class Interrupted(Scene):
        def observe(self):
            return Frame(np.array([0.0]), {}, {}, {})

    a = adapter(Task("test", "Move.", 2, Interrupted))
    a.archive_root = tmp_path
    a.spec = SimpleNamespace(action_dim=1, cameras=(), to_dict=dict)
    a.load("test")
    a.reset(1)
    with pytest.raises(RuntimeError, match="solver"):
        a.apply([0.1])
    path = a.last_recording
    assert json.loads((path / "end.json").read_text()) == {
        "reason": "interrupted",
        "result": None,
        "last_frame": 0,
    }
    rows = [json.loads(s) for s in (path / "control-steps.jsonl").read_text().splitlines()]
    assert rows[-1]["dispatch"] == 1 and not (path / "000001.npz").exists()
    a.reset(0)
    assert a.last_recording != path
    a.observe()
    a.observe()
    a.apply([0.1])
    a.finish_recording("published", {"steps": 1})
    assert len(list(a.last_recording.glob("*.npz"))) == 2


def test_newton_agent_reference():
    from amp.agents.coffee_control import REFERENCE, cv11_prompt, newton_reference
    from amp.agents.prompt import system_text
    from amp.contracts.feedback import TASKS
    from amp.harnesses import registry

    cfg = TASKS["w01_cube"]
    harness = registry.load(cfg.harness)
    text = system_text(harness.prompt_overrides.get("amp1", "amp1"), registry.reference_text(harness))
    base = cv11_prompt(text + "\n" + REFERENCE)
    actual = newton_reference(base, cfg.horizon)
    assert "200-step budget" in actual and "500-step budget" not in actual
    assert "coffee machine" not in actual and "task recipe" not in actual.lower()
    assert "taxel_status" in actual and "Robot self-collisions are disabled" in actual
    assert "grasp_newton_cube" not in actual and "w01_cube" not in actual
    assert "50-step budget" in newton_reference(base, TASKS["w01_reach"].horizon)
