import numpy as np

from examples.coffee.feedback import run


def test_feedback_across_stiffness(monkeypatch):
    # The fixture and controller run in the same process as the HTTP client.
    for key in ("AMP_C1", "AMP_C2", "AMP_CV1", "AMP_CV11", "AMP_CONTROL_TASK"):
        monkeypatch.delenv(key, raising=False)
    soft, a, d1 = run(1.)
    firm, b, d2 = run(2.)
    assert soft > firm + .05
    np.testing.assert_allclose(a, b, atol=.012)
    np.testing.assert_allclose(d1, 2*d2, atol=.012)
