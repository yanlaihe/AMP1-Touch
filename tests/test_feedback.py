"""Operator-only C v1.4 gates. Synthetic policies are not part of the prompt."""
from dataclasses import replace
from pathlib import Path
import sys

import numpy as np
import pytest

from examples.coffee.rig import Fixture, Rig, rh, fixture_spec
from examples.coffee.sandbox import kernel
from amp.contracts.feedback import COFFEE, TASKS


@pytest.fixture(autouse=True)
def enabled(monkeypatch):
    for key in ("AMP_C1","AMP_C2","AMP_CV1","AMP_CV11"):
        monkeypatch.setenv(key,"1")


class Counter:
    def __init__(self):
        self.k = 0

    def update(self, o):
        assert len(o.history) == min(self.k, 2)
        self.k += 1
        if self.k == 4:
            return rh.Stop("enough")
        arm = o.reference.arm_target.copy()
        if o.tactile.count[0]:
            arm[0] += .001 * o.tactile.mean[0,0] * self.k
        action = rh.Action(arm, o.reference.hand_target)
        return rh.Hold(action) if self.k == 2 else action


@pytest.mark.parametrize("alternate",[False,True])
def test_replay_and_confirmations(tmp_path,monkeypatch,alternate):
    cfg=COFFEE
    if alternate:
        cfg=replace(COFFEE,task="other_fixture",horizon=12,samples=5,control_hz=50,
                    history_steps=5,history_page=4,metrics="fixture_metrics").validate()
        monkeypatch.setitem(TASKS,cfg.task,cfg)
        monkeypatch.setenv("AMP_CONTROL_TASK",cfg.task)
    spec=fixture_spec()
    spec=replace(spec,tactile=tuple(replace(t,samples_per_step=cfg.samples) for t in spec.tactile))
    sim=Fixture(spec,12)
    sim.force=1.
    with Rig(tmp_path,sim) as rig:
        ep=rig.sdk
        before=ep.control_observe()
        plan=np.tile(np.r_[before.arm.q,before.hand.q],(4,1))
        controller=Counter()
        out=ep.run_controller(controller,plan=plan,max_steps=4,window=2)
        assert out.steps==3 and out.reason=="enough"
        rows=ep.sensor_page(count=4)
        test=Counter()
        res=ep.preview_controller(test,rows,plan=plan,window=2)
        assert not len(rows[0].t_rel_s)
        np.testing.assert_allclose(rows[1].t_rel_s,np.arange(1-cfg.samples,1)/(cfg.control_hz*cfg.samples))
        assert test.k==0 and controller.k==4
        assert len(res)==4 and res[-1].stop_reason=="enough" and res[-1].proposed is None
        assert res[1].hold and len(sim.actions)==3
        for j,(a,b) in enumerate(zip(out.history,res)):
            assert b.within_limits and a.input_step==b.input_step==j and a.step==j+1
            assert not a.sent.flags.writeable and not b.proposed.flags.writeable
            np.testing.assert_allclose(a.sent,b.proposed,atol=1e-6)
            np.testing.assert_allclose(a.sent,sim.actions[j])
            np.testing.assert_allclose(a.measured,rows[j+1].command,atol=1e-6)
            np.testing.assert_allclose(a.tracking_error,a.measured-a.sent)
            np.testing.assert_allclose(a.reference_delta,b.reference_delta,atol=1e-6)
            assert a.hold==b.hold
        assert ep.control_observe().step==3


def test_real_kernel_isolation(tmp_path):
    with Rig(tmp_path,Fixture(fixture_spec(),12)) as r:
        k=kernel(r)
        result=k.run("""import numpy as np
class P:
    calls=0
    def update(self,o):
        self.calls+=1
        return rh.Action(o.arm.q,o.hand.q)
p=P()
rows=ep.sensor_page(count=3)
x=ep.preview_controller(p,rows)
assert x[0].within_limits and p.calls==0
class Bad:
    def update(self,o):
        return ep.control_step(rh.Action(o.arm.q,o.hand.q),expected_seq=o.seq)
try: ep.preview_controller(Bad())
except RuntimeError as e: print(str(e)[:160])
else: raise AssertionError('nested motion')
assert ep.control_observe().step==0
""",timeout_s=16)
        assert not result.error,(result.error,result.stderr)
        assert not r.sim.actions and not r.srv.control.busy


def test_sensor_parity_and_validation(tmp_path,monkeypatch):
    from robolab_harness.control import Record
    cfg=replace(COFFEE,task="short_history",history_steps=3,history_page=3)
    monkeypatch.setitem(TASKS,cfg.task,cfg)
    monkeypatch.setenv("AMP_CONTROL_TASK",cfg.task)

    class Inspect:
        def update(self,o):
            assert len(o.cameras)==2 and o.tactile.depth.shape==(5,240,240)
            assert o.cameras["cam_head"].depth.shape==(48,64)
            return rh.Action(o.arm.q,o.hand.q)

    with Rig(tmp_path,Fixture(fixture_spec(),10)) as rig:
        ep=rig.sdk
        start=ep.control_observe()
        for i in range(3):
            snap=ep.control_observe()
            ep.control_step(rh.Action(snap.arm.q,snap.hand.q),expected_seq=snap.seq)
        now=ep.control_observe(fields=("joints","rgbd","tactile_force","depth","tacmap"))
        assert ep.preview_controller(Inspect(),[now])[0].reference_delta is None
        page=ep.sensor_page(count=3,fields=("joints","tactile_force","depth","tacmap"))
        past=page[-1].observation
        assert set(now._items) == set(past._items)
        assert not past.cameras and past.tactile.depth is page[-1].depth
        for key in ("step","seq","sim_time","session","sample_dt_s","fingers","map_fingers",
                    "control_dt","remaining","quaternion","force_frame","pose_frame","depth_unit"):
            assert getattr(now,key)==getattr(past,key)
        for key in ("tcp","joint_velocity","tcp_velocity","target_lower","target_upper"):
            np.testing.assert_array_equal(getattr(now,key),getattr(past,key))
        for key,v in past.tactile._items.items():
            np.testing.assert_array_equal(v,getattr(now.tactile,key))
            assert not v.flags.writeable
        stale=Record(**{**past._items,"session":"other"})
        mistimed=Record(**{**past._items,"sim_time":past.sim_time+1})
        future=Record(**{**past._items,"step":past.step+1})
        for batch in ([start],[],[page[0],page[2]],page[::-1],[page[1],mistimed],
                      [future],[stale],[past,past],page+page):
            with pytest.raises(ValueError):
                ep.preview_controller(Inspect(),batch)
        assert len(rig.sim.actions)==3


def test_worker_failures_and_limits(tmp_path):
    from robolab_harness.control_preview import _worker
    import time
    with pytest.raises(TimeoutError):
        _worker(lambda:time.sleep(1),timeout=.05)
    class Check:
        def __init__(self,how):
            self.how=how
        def update(self,o):
            if self.how=="bad":
                raise LookupError("controller failed")
            if self.how=="nan":
                return rh.Action(o.arm.q*np.nan,o.hand.q)
            if self.how=="file":
                Path("bad-preview-file").write_text("x")
            if self.how=="mutate":
                o.hand.q[0]=9
            return rh.Action(o.arm.q+1,o.hand.q)
    with Rig(tmp_path) as rig:
        ep=rig.sdk
        for mode in ("bad","nan","file","mutate"):
            with pytest.raises(RuntimeError):
                ep.preview_controller(Check(mode))
        item,=ep.preview_controller(Check("limit"))
        assert not item.within_limits and item.reference is None
        assert not rig.sim.actions and not rig.srv.control.busy
        class Pause:
            def update(self,o):
                return rh.Stop("pause")
        result=ep.run_controller(Pause(),max_steps=1)
        assert result.history==() and result.steps==0


def test_feedback_plan_in_preview_does_not_advance_live(tmp_path):
    class Follow:
        def update(self,o):
            return rh.Hold(o.reference) if not o.history else o.reference
    with Rig(tmp_path,Fixture(fixture_spec(),10)) as r:
        ep=r.sdk
        o=ep.control_observe()
        plan=np.r_[o.arm.q,o.hand.q][None,:]
        result=ep.run_controller(Follow(),plan=plan,max_steps=3)
        assert result.reason=="complete"
        rows=ep.sensor_page(count=3)
        tests=ep.preview_controller(Follow(),rows,plan=plan)
        assert len(tests)==2 and tests[0].hold and not tests[1].hold
        np.testing.assert_array_equal(tests[0].reference,tests[1].reference)
        assert ep.control_observe().step==2


@pytest.mark.parametrize("ordinary", [False, True])
def test_last_confirmed_motion(tmp_path, ordinary):
    with Rig(tmp_path, Fixture(fixture_spec(), 50)) as rig:
        ep = rig.sdk
        q = ep.control_observe().hand.q.tolist()
        if ordinary:
            ep.ee("right_hand").hand(q, duration=.16)
            old = ep.tactile(chunk="last")["chunk_id"]
        rig.sim.force = 2.
        class Keep:
            def update(self, o):
                return rh.Action(o.arm.q, o.hand.q)
        result = ep.run_controller(Keep(), max_steps=17)
        t = ep.tactile(chunk="last")
        assert t["chunk_id"] is None
        assert [w["frame_seq"] for w in t["history"]] == [a.confirmed_seq for a in result.history]
        start = result.history[0].step
        pages = ep.sensor_page(first=start, count=16) + ep.sensor_page(first=start+16)
        for a, row, w in zip(result.history, pages, t["history"], strict=True):
            assert row.step == a.step and row.peak[0] == 2.
            np.testing.assert_array_equal(w["sample_steps"], row.sample_steps)
            np.testing.assert_array_equal(w["force"], row.force)
        if ordinary:
            assert all(not w["force"].any() for w in ep.tactile(chunk=old)["history"])
        rig.sim.force = 1.
        ep.ee("right_hand").hand(q, duration=.16)
        t = ep.tactile(chunk="last")
        assert t["chunk_id"] is not None and t["history"][-1]["force"].max() == 1.


@pytest.mark.parametrize("fault", ["callback", "rejected", "lost"])
def test_partial_result(tmp_path, monkeypatch, fault):
    with Rig(tmp_path, Fixture(fixture_spec(), 10)) as rig:
        ep = rig.sdk
        post = ep._post
        def drop(path, *args, **kw):
            reply = post(path, *args, **kw)
            if path == "api/control/step" and len(rig.srv.control.entries) == 3:
                raise TimeoutError("receipt unavailable")
            return reply
        if fault == "lost":
            monkeypatch.setattr(ep, "_post", drop)
        class Controller:
            def update(self, o):
                arm = o.arm.q.copy()
                if o.step == 2:
                    if fault == "callback":
                        raise ValueError("policy error")
                    if fault == "rejected":
                        arm[0] += 2.
                return rh.Action(arm, o.hand.q)
        with pytest.raises((ValueError, rh.HarnessError, TimeoutError)) as err:
            ep.run_controller(Controller(), max_steps=5)
        p = err.value.progress
        assert ep.last_control_error is p
        assert p.steps == p.observation.step == 2
        assert [a.step for a in p.history] == [1, 2]
        assert p.outcome == dict(callback="not_sent", rejected="rejected", lost="unknown")[fault]
        assert bool(p.action_id) == (fault != "callback")
        assert len(rig.srv.control.entries) == (3 if fault == "lost" else 2)
        assert len(rig.sim.actions) <= (3 if fault == "lost" else 2)
        assert not rig.srv.control.lease
