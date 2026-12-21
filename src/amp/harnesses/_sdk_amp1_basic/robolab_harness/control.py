"""Lockstep SDK. Controller code and mutable program state stay inside this kernel."""

import http.client
import io
from contextvars import ContextVar

_old_windows = ContextVar("old_windows", default=())
_access = ContextVar("feedback_access",default=None)
import json
import time
import urllib.error
import urllib.request
import uuid
from dataclasses import dataclass
from types import MappingProxyType
from urllib.parse import urlencode

import numpy as np
from PIL import Image

from . import client, mobile
from .client import HarnessError


@dataclass(frozen=True)
class Action:
    arm_target: object
    hand_target: object


@dataclass(frozen=True)
class Stop:
    reason: str = "controller stopped"


@dataclass(frozen=True)
class Hold:
    """Spend one explicit control step without consuming the reference point."""

    action: Action


class Record:
    __slots__ = ("_items",)

    def __init__(self, **kw):
        object.__setattr__(self, "_items", MappingProxyType(kw))

    def __setattr__(self, *_):
        raise AttributeError("immutable snapshot")

    def __getattr__(self, k):
        try:
            value = self._items[k]
            log = _access.get()
            if log is not None and k in {"arm","hand","joint_velocity","tcp","cameras","force","force_tcp",
                    "contact_pos","in_contact","loaded","depth","tacmap","pose","count","mean","peak","valid",
                    "force_valid","force_tcp_valid","contact_pos_valid","in_contact_valid","loaded_valid",
                    "taxel_status","taxel_status_valid","depth_valid","tacmap_valid","pose_valid","sample_steps","step","seq","sim_time","q","cmd"}:
                if k == "depth":
                    k = "camera_depth" if "rgb" in self._items else "tactile_depth"
                elif k in ("mean", "peak"):
                    # Generic time-series tools can also return a mean.
                    if "force_tcp" not in self._items:
                        return value
                    k = "tactile_" + k
                log.add(("past_" if id(self) in _old_windows.get() else "") + k)
            return value
        except KeyError:
            raise AttributeError(k) from None


def frozen(a):
    if a.dtype.hasobject:
        raise ValueError("unsafe snapshot")
    return np.frombuffer(a.tobytes(), dtype=a.dtype).reshape(a.shape)


def observe(ep, fields, seq):
    if seq is None:
        seq = ep._get("api/control/status")["seq"]
    path = "api/control/snapshot?" + urlencode(dict(seq=seq, fields=",".join(fields)))
    started = time.monotonic()
    raw, _ = ep._get(path, binary=True)
    ep._snapshot_roundtrip = time.monotonic()-started
    with np.load(io.BytesIO(raw), allow_pickle=False) as z:
        meta = json.loads(str(z["meta"]))
        arrays = {k: frozen(z[k]) for k in z.files if k != "meta"}
    if meta["seq"] != seq:
        raise RuntimeError("stale snapshot")
    cameras = {}
    for name, cal in meta.pop("cameras", {}).items():
        image = Image.open(io.BytesIO(arrays.pop(name + "_image").tobytes()))
        cameras[name] = Record(
            rgb=frozen(np.asarray(image.convert("RGB"))),
            depth=arrays.pop(name + "_depth"),
            calibration=Record(
                **{
                    k: frozen(np.asarray(v)) if isinstance(v, list) else v
                    for k, v in cal.items()
                }
            ),
        )
    ep._control_session = meta["session"]
    return snapshot_record(meta, arrays, cameras)


def snapshot_record(meta, arrays, cameras):
    """Same units, frames and immutable channel layout for live and archived input."""
    if "target_lower" in arrays:
        for k in ("target_lower", "target_upper"):
            meta[k] = arrays.pop(k)
    arm_size = len(arrays["q"])
    cmd = arrays.pop("command")
    for name in ("fingers", "map_fingers", "missing_cameras"):
        meta[name] = tuple(meta.get(name, ()))
    meta.update(quaternion="wxyz", angle_unit="rad", position_unit="m",
                force_unit="N", depth_unit="mm", force_frame="elastomer",
                pose_frame="robot_root", contact_pos_frame="elastomer",
                time_direction="oldest_to_newest", joint_velocity_unit="rad/s",
                tcp_velocity_units="m/s,rad/s",
                velocity_source="adjacent_frames" if "joint_velocity" in arrays else None)
    return Record(
        **meta,
        joint_velocity=arrays.pop("joint_velocity", None),
        tcp_velocity=arrays.pop("tcp_velocity", None),
        arm=Record(q=arrays.pop("q"), command=cmd[:arm_size] if cmd.size else None),
        hand=Record(q=arrays.pop("hand"), command=cmd[arm_size:] if cmd.size else None),
        cameras=MappingProxyType(cameras),
        tcp=arrays.pop("tcp"),
        tactile=sensor_record(meta, arrays),
    )


def acquire(ep, seq):
    if not ep.info.get("action_receipts"):
        raise RuntimeError("C1 requires an action recovery relay")
    if getattr(ep, "_control_lease", None):
        raise RuntimeError("recursive control")
    if not getattr(ep, "_control_session", None):
        raise RuntimeError("observe the current session before submitting")
    ep._control_lease = ep._post(
        "api/control/open", dict(seq=seq, session=ep._control_session)
    )["lease"]


def release(ep):
    try:
        return ep.stop_controller()
    finally:
        ep._control_lease = None


def advance(ep, action, seq, fields, *, callback_s=None, feedback=None):
    if getattr(ep, "_inside_update", False):
        raise RuntimeError("recursive control")
    aid = uuid.uuid4().hex
    b = dict(
        seq=seq,
        lease=ep._control_lease,
        arm_target=np.asarray(action.arm_target).tolist(),
        hand_target=np.asarray(action.hand_target).tolist(),
    )
    if feedback is not None:
        b["feedback"] = feedback
    if callback_s is not None:
        b["callback_s"] = callback_s
        b["read_fields"] = sorted(getattr(ep, "_reads", ()))
        b["snapshot_roundtrip_s"] = getattr(ep, "_snapshot_roundtrip", None)
    ep._control_last_id = aid
    reply = ep._post("api/control/step", b, action_id=aid)
    if reply.get("id") != aid:
        raise RuntimeError("invalid acceptance receipt")
    deadline = time.monotonic() + 300
    while time.monotonic() < deadline:
        status = ep._get("api/control/status?wait=1&id=" + aid, timeout=5)
        a = status["action"]
        if status["fault"] or a.get("state") not in (
            "accepted",
            "dispatched",
            "observed",
            "terminal",
        ):
            raise RuntimeError(
                f"control interrupted {aid}: {status['fault'] or a.get('state')}"
            )
        if a["state"] in ("observed", "terminal"):
            obs = observe(ep, fields, a["confirmed_seq"])
            if (
                obs.step != a["step"] + 1
                or obs.session != status["session"]
                or a["seq"] != seq
            ):
                raise RuntimeError("mismatched action confirmation")
            for key in ("requested", "sent", "warnings", "samples"):
                if key in a:
                    a[key] = tuple(a[key])
            return Record(
                observation=obs,
                receipt=Record(**a),
                terminal=obs.terminal,
                reason="terminal" if obs.terminal else "observed",
                sent=frozen(np.asarray(a["sent"])),
            )
        time.sleep(0.001)
    raise TimeoutError("unconfirmed action " + aid)


def once(ep, action, seq, fields):
    acquire(ep, seq)
    try:
        return advance(ep, action, seq, fields)
    finally:
        release(ep)


class Episode(mobile.Episode):
    """Opt-in extension. Keep the standard SDK unchanged for all other clients."""

    def _request(self, method, path, body=None, *, action_id=None, **kw):
        if getattr(self, "_preview_only", False):
            raise RuntimeError("preview cannot call a live episode")
        if method != "POST" or path not in ("api/control/open", "api/control/step"):
            return super()._request(method, path, body, **kw)
        aid = action_id or uuid.uuid4().hex
        data = json.dumps(body, allow_nan=False).encode()
        req = urllib.request.Request(
            self.base_url + path,
            data=data,
            headers={"Content-Type": "application/json", "X-AMP-Action-ID": aid},
        )
        for attempt in range(2):
            start = time.monotonic()
            try:
                with client._OPENER.open(req, timeout=35) as r:
                    raw = r.read()
                    client._trace_request(method, path, r.status, start, len(raw))
                    return json.loads(raw)
            except urllib.error.HTTPError as e:
                raw = e.read()
                client._trace_request(method, path, e.code, start, len(raw))
                try:
                    failure = json.loads(raw)
                except ValueError:
                    failure = {}
                raise HarnessError(
                    failure.get("message", "control rejected"), e.code, path, failure
                ) from None
            except (OSError, http.client.HTTPException, json.JSONDecodeError):
                if attempt:
                    raise RuntimeError("control receipt unknown " + aid) from None

    def sensor_page(self, first=None, count=1, *, seconds=None, fields=("joints","tactile_force")):
        """Read up to 16 recorded steps, oldest first. Defaults to the current step.
        With only count, return the latest count rows (fewer near reset).
        first or seconds selects an exact start step by index or age.
        Rows have flat fields and row.observation in live layout (no RGB-D). Choose joints, tactile_force, tacmap or depth.
        Use o.history inside update(o) instead of making another request.
        """
        from .w01 import page
        return page(self,first,count,seconds,fields)

    def control_observe(self, fields=("joints", "tactile_force"), *, expected_seq=None):
        """Newton maps include taxel_status. 0 means clear, 1 resolved, 255 outside.
        Other flags mark unresolved data. The depth/tacmap validity flag then
        marks the entire pad invalid. Geometric contact and load are separate.
        """
        return observe(self, fields, expected_seq)

    def control_step(self, action, *, expected_seq, fields=("joints", "tactile_force")):
        return once(self, action, expected_seq, fields)

    def preview_controller(self, controller, rows=None, *, plan=None, window=8):
        """Test update(o) on a copy without dispatch. Default: one current observation.
        Pass consecutive sensor_page rows or saved control_observe snapshots (up to
        a page). Only saved live snapshots include cameras. Start with a fresh
        controller for a historical sequence. In a short isolated Linux worker,
        use only the supplied inputs, no live requests, files or background work.
        Each result has input_step, proposed, reference, reference_delta, hold,
        within_limits and stop_reason. Targets are arm then hand, radians.
        Later inputs and bounds are recorded, never predicted. This is neither
        motion validation nor a simulation of the consequences of the proposal.
        """
        if getattr(self, "_control_lease", None) or getattr(self, "_inside_update", False):
            raise RuntimeError("preview requires idle control")
        from .control_preview import preview
        return preview(self, controller, rows, plan, window)

    last_control_error = None  # Last loop failure in this kernel, cleared at loop entry.

    def run_controller(
        self, controller, *, max_steps, fields=("joints", "tactile_force"),
        plan=None, window=8,
    ):
        """Call update(o) once per step. A plan supplies o.reference (Action).
        o.history contains prior sensor windows from this call only, oldest first.
        result.history holds confirmed steps. seq aliases input_seq.
        input_step and input_seq precede motion, step and confirmed_seq follow it.
        sent, measured, tracking_error (measured minus sent), reference,
        reference_delta (sent minus reference) are arm then hand, radians.
        Without a plan, reference and reference_delta are None.
        Reuse a Feedback object for a persistent cursor and history across calls.
        """
        if isinstance(controller, Feedback):
            if plan is not None or window != 8:
                raise ValueError("configure plan and window on the segment")
            return self.run_feedback(controller, max_steps=max_steps, fields=fields)
        if type(window) is not int or not 1 <= window <= 16:
            raise ValueError("window must be in 1..16")
        return self._loop(controller, max_steps, fields, plan=plan, window=window)

    def run_feedback(self, segment, *, max_steps, fields=("joints", "tactile_force")):
        """Run or resume a Feedback segment at its confirmed cursor."""
        if not isinstance(segment, Feedback):
            raise TypeError("expected Feedback")
        fields = tuple(fields)

        return self._loop(segment, max_steps, fields, feedback=True)

    def _loop(self, controller, max_steps, fields, feedback=False, plan=None, window=8):
        self.last_control_error = None
        if type(max_steps) is not int or max_steps < 1:
            raise ValueError("max_steps must be a positive integer")
        if getattr(self, "_control_lease", None):
            raise RuntimeError("recursive control")
        fields = tuple(fields)
        obs = observe(self, fields, None)
        if not feedback and (plan is not None or (
                getattr(obs, "history_page", 0) and hasattr(obs, "target_lower"))):
            controller = Feedback(plan, _SingleInput(controller), window=window)
            feedback = True
        if max_steps > obs.budget:
            raise ValueError("request exceeds episode horizon")
        if feedback:
            controller._check(obs)
        history = []
        calls = 0
        reason = "terminal" if obs.terminal else "max_steps"
        if feedback and controller.complete and not obs.terminal:
            reason = "complete"
        elif not obs.terminal and obs.remaining > 0:
            phase = "open"
            self._control_last_id = None
            try:
                acquire(self, obs.seq)
                try:
                    for _ in range(max_steps):
                        phase = "callback"
                        self._control_last_id = None
                        start = time.monotonic()
                        calls += 1
                        self._inside_update = True
                        try:
                            note = None
                            if feedback:
                                action, note = controller._propose(obs)
                                self._reads = controller.reads
                            else:
                                self._reads = set()
                                token = _access.set(self._reads)
                                try:
                                    action = controller.update(obs)
                                finally:
                                    _access.reset(token)
                        finally:
                            self._inside_update = False
                        elapsed = time.monotonic() - start
                        if isinstance(action, Stop):
                            reason = action.reason
                            break
                        if not isinstance(action, Action):
                            raise TypeError("update must return Action or Stop")
                        start = time.monotonic()
                        if feedback:
                            controller._awaiting = True
                        phase = "submit"
                        result = advance(
                            self, action, obs.seq, fields, callback_s=elapsed, feedback=note
                        )
                        if feedback:
                            controller._confirm(obs, result.observation, note)
                        input_step = obs.step
                        obs = result.observation
                        measured = frozen(np.r_[obs.arm.q, obs.hand.q])
                        ref = None if not note or note["reference"] is None else frozen(np.asarray(note["reference"]))
                        history.append(
                            Record(
                                id=result.receipt.id,
                                input_step=input_step, step=obs.step,
                                reference=ref, hold=bool(note and note["hold"]),
                                sent=result.sent, measured=measured,
                                tracking_error=frozen(measured-result.sent),
                                reference_delta=None if ref is None else frozen(result.sent-ref),
                                seq=result.receipt.seq,
                                input_seq=result.receipt.seq, confirmed_seq=obs.seq,
                                callback_s=elapsed,
                                roundtrip_s=time.monotonic() - start,
                            )
                        )
                        phase = "confirmed"
                        if obs.terminal:
                            reason = "terminal"
                            break
                        if feedback and controller.complete:
                            reason = "complete"
                            break
                finally:
                    status = release(self)
                if status.get("pending") or status.get("fault") or status["seq"] != obs.seq:
                    raise RuntimeError("unsettled controller; inspect action status")
            except Exception as exc:
                # A lost receipt is not a rejection. Preserve the original exception
                # type and only the prefix with complete observation confirmations.
                aid = self._control_last_id
                state = "not_sent"
                if phase == "confirmed":
                    state = "confirmed"
                elif phase == "submit" and aid:
                    if (isinstance(exc, HarnessError) and exc.status == 422
                            and exc.path == "api/control/step"
                            and (exc.reply or {}).get("retryable") is False):
                        state = "rejected"
                    else:
                        state = "unknown"
                exc.progress = Record(history=tuple(history), steps=len(history),
                                      observation=obs, phase=phase, action_id=aid,
                                      outcome=state, callbacks=calls)
                self.last_control_error = exc.progress
                exc.add_note(f"Confirmed prefix: {len(history)} steps, last observation "
                             f"{obs.step}, phase={phase}, outcome={state}. "
                             "See ep.last_control_error. Reobserve before replanning. Never replay an uncertain action.")
                raise
        return Record(
            observation=obs,
            steps=len(history),
            remaining=obs.remaining,
            pending_id=obs.pending,
            terminal=obs.terminal,
            reason=reason,
            callbacks=calls,
            history=tuple(history),
        )

    def execute_feedback(
        self,
        plan,
        controller,
        *,
        max_steps,
        start=0,
        fields=("joints", "tactile_force"),
    ):
        """Compatibility wrapper for update(obs, reference)."""
        if isinstance(plan, dict):
            status = self._get("api/control/status")
            if not plan.get("ok") or plan.get("dt") != status["control_dt"]:
                raise ValueError("preview must match control clock")
            plan = np.column_stack((plan["q"], plan["hand"][status["hand_name"]]))
        rows = np.asarray(plan)
        if (
            rows.ndim != 2
            or rows.shape[1] < 2
            or not len(rows)
            or rows.dtype.kind not in "ifu"
            or not np.isfinite(rows).all()
            or type(start) is not int
            or not 0 <= start < len(rows)
        ):
            raise ValueError("expected finite joint references and a valid index")
        rows = frozen(rows)

        class Playback:
            cursor = start

            def update(inner, obs):
                if inner.cursor == len(rows):
                    return Stop("complete")
                u = rows[inner.cursor]
                n = len(obs.arm.q)
                if len(u) != n + len(obs.hand.q):
                    raise ValueError("plan must match robot")
                result = controller.update(obs, Action(u[:n], u[n:]))
                if isinstance(result, Hold):
                    if not isinstance(result.action, Action):
                        raise TypeError("Hold requires an explicit Action")
                    return result.action
                if isinstance(result, Action):
                    inner.cursor += 1
                return result

        playback = Playback()
        r = self.run_controller(playback, max_steps=max_steps, fields=fields)
        return Record(
            result=r,
            next_index=playback.cursor,
            complete=playback.cursor == len(rows),
            reason="complete"
            if playback.cursor == len(rows) and not r.terminal
            else r.reason,
        )

    def stop_controller(self):
        return self._post(
            "api/control/stop",
            {"lease": getattr(self, "_control_lease", None)},
            timeout=5,
            retries=1,
        )


def attach(ep):
    if type(ep) is mobile.Episode:
        ep.__class__ = Episode
    if not isinstance(ep, Episode):
        raise TypeError("expected the AMP1 right-hand SDK")
    return ep


def sensor_record(meta, arrays):
    """Share raw arrays and one mask-aware reduction across live and stored frames."""
    ticks = arrays["sample_steps"]
    n = meta["samples_per_control"]
    end = meta["step"] * n
    if not np.array_equal(ticks, np.arange(max(0, end-n)+1, end+1)):
        raise ValueError("misaligned sample clock")
    arrays["t_rel_s"] = frozen((ticks.astype(float) - end) * meta["sample_dt_s"])
    if "force_tcp" not in arrays:
        return Record(**arrays)
    return Record(**arrays, **_statistics(arrays["force_tcp"], arrays["force_tcp_valid"],
                                        arrays["sample_steps"], meta["step"],
                                        meta["samples_per_control"], len(meta["fingers"])))


def force_window(o):
    """Only observations from this step. Missing fingers are never interpreted as zero force."""
    t = o.tactile
    x = t.force_tcp
    samples = getattr(o, "samples_per_control", 10)
    pads = len(getattr(o, "fingers", range(5)))
    stats = _statistics(x, t.force_tcp_valid, t.sample_steps, o.step, samples, pads)
    return Record(step=o.step, seq=o.seq, sample_steps=frozen(t.sample_steps),
                  force_tcp=frozen(x), force_tcp_valid=frozen(t.force_tcp_valid), **stats)


def _statistics(x, mask, steps, step, samples, pads):
    n = len(x)
    if (
        n != (samples if step else 0)
        or x.shape != (n, pads, 3)
        or mask.shape != (n, pads)
        or not np.array_equal(
            steps, np.arange(step * samples - n + 1, step * samples + 1)
        )
    ):
        raise ValueError("misaligned force window")
    valid = mask.astype(bool) & np.isfinite(x).all(axis=-1)
    count = valid.sum(axis=0)
    selected = np.where(valid[..., None], x.astype(float), 0.0)
    avg = selected.sum(axis=0) / np.maximum(count[:, None], 1)
    peak = np.linalg.norm(selected, axis=-1).max(axis=0, initial=0)
    avg[count == 0] = np.nan
    peak[count == 0] = np.nan
    return dict(valid=frozen(valid), count=frozen(count), mean=frozen(avg), peak=frozen(peak))


def observation_window(o, joints=False):
    # Explicit fields only. RGBD remains in the live observation.
    data = dict(step=o.step, seq=o.seq, sim_time=o.sim_time, fingers=o.fingers,
                map_fingers=o.map_fingers, sample_dt_s=o.sample_dt_s,
                samples_per_control=o.samples_per_control, **o.tactile._items)
    if joints:
        data.update(arm=o.arm, hand=o.hand)
    return Record(**data)


class _SingleInput:
    """Adapt the single-observation callback to the one segment executor."""
    def __init__(self, controller):
        self.controller = controller

    def update(self, o, ref, current, past):
        return self.controller.update(Record(**o._items, reference=ref, history=past))


class Feedback:
    """Optional persistent segment. update(o, ref, current, past) returns Action,
    Hold(Action(...)) or Stop(reason). plan=None allows a policy without reference.
    Pass inherit=previous at the same confirmed observation to retain history.
    joints=True also saves measured joints and commands. Never retry an uncertain action.
    """

    def __init__(self, plan, controller, *, window=8, inherit=None, joints=False):
        if type(window) is not int or not 1 <= window <= 16:
            raise ValueError("window must be in 1..16")
        if plan is not None:
            self._prepare(plan)
        else:
            self._rows = None
        self._controller = controller
        self._limit = window
        self._joints = joints
        self._index = 0
        self._past = ()
        self._binding = None
        self._id = uuid.uuid4().hex
        self._awaiting = False
        if inherit is not None:
            if not isinstance(inherit, Feedback) or inherit._awaiting or inherit._binding is None:
                raise ValueError("need a settled segment")
            self._binding = inherit._binding
            self._past = inherit.past[-window:]

    def reference(self, count=None):
        """Remaining planned rows, including current. No future observations."""
        if self._rows is None:
            return None
        if count is not None and (type(count) is not int or count < 0):
            raise ValueError("expected nonnegative count")
        return self._rows[self.index:None if count is None else self.index+count]

    def clear_history(self):
        if self._awaiting:
            raise RuntimeError("unsettled segment")
        self._past = ()

    def _prepare(self, plan):
        rows = np.asarray(plan)
        if (
            rows.ndim != 2
            or rows.shape[1] < 2
            or not len(rows)
            or rows.dtype.kind not in "ifu"
            or not np.isfinite(rows).all()
            or (np.abs(rows.astype(float)) > 1e6).any()
        ):
            raise ValueError("expected finite rows of joint targets")
        self._rows = frozen(rows.astype(float))

    @property
    def index(self):
        return self._index

    @property
    def complete(self):
        return self._rows is not None and self.index == len(self._rows)

    @property
    def past(self):
        return self._past

    def _check(self, o):
        if self._rows is not None and (self._rows.shape[1] != len(o.arm.q)+len(o.hand.q)
                or len(self._rows) > o.budget):
            raise ValueError("plan must match the robot and horizon")
        if not hasattr(o, "target_lower"):
            raise RuntimeError("C2 disabled")
        if self._awaiting:
            raise RuntimeError("feedback action unconfirmed; do not resend")
        if self._binding is not None and self._binding != (o.session, o.seq, o.step):
            raise RuntimeError("stale feedback segment")

    def _propose(self, o):
        self._check(o)
        self._binding = (o.session, o.seq, o.step)
        u = None if self._rows is None else self._rows[self.index]
        current = self._current = observation_window(o, self._joints)
        n = len(o.arm.q)
        ref = None if u is None else Action(u[:n], u[n:])
        self.reads = set()
        old = {id(item) for w in self.past for item in (w, w._items.get("arm"), w._items.get("hand"))}
        history_token = _old_windows.set(old)
        token = _access.set(self.reads)
        try:
            answer = self._controller.update(o, ref, current, self.past)
        finally:
            _access.reset(token)
            _old_windows.reset(history_token)
        hold = isinstance(answer, Hold)
        if hold and not isinstance(answer.action, Action):
            raise TypeError("Hold requires Action")
        return (answer.action if hold else answer), {
            "segment": self._id,
            "index": self.index,
            "hold": hold,
            "reference": None if u is None else u.tolist(),
        }

    def _confirm(self, o, nxt, note):
        if nxt.session != o.session or nxt.step != o.step + 1 or nxt.seq <= o.seq:
            raise RuntimeError("feedback confirmation mismatch")
        self._past = (*self._past, self._current)[-self._limit :]
        self._index += int(not note["hold"])
        self._binding = (nxt.session, nxt.seq, nxt.step)
        self._awaiting = False
