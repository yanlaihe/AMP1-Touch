"""C1 lockstep control. State changes serialized by Server.cond, never by a client thread."""

from __future__ import annotations

import io
import json
import os
import time
import uuid

import numpy as np

from amp.contracts.feedback import binding
from amp.robot_server.api import Reply, binary, ok
from amp.robot_server.config import SPEED_SCALE
from amp.robot_server.errors import SessionConflict
from amp.robot_server.executor import TRACK_ABORT_STEPS

PREFIX = "api/control/"
FIELDS = {"joints", "tactile_force", "tacmap", "depth", "rgbd"}
FINGERS = ("thumb", "index", "middle", "ring", "pinky")


class Control:
    def __init__(self, srv):
        self.srv = srv
        self.config = binding()
        self.samples, self.dt, self.budget = self.config.samples, 1/self.config.control_hz, self.config.horizon
        self.hand, self.fingers, self.arm_size = "right_hand", FINGERS, 7
        self.enabled = os.getenv("AMP_C1") == "1"
        self.feedback = self.enabled and os.getenv("AMP_C2") == "1"
        self.reset()

    def reset(self):
        self.active = self.terminal = self.wait_grade = False
        self.lease = self.pending = self.fault = self.actual = None
        self.cell = self.closed_cell = self.over = 0
        self.entries = {}
        self.generation = 0
        self.last_q = self.velocity = None
        self.last_tcp = self.tcp_velocity = None
        self.uncertain = False
        self.last_seq = self.last_step = -1
        self.archive = None
        if os.getenv("AMP_CV11") == "1":
            from .sensor_history import History
            self.archive = History(self.config)
        self.legacy = 0
        self.ready_at = None
        self.until = self.deadline = self.dispatch_deadline = 0.0

    @property
    def busy(self):
        return self.lease is not None or self.pending is not None

    def negotiate(self, body):
        s = self.srv
        if self.enabled and os.getenv("AMP_CV1") == "1" and body.get("c1")==1:
            spec = s.embodiment.spec
            if len(spec.arms)!=1 or len(spec.end_effectors)!=1:
                raise ValueError("no adapter for this robot layout")
            self.budget = s.episode.max_steps
            self.dt = s.episode.control_dt
            self.arm_size = len(spec.arms[0].q_min)
            self.hand = spec.end_effectors[0].name
            pads = [p for p in spec.tactile if p.end_effector == self.hand]
            if not pads or len({p.samples_per_step for p in pads}) != 1:
                raise ValueError("expected synchronous pads")
            self.samples = pads[0].samples_per_step
            self.fingers = tuple(p.name.split(".")[-1] for p in pads)
            if any(abs(p.sample_hz*self.dt-self.samples)>1e-6 for p in pads):
                raise ValueError("sensor and control clocks disagree")
            if self.samples < 1 or self.dt <= 0 or self.budget < 1:
                raise ValueError("invalid control config")
        self.active = bool(
            self.enabled
            and body.get("c1") == 1
            and s.settings.tactile
            and s.embodiment.name == self.config.robot
            and s.link.grades()
            and s.episode.control_dt == self.dt
            and s.episode.max_steps == self.budget
        )

    def event(self, action, state, **extra):
        action.update(state=state, **extra)
        self.srv.trace(
            "server.control",
            {
                **action,
                "time": time.monotonic(),
                "session": self.srv.executor.action_session,
            },
        )
        self.srv.cond.notify_all()

    def revoke(self, reason):
        self.lease = None
        if self.pending and self.pending["state"] == "accepted":
            self.event(self.pending, "cancelled_before_dispatch", reason=reason)
            self.pending = None
        if not self.pending and self.actual is not None:
            self.srv.executor._rebase_to_observed()
        self.srv.cond.notify_all()

    def fail(self, reason):
        self.fault = reason
        self.revoke(reason)
        if self.pending:
            self.uncertain = True
            self.event(self.pending, "uncertain", reason=reason)
            self.pending = None
        self.srv.cond.notify_all()

    def end(self):
        if self.active:
            if self.pending:
                self.fail("terminal_no_obs")
            self.revoke("end")
            self.terminal = True

    def expire(self):
        now = time.monotonic()
        if self.lease and self.until and time.time() >= self.until:
            self.revoke("official deadline")
        if self.pending and self.pending["state"] == "dispatched":
            if now >= self.dispatch_deadline:
                self.fail("missing_confirmation")
        elif self.lease and now >= self.deadline:
            self.revoke("expired")

    def watch(self):
        s = self.srv
        with s.cond:
            while not s.stopping.is_set():
                self.expire()
                s.cond.wait(0.05 if self.busy else 1.0)

    def open(self, b, cell, until):
        s = self.srv
        ep, ex = s.episode, s.executor
        self.expire()
        if b.get("session") != ex.action_session:
            raise ValueError("stale snapshot session")
        if (
            self.busy
            or self.fault
            or self.terminal
            or self.legacy
            or ex.chunk is not None
            or s.planning.executing()
            or ex.stale
            or ep.mode != "awaiting_plan"
            or ep.abort
            or ep.publishing
            or cell <= self.closed_cell
            or ep.step >= self.budget
            or self.last_seq != b.get("seq")
        ):
            raise ValueError(self.fault or "busy, stale, closed cell or out of budget")
        if until and time.time() >= until:
            raise ValueError("official deadline")
        self.until = until
        self.generation += 1
        self.cell = cell
        self.lease = uuid.uuid4().hex
        self.deadline = time.monotonic() + float(os.getenv("AMP_C1_WATCHDOG_S", "30"))
        s.cond.notify_all()
        return dict(lease=self.lease, seq=self.last_seq)

    def target_box(self):
        s = self.srv
        ex = s.executor
        arm = s.embodiment.spec.arms[0]
        hand = s.embodiment.spec.end_effectors[0].hand
        lo = np.r_[arm.q_min, hand.soft_lower]
        hi = np.r_[arm.q_max, hand.soft_upper]
        previous = self.actual
        if previous is None:
            previous = np.r_[s.obs.obs.q, s.obs.obs.hands[self.hand]]
        # Match validate_control's arm speed scale. The hand has its own limit.
        delta = np.r_[np.asarray(arm.qd_max) * SPEED_SCALE, hand.vel_limit] * self.dt
        low, high = previous - delta, previous + delta
        # Keep velocity boundaries inside preflight after subtraction/division.
        for bound in (low, high):
            bound[:self.arm_size] = np.nextafter(bound[:self.arm_size], previous[:self.arm_size])
        lo, hi = np.maximum(lo, low), np.minimum(hi, high)
        if ex.tracker.step_clamp is not None:
            lo[:self.arm_size] = np.maximum(lo[:self.arm_size], s.obs.obs.q - ex.tracker.step_clamp)
            hi[:self.arm_size] = np.minimum(hi[:self.arm_size], s.obs.obs.q + ex.tracker.step_clamp)
        return lo, hi

    def validate(self, b):
        arm = self.srv.embodiment.spec.arms[0]
        hand = self.srv.embodiment.spec.end_effectors[0].hand
        q, h = (np.asarray(b.get(k)) for k in ("arm_target", "hand_target"))
        if (
            q.shape != (self.arm_size,)
            or h.shape != (len(hand.soft_lower),)
            or any(x.dtype.kind not in "ifu" for x in (q, h))
        ):
            raise ValueError("expected numeric arm and hand targets in radians")
        u = np.r_[q, h].astype(float)
        lo, hi = self.target_box()
        bad = np.flatnonzero(~np.isfinite(u) | (u < lo - 1e-7) | (u > hi + 1e-7))
        if len(bad):
            i = bad[0]
            raise ValueError(
                f"{(arm.joints + hand.joints)[i]}={u[i]} outside [{lo[i]}, {hi[i]}]"
            )
        return u

    def submit(self, b, cell, aid, warnings, request_s=None):
        s = self.srv
        if (
            not self.lease
            or self.lease != b.get("lease")
            or self.cell != cell
            or self.last_seq != b.get("seq")
            or self.pending
            or self.terminal
            or self.fault
            or s.episode.step >= self.budget
            or s.executor.stale
            or cell <= self.closed_cell
            or s.episode.abort
            or s.episode.publishing
            or s.executor.chunk
        ):
            raise ValueError("stale, occupied, revoked or exhausted")
        u = self.validate(b)
        self.expire()
        if not self.lease or self.lease != b.get("lease") or self.last_seq != b["seq"]:
            raise ValueError("control expired during validation")
        callback = b.get("callback_s")
        if callback is not None and (
            type(callback) not in (float, int) or not 0 <= callback <= self.config.wall_s
        ):
            raise ValueError("invalid callback duration")
        fields = b.get("read_fields", [])
        rtt = b.get("snapshot_roundtrip_s")
        if not isinstance(fields,list) or len(fields)>64 or not all(
                isinstance(x,str) and x.isidentifier() and len(x)<=32 for x in fields):
            raise ValueError("invalid field log")
        if rtt is not None and (type(rtt) not in (float,int) or not 0<=rtt<=self.config.wall_s):
            raise ValueError("invalid snapshot time")
        extra = dict(read_fields_untrusted=fields, snapshot_roundtrip_s_untrusted=rtt,
                     ready_s=self.ready_at, request_s=request_s, accepted_s=time.monotonic())
        if "feedback" in b:
            note = b["feedback"]
            if (
                not self.feedback
                or not isinstance(note, dict)
                or set(note) != {"segment", "index", "hold", "reference"}
                or not isinstance(note["segment"], str)
                or len(note["segment"]) != 32
                or any(c not in "0123456789abcdef" for c in note["segment"])
                or type(note["index"]) is not int
                or not 0 <= note["index"] < self.budget
                or type(note["hold"]) is not bool
                or (note["reference"] is not None and (not isinstance(note["reference"], list)
                or len(note["reference"]) != len(u)
                or any(
                    type(x) not in (int, float) or not -1e6 <= x <= 1e6
                    for x in note["reference"]
                )))
            ):
                raise ValueError("invalid feedback metadata")
            extra["feedback_untrusted"] = note
        self.pending = self.entries[aid] = dict(
            **extra,
            id=aid,
            cell=cell,
            generation=self.generation,
            callback_s_untrusted=callback,
            seq=self.last_seq,
            step=self.last_step,
            requested=u.tolist(),
            warnings=warnings,
        )
        self.event(self.pending, "accepted")
        return {"id": aid, "state": "accepted"}

    def dispense(self, rid):
        self.expire()
        a = self.pending
        if not a or a["state"] != "accepted":
            return None
        s = self.srv
        ex = s.executor
        u = np.asarray(a["requested"], np.float32).astype(float)
        ex.executes += 1
        ex.stale = True
        ex.last_action = u.copy()
        ex._last_sent = u[:self.arm_size].copy()
        ex.hand_cmd[self.hand] = u[self.arm_size:].copy()
        self.dispatch_deadline = time.monotonic() + 300
        self.event(a, "dispatched", sent=u.tolist(), dispatched_s=time.monotonic())
        return {"request_id": rid, "action": a["sent"], "c1_id": a["id"]}

    def validate_frame(self, obs, header):
        """Reject stale, foreign and incomplete frames before observer state changes."""
        if not self.active:
            return True
        s = self.srv
        n = obs.step
        expected = np.arange(self.samples * (n-1)+1, self.samples * n + 1) if n else np.empty(0, int)
        a = self.pending
        if (
            self.terminal
            or self.fault
            or obs.episode != s.episode.episode
            or (n == self.budget and not header.get("c1_terminal"))
            or n != self.last_step + 1
            or n > self.budget
            or not np.isfinite(obs.sim_time)
            or obs.control_dt != self.dt
            or obs.max_steps != self.budget
            or abs(obs.sim_time - self.dt * n) > 1e-6
            or header.get("env_error")
            or header.get("c1_id") != (a and a["id"])
            or (a and a["state"] != "dispatched")
        ):
            self.fail("invalid_transition")
            return
        if (
            not np.isfinite(obs.q).all()
            or not np.isfinite(obs.hands[self.hand]).all()
            or not np.isfinite(obs.ee_pos).all()
            or not np.isfinite(obs.ee_quat).all()
        ):
            self.fail("invalid_joint_state")
            return
        for finger in self.fingers:
            f = obs.tactile.get(self.hand+"." + finger)
            if (
                f is None
                or not np.array_equal(f.arrays.get("sample_steps"), expected)
                or not np.allclose(f.arrays["sample_dt_s"], (self.dt/self.samples))
                or not np.allclose(
                    f.arrays["t_rel_s"], (expected - self.samples * n) * (self.dt/self.samples), atol=1e-7
                )
                or (os.getenv("AMP_CV1")!="1" and any(
                    not np.all(f.valid[k])
                    for k in ("force", "force_tcp", "in_contact", "loaded")
                ))
                or any(
                    k not in f.arrays
                    or not np.isfinite(f.arrays[k]).all()
                    or len(f.arrays[k]) != len(expected)
                    for k in (
                        "force",
                        "force_tcp",
                        "in_contact",
                        "loaded",
                        "contact_pos",
                    )
                )
            ):
                self.fail("invalid_samples")
                return
        return True

    def ingest(self, obs, header):
        if not self.active:
            return
        s = self.srv
        self.ready_at = time.monotonic()
        a, n = self.pending, obs.step
        self.terminal = bool(header.get("c1_terminal"))
        self.wait_grade = bool(self.terminal and a and s.link.grades() and self.cell)
        q = np.r_[obs.q, obs.hands[self.hand]]
        tcp = s.obs.observed_tcp7()
        if self.last_q is not None:
            self.velocity = (q - self.last_q) / self.dt
            from scipy.spatial.transform import Rotation

            now, prev = Rotation.from_quat(
                np.roll(np.array([tcp[3:], self.last_tcp[3:]]), -1, axis=1)
            )
            self.tcp_velocity = np.r_[
                (tcp[:3] - self.last_tcp[:3]) / self.dt,
                (now * prev.inv()).as_rotvec() / self.dt,
            ]
        self.last_q, self.last_tcp = q, tcp
        self.last_seq, self.last_step = s.obs.frame_seq, n
        ex = s.executor
        self.actual = None if ex.last_action is None else ex.last_action.copy()
        if self.actual is not None and ex._last_sent is not None:
            self.actual[:self.arm_size] = ex._last_sent
        if a:
            self.actual = np.asarray(a["sent"])
            self.pending = None
            self.event(
                a,
                "terminal" if self.terminal else "observed",
                confirmed_seq=self.last_seq, confirmed_time_s=float(obs.sim_time),
                confirmed_step=n,
                samples=[self.samples * (n-1)+1, self.samples * n],
            )
            self.deadline = time.monotonic() + float(
                os.getenv("AMP_C1_WATCHDOG_S", "30")
            )
            tr = ex.tracking
            mm, rad, joint = ex._track_error(np.asarray(obs.q), self.actual[:self.arm_size])
            over = (tr.abort_mm > 0 and mm > tr.abort_mm) or (
                tr.abort_rad > 0 and rad > tr.abort_rad
            )
            self.over = self.over + 1 if over else 0
            if self.over >= TRACK_ABORT_STEPS:
                self.fail("tracking_error")
                # Operator-only evidence. Revocation must precede diagnostics.
                s.trace("server.tracking_abort", dict(
                    step=n, joint=int(joint), error_rad=float(rad), error_mm=float(mm),
                    limit_rad=tr.abort_rad, limit_mm=tr.abort_mm, consecutive=self.over,
                ))
            if self.terminal or not self.lease:
                self.revoke("settled")
        if self.archive is not None:
            self.archive.append(self,s.obs)
        s.cond.notify_all()

    def last_control_chunk(self):
        """Last confirmed lease if it owns the latest observation. Caller holds cond."""
        if not self.active or self.archive is None:
            return None
        if self.pending or self.lease or self.uncertain or self.fault:
            raise SessionConflict("last motion is not settled")
        entries = [a for a in self.entries.values() if "confirmed_seq" in a]
        if not entries or entries[-1]["confirmed_seq"] != self.last_seq:
            return None
        last = entries[-1]
        first = next(a for a in entries if a["generation"] == last["generation"])
        return dict(chunk_id=None,
                    frame_seq_range=[first["confirmed_seq"], last["confirmed_seq"]],
                    sim_time_range_s=[first["confirmed_time_s"], last["confirmed_time_s"]])

    def status(self):
        return dict(
            hand_name=self.hand, control_dt=self.dt,
            oldest=self.archive.rows[0][0] if self.archive is not None and self.archive.rows else None,
            history_page=self.config.history_page if self.archive is not None else 0,
            seq=self.last_seq,
            step=self.last_step,
            terminal=self.terminal,
            remaining=None
            if self.uncertain
            else self.budget - self.last_step - int(bool(self.pending)),
            fault=self.fault,
            session=self.srv.executor.action_session,
            pending=self.pending and self.pending["id"],
        )

    def snapshot(self, fields, seq):
        s = self.srv
        o = s.obs
        maps = tuple(k for k in self.fingers if "map." + k in fields)
        cams = tuple(
            k for k in self.config.cameras if "rgbd." + k in fields
        )
        fields = fields - {"map." + k for k in maps} - {"rgbd." + k for k in cams}
        if maps:
            fields |= {"depth", "tacmap"}
        if "rgbd" in fields:
            cams = self.config.cameras
        if seq != self.last_seq:
            raise SessionConflict("snapshot_expired")
        if (
            self.fault
            or self.pending
            or o.obs is None
            or s.executor.stale
            or self.last_seq != seq
            or o.frame_seq != seq
            or not fields <= FIELDS
        ):
            raise SessionConflict(
                self.fault or "snapshot unavailable or field not allowed"
            )
        data = dict(
            q=o.obs.q,
            hand=o.obs.hands[self.hand],
            tcp=o.observed_tcp7(),
            command=[] if self.actual is None else self.actual,
            sample_steps=o.tactile.latest[self.hand+"."+self.fingers[0]].arrays["sample_steps"],
        )
        pads = [o.tactile.latest[self.hand+"." + k] for k in self.fingers]
        if self.velocity is not None:
            data["joint_velocity"] = self.velocity
            data["tcp_velocity"] = self.tcp_velocity
        if self.feedback:
            data["target_lower"], data["target_upper"] = self.target_box()
        channels = ["pose"]
        if "tactile_force" in fields:
            channels += ["force", "force_tcp", "contact_pos", "in_contact", "loaded"]
        if fields & {"depth","tacmap"} and any("taxel_status" in pad.arrays for pad in pads):
            channels.append("taxel_status")
        for k in channels + sorted(fields & {"tacmap", "depth"}):
            selected = (
                [pads[self.fingers.index(name)] for name in maps]
                if maps and k in ("depth", "tacmap", "taxel_status")
                else pads
            )
            if any(k not in p.arrays for p in selected):
                if k not in ("tacmap", "depth"):
                    raise SessionConflict("required sensor unavailable")
                data[k + "_valid"] = np.zeros(len(selected), bool)
                continue
            data[k] = np.stack(
                [p.arrays[k] for p in selected],
                axis=0 if k in ("pose", "tacmap", "depth", "taxel_status") else 1,
            )
            data[k + "_valid"] = np.stack([p.valid[k] for p in selected], axis=-1)
        meta = self.status()
        meta.update(
            budget=s.episode.max_steps, samples_per_control=self.samples,
            sim_time=o.obs.sim_time,
            fingers=self.fingers,
            map_fingers=maps or self.fingers,
            command_valid=self.actual is not None,
            velocity_valid=self.velocity is not None,
            quaternion="wxyz",
            position_unit="m",
            angle_unit="rad",
            force_unit="N",
            depth_unit="mm",
            joint_velocity_unit="rad/s",
            tcp_velocity_units="m/s,rad/s",
            time_direction="oldest_to_newest",
            contact_pos_frame="elastomer",
            velocity_source="adjacent_frames" if self.velocity is not None else None,
            pose_frame="robot_root",
            force_frame="elastomer",
            sample_dt_s=(self.dt/self.samples),
        )
        if cams:
            meta["cameras"] = {}
            meta["missing_cameras"] = []
            for name in cams:
                fr = o.obs.cameras.get(name)
                if fr is None or fr.depth is None or o.cam_seq[name] != seq:
                    meta["missing_cameras"].append(name)
                    continue
                data[name + "_image"] = np.frombuffer(fr.image, np.uint8)
                data[name + "_depth"] = fr.depth
                meta["cameras"][name] = o.camera_json()[name]
        data["meta"] = json.dumps(meta)
        return data


def handle(srv, req):
    c = srv.control
    op = req.path.split("/")[-1]
    request_s = time.monotonic()
    if op == "step":
        try:
            with srv.cond:
                if not c.active or not c.lease or c.lease != req.body.get("lease"):
                    raise ValueError("invalid controller")
                target = c.validate(req.body)
                ctx = srv.executor.plan_context()
                previous = c.actual if c.actual is not None else c.last_q
            warnings = srv.planning.validate_control(target, previous, ctx)
        except (ValueError, SessionConflict) as e:
            return Reply(422, {"message": str(e), "retryable": False})
    with srv.cond:
        if not c.active:
            return Reply(403, {"message": "C1 capability unavailable"})
        c.expire()
        if op == "snapshot":
            fields = set(
                req.query.get("fields", ["joints,tactile_force"])[0].split(",")
            )
            if "first" in req.query:
                if c.archive is None:
                    raise SessionConflict("history disabled")
                try:
                    first, count = int(req.query["first"][0]), int(req.query["count"][0])
                except (KeyError,ValueError,IndexError):
                    return Reply(422,{"message":"invalid history page"})
                data = c.archive.page(c,fields,int(req.query["seq"][0]),first,count)
            else:
                data = c.snapshot(fields, int(req.query["seq"][0]))
            srv.trace(
                "server.snapshot",
                dict(
                    seq=c.last_seq,
                    step=c.last_step,
                    fields=sorted(fields),
                    # Audit the delivered range, never the caller's inferred use.
                    page={"first": first, "count": count} if "first" in req.query else None,
                    session=srv.executor.action_session,
                ),
            )
        elif op == "status":
            if req.query.get("preview") == ["1"]:
                srv.trace("server.preview_request", dict(step=c.last_step, seq=c.last_seq))
            aid = req.query.get("id", [None])[0]
            entry = c.entries.get(aid, {})
            if req.query.get("wait") == ["1"] and entry:
                srv.cond.wait_for(
                    lambda: entry["state"] not in ("accepted", "dispatched"), 0.12
                )
                if c.entries.get(aid) is not entry:
                    raise SessionConflict("session changed")
            return ok({**c.status(), "action": dict(entry)})
        elif op == "stop":
            if "close_cell" in req.body:
                cell = int(req.body["close_cell"])
                c.closed_cell = max(c.closed_cell, cell)
                if cell != c.cell:
                    return ok(c.status())
            elif c.lease and req.body.get("lease") != c.lease:
                return Reply(422, {"message": "stale controller"})
            c.revoke("stop")
            return ok(
                {
                    **c.status(),
                    "publishing": srv.episode.publishing is not None,
                    "revoked": not c.lease,
                }
            )
        else:
            try:
                cell = int(req.headers.get("x-amp-cell", "0"))
                if cell < 1:
                    raise ValueError("no active control cell")
                return ok(
                    c.open(req.body, cell, float(req.headers["x-amp-control-until"]))
                    if op == "open"
                    else c.submit(req.body, cell, req.control_id, warnings, request_s)
                )
            except (ValueError, SessionConflict) as e:
                return Reply(422, {"message": str(e), "retryable": False})
    stream = io.BytesIO()
    np.savez(stream, **data)
    return binary(stream.getvalue(), "application/octet-stream")
