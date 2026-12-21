"""Bounded window of public observations only. No access to recorder or simulator."""

import json
from collections import deque

import numpy as np

from amp.robot_server.errors import SessionConflict


class History:
    def __init__(self, config):
        self.rows = deque(maxlen=config.history_steps)
        self.page_limit = config.history_page
        self.session = None

    def append(self, control, o):
        session = control.srv.executor.action_session
        if session != self.session:
            self.rows.clear()
            self.session = session
        if self.rows and self.rows[-1][0] >= control.last_step:
            if self.rows[-1][0] == control.last_step:
                return
            raise SessionConflict("nonmonotonic history")
        pads = [o.tactile.latest[control.hand + "." + f] for f in control.fingers]
        obs = o.obs
        public = {
            "q": obs.q,
            "hand": obs.hands[control.hand],
            "tcp": o.observed_tcp7(),
            "command": [] if control.actual is None else control.actual,
            "sample_steps": pads[0].arrays["sample_steps"],
        }
        if control.feedback:
            public["target_lower"], public["target_upper"] = control.target_box()
        if control.velocity is not None:
            public.update(
                joint_velocity=control.velocity, tcp_velocity=control.tcp_velocity
            )
        for k in (
            "pose",
            "force",
            "force_tcp",
            "contact_pos",
            "in_contact",
            "loaded",
            "taxel_status",
            "depth",
            "tacmap",
        ):
            if not all(k in p.arrays for p in pads):
                continue
            public[k] = np.stack(
                [p.arrays[k] for p in pads],
                axis=0 if k in ("pose", "depth", "tacmap", "taxel_status") else 1,
            )
            public[k + "_valid"] = np.stack([p.valid[k] for p in pads], axis=-1)
        self.rows.append(
            (
                control.last_step,
                control.last_seq,
                obs.sim_time,
                control.terminal,
                {k: np.asarray(v).copy() for k, v in public.items()},
            )
        )

    def page(self, control, fields, seq, step, count):
        if (
            seq != control.last_seq
            or control.pending
            or control.fault
            or control.srv.executor.stale
            or self.session != control.srv.executor.action_session
        ):
            raise SessionConflict("history unavailable or stale")
        if (
            not fields <= {"joints", "tactile_force", "tacmap", "depth"}
            or not 1 <= count <= self.page_limit
        ):
            raise SessionConflict("invalid history request")
        if step < 0 or step + count - 1 > control.last_step:
            raise SessionConflict("out of range")
        rows = [r for r in self.rows if step <= r[0] < step + count]
        if [r[0] for r in rows] != list(range(step, step + count)):
            raise SessionConflict("expired or missing window")
        data = {}
        for j, (tick, epoch, ts, terminal, arrays) in enumerate(rows):
            for key, x in arrays.items():
                if key.removesuffix("_valid") == "taxel_status" and not fields & {"depth", "tacmap"}:
                    continue
                if (
                    key.removesuffix("_valid") in ("depth", "tacmap")
                    and key.removesuffix("_valid") not in fields
                ):
                    continue
                if (
                    key.removesuffix("_valid")
                    in ("force", "force_tcp", "loaded", "contact_pos", "in_contact")
                    and "tactile_force" not in fields
                ):
                    continue
                data[f"{j}/{key}"] = x
            data[f"{j}/meta"] = json.dumps(
                {
                    "seq": epoch,
                    "terminal": terminal,
                    "pending": None,
                    "fault": None,
                    "control_dt": control.dt,
                    "budget": control.srv.episode.max_steps,
                    "remaining": control.srv.episode.max_steps - tick,
                    "history_page": self.page_limit,
                    "hand_name": control.hand,
                    "step": tick,
                    "sim_time": ts,
                    "session": self.session,
                    "fingers": control.fingers,
                    "map_fingers": control.fingers,
                    "samples_per_control": control.samples,
                    "sample_dt_s": control.dt / control.samples,
                    "command_valid": bool(arrays["command"].size),
                    "velocity_valid": "joint_velocity" in arrays,
                    "oldest": self.rows[0][0],
                }
            )
        return data
