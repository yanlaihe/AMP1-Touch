"""In-memory, session-scoped action receipts. Never evict an ID within a session."""
from __future__ import annotations

import copy
import hashlib
import json
import re

from amp.robot_server.api import Reply, ok
from amp.robot_server.errors import SessionConflict

MAX_RECEIPTS = 10000
ID = re.compile(r"[a-f0-9]{32}")


def status(srv, req):
    """Read only: session identity, request receipt, and/or chunk progress."""
    with srv.cond:
        ex = srv.executor
        out = {"session": ex.action_session, "mode": srv.episode.mode}
        request_id = req.query.get("request_id", [None])[-1]
        if request_id is not None:
            if not ID.fullmatch(request_id):
                raise ValueError("invalid action request id")
            entry = ex.action_receipts.get(request_id)
            out.update(copy.deepcopy(entry) if entry else {"state": "absent"})
        chunk_id = req.query.get("chunk_id", [None])[-1]
        if chunk_id is None:
            chunk_id = (out.get("reply") or {}).get("chunk_id")
        if chunk_id is not None:
            chunk_id = int(chunk_id)
            ch = ex.chunk
            if ch is not None and ch.chunk_id == chunk_id:
                out["chunk"] = {"chunk_id": chunk_id, "status": "executing",
                                "index": ch.index, "n_steps": ch.total}
            else:
                h = next((h for h in ex.history if h["chunk_id"] == chunk_id), None)
                out["chunk"] = ({k: h[k] for k in ("chunk_id", "status", "n_steps")}
                                if h else {"chunk_id": chunk_id, "status": "unknown"})
        return ok(out)


def execute(srv, req, handler):
    control = getattr(srv, "control", None)
    if req.path.startswith("api/control/"):
        if not req.body.get("_amp_action_id"):
            return Reply(422, {"message":"missing action id"})
        req.control_id = req.body["_amp_action_id"]
    elif control and control.active:
        with srv.cond:
            if control.busy or control.terminal or control.fault:
                return Reply(422, {"message":"controller owns motion or episode ended"})
            control.legacy += 1
        try:
            return _execute(srv,req,handler)
        finally:
            with srv.cond:
                control.legacy -= 1
    return _execute(srv,req,handler)


def _execute(srv, req, handler):
    """Reserve before invoking; uncertain exceptions retain a tombstone, never replay."""
    request_id = req.body.get("_amp_action_id")
    if request_id is None:
        return handler(srv, req)  # legacy callers keep their semantics
    if not isinstance(request_id, str) or not ID.fullmatch(request_id):
        raise ValueError("invalid action request id")
    session = req.body.get("_amp_session")
    body = {k: v for k, v in req.body.items() if k not in {"_amp_action_id", "_amp_session"}}
    original = json.loads(req.raw) if req.raw else body
    original = {k: v for k, v in original.items() if k not in {"_amp_action_id", "_amp_session"}}
    digest = hashlib.sha256(json.dumps([req.path, original], sort_keys=True).encode()).hexdigest()
    with srv.cond:
        ex = srv.executor
        if session != ex.action_session:
            raise SessionConflict("action session changed; do not replay")
        entry = ex.action_receipts.get(request_id)
        if entry:
            if entry["digest"] != digest:
                raise SessionConflict("action id reused with different input")
            if entry["state"] == "complete":
                return Reply(entry["status"], copy.deepcopy(entry["reply"]))
            raise SessionConflict("action receipt pending or uncertain; query status")
        if len(ex.action_receipts) >= MAX_RECEIPTS:
            raise SessionConflict("action receipt capacity reached; no action sent")
        entry = {"state": "pending", "digest": digest}
        ex.action_receipts[request_id] = entry
    req.body = body
    try:
        reply = handler(srv, req)
    except BaseException:
        with srv.cond:
            entry["state"] = "uncertain"
        raise
    with srv.cond:
        entry.update(state="complete", status=reply.status, reply=copy.deepcopy(reply.body))
    return reply
