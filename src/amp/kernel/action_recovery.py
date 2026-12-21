"""Reconcile a lost motion ack. Timing and budgets belong exclusively to the Agent."""
from __future__ import annotations

import http.client
import hashlib
import json
import uuid

NETWORK_ERRORS = (OSError, http.client.HTTPException, ValueError)
STATUS_PATH = "api/agent/action_status"


class ActionUncertain(RuntimeError):
    pass


def execute(request, path, body, wait, emit, request_id=None, bind_session=None, can_send=None):
    """request(method,path,body)->(status,json). No retry can use a new action ID."""
    request_id = request_id or uuid.uuid4().hex
    status, initial = request("GET", STATUS_PATH + "?request_id=" + request_id, None)
    if status != 200 or not initial.get("session"):
        raise ActionUncertain("server cannot prove action session; no action sent")
    clean = {k: v for k, v in body.items() if k not in {"_amp_action_id", "_amp_session"}}
    digest = hashlib.sha256(json.dumps([path, clean], sort_keys=True).encode()).hexdigest()
    session = (bind_session(request_id, initial["session"]) if bind_session else initial["session"])
    body = {**body, "_amp_action_id": request_id, "_amp_session": session}
    emit({"action_id": request_id, "state": "pending"})
    receipt = initial
    try:
        while True:
            if receipt is not None:
                if receipt.get("session") != session:
                    raise ActionUncertain("robot session changed; action will not be replayed")
                if receipt.get("digest") is not None and receipt["digest"] != digest:
                    raise ActionUncertain("action id reused with different input")
                state = receipt.get("state")
                emit({"action_id": request_id, "state": state,
                      "chunk": receipt.get("chunk")})
                if state == "complete":
                    emit({"action_id": request_id, "state": "settled"})
                    return receipt["status"], receipt["reply"]
                if state == "uncertain":
                    raise ActionUncertain("server cannot prove action completion")
                if state == "absent":
                    if receipt.get("mode") not in {"awaiting_plan", "executing"}:
                        raise ActionUncertain("robot episode is no longer live")
                    # Delayed first POST can race this resend: the server atomically reserves
                    # the same ID and payload digest, so only one handler may execute it.
                    if can_send is not None and not can_send(session):
                        raise ActionUncertain("action deadline expired; no further submissions")
                    try:
                        code, reply = request("POST", path, body)
                        if code < 500 and code != 409:
                            emit({"action_id": request_id, "state": "settled"})
                            return code, reply
                    except NETWORK_ERRORS:
                        pass
                elif state != "pending":
                    raise ActionUncertain("invalid action receipt")
            if not wait(request_id):
                raise ActionUncertain("action recovery budget exhausted")
            try:
                code, receipt = request("GET", STATUS_PATH + "?request_id=" + request_id, None)
                if code != 200:
                    receipt = None  # 404/502 is NOT proof of absence
            except NETWORK_ERRORS:
                receipt = None
    except BaseException:
        emit({"action_id": request_id, "state": "uncertain"})
        raise
