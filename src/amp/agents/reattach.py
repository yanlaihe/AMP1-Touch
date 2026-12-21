"""Restore only proven conversation boundaries; never replay arbitrary Python code."""
from __future__ import annotations

import base64
import copy
import gzip
import hashlib
import math
import re
import json
import time
from pathlib import Path

from amp.agents.recovery_guard import recovery_block
from amp.agents.recording import BLOB_KEY, blobbed
from amp.fs.safe_files import safe_read_bytes
from amp.trace.reader import parse_lines

MAX_REATTACHES = 3


def _read(root, ref):
    if not isinstance(ref, str) or not re.fullmatch(r"blobs/[0-9a-f]{64}\.[a-z0-9]+(?:\.gz)?", ref):
        raise ValueError("invalid recovery blob")
    raw = safe_read_bytes(root / ref, root)
    if hashlib.sha256(raw).hexdigest() != Path(ref).name.split(".")[0]:
        raise ValueError("recovery blob checksum mismatch")
    return gzip.decompress(raw) if ref.endswith(".gz") else raw


def _unblob(obj, root):
    if isinstance(obj, list):
        return [_unblob(v, root) for v in obj]
    if not isinstance(obj, dict):
        return obj
    if BLOB_KEY in obj:
        b = obj[BLOB_KEY]
        raw = _read(root, b["ref"])
        return {**{k: v for k, v in obj.items() if k != BLOB_KEY},
                "data": base64.b64encode(raw).decode() if b["b64"] else raw.decode()}
    return {k: _unblob(v, root) for k, v in obj.items()}


def checkpoint(agent):
    tag = getattr(getattr(agent.kernel, "_child", None), "tag", None)
    state = {"version": 1, "kernel_tag": tag if isinstance(tag, str) else None, "episode_id": agent.info.get("episode_id"),
             "session": agent.recovery_session, "started_at": agent.started_at,
             "limits": agent.limits, "provider": agent.provider,
             "pi": callable(getattr(agent.llm, "exchange", None)),
             "responses": getattr(agent.llm, "settings", {}).get("model", {}).get("api") == "openai-responses",
             "model": getattr(agent.llm, "model", None), "system": agent.system,
             "tools": agent.tools, "messages": blobbed(agent.messages, agent.tracer),
             "turn": agent.turn, "tool_calls": agent.tool_calls,
             "totals": agent.totals, "phase": agent.phase,
             "reattaches": agent.reattaches, "nudges": agent.nudges,
             "report_turns": agent.report_turns,
             "budget_fraction": agent.ctx.budget_fraction, "token_ratio": agent.ctx.token_ratio,
             "resume_attempt": agent.resume_attempt, "turn_wait_start": agent.turn_wait_start}
    ref = agent.blob(json.dumps(state).encode(), "application/json", "resume_state", verbatim=True)
    agent.ev("agent.resume.state", {"ref": ref.ref, "turn": agent.turn})


def restore(agent, path: Path):
    from amp.agents.loop import NUDGES

    path = Path(path).resolve()
    events, malformed, truncated = parse_lines(safe_read_bytes(path, path.parent))
    if malformed or any(e.kind in {"trace.dropped", "trace.overflow", "trace.rotated", "trace.error"} for e in events):
        raise ValueError("recovery requires an intact agent trace")
    if any(b.seq != a.seq + 1 for a, b in zip(events, events[1:])):
        raise ValueError("recovery trace has missing events")
    if any(e.src != "agent" or not e.trusted for e in events):
        raise ValueError("recovery requires a trusted agent stream")
    if reason := recovery_block(events):
        raise ValueError(f"recovery blocked pending review: {reason}")
    positions = [i for i, e in enumerate(events) if e.kind == "agent.resume.state"]
    if not positions:
        raise ValueError("trace has no recovery checkpoint")
    i = positions[-1]
    state = _unblob(json.loads(_read(path.parent, events[i].data["ref"])), path.parent)
    if state.get("version") != 1:
        raise ValueError("unsupported recovery checkpoint version")
    if (state["episode_id"] != agent.info.get("episode_id") or state["provider"] != agent.provider
            or state["pi"] != callable(getattr(agent.llm, "exchange", None))
            or state.get("responses", False) != (getattr(agent.llm, "settings", {}).get("model", {}).get("api") == "openai-responses")
            or state["model"] != getattr(agent.llm, "model", None)
            or state["tools"] != agent.tools or state["system"] != agent.system):
        raise ValueError("recovery episode/model/prompt/tools mismatch")
    tail = events[i + 1:]
    if truncated:
        # A torn acceptance/result could hide effects; fail closed rather than guessing.
        raise ValueError("recovery trace has a torn final event")
    accepted, results, pending = None, [], []
    totals = dict(state["totals"])
    for ev in tail:
        d = ev.data
        if ev.kind == "agent.run.end" and d.get("end_reason") not in {"crash", "killed", "api_error"}:
            raise ValueError("the agent run has already finished")
        if ev.kind == "agent.episode.over":
            raise ValueError("the episode has already ended")
        if ev.kind == "agent.llm.response" and "content" in d:
            if accepted is not None:
                raise ValueError("multiple accepted replies after recovery checkpoint")
            if d["turn"] != state["turn"] + 1:
                raise ValueError("unexpected accepted turn in recovery trace")
            accepted = d
            if "totals" not in d:
                raise ValueError("accepted reply lacks atomic budget accounting")
            totals = dict(d["totals"])
        elif ev.kind == "agent.tool.call":
            pending.append(d["id"])
        elif ev.kind == "agent.tool.result":
            if accepted is None or d["turn"] != accepted["turn"] or not pending or pending[0] != d["id"]:
                raise ValueError("unmatched tool result in recovery trace")
            pending.pop(0)
            results.append({"type": "tool_result", "tool_use_id": d["id"],
                            "content": _unblob(d["content"], path.parent), "is_error": d["is_error"]})
            totals = dict(d["totals"])
        elif ev.kind == "agent.resume.reattach":
            state["reattaches"] = d["reattaches"]
        elif ev.kind == "agent.llm.resume":
            totals["resumes"] += 1
            totals["resume_wait_s"] = max(totals["resume_wait_s"], d["resume_wait_s"])
            state["resume_attempt"] = d["attempt"]
        elif ev.kind == "agent.llm.retry" or (ev.kind == "agent.llm.response" and "status" in d
                                               and not 200 <= d["status"] < 300):
            try:
                cost = float(d.get("cost_usd") or d.get("cost") or 0)
            except (TypeError, ValueError):
                cost = 0
            if math.isfinite(cost) and cost >= 0:
                totals["cost_usd"] += cost
                totals["failed_cost_usd"] += cost
    if pending:
        raise ValueError("accepted tool calls lack results; no replay is safe")
    agent.messages = copy.deepcopy(state["messages"])
    agent.turn = state["turn"]
    agent.tool_calls = state["tool_calls"]
    if accepted is not None:
        calls = [b["id"] for b in accepted["content"] if b.get("type") == "tool_use"]
        if calls != [r["tool_use_id"] for r in results]:
            raise ValueError("accepted tool calls lack results; execution cannot be inferred or replayed")
        msg = {"role": "assistant", "content": accepted["content"]}
        if accepted.get("native") is not None and hasattr(agent.llm, "exchange"):
            msg["_pi_native"] = accepted["native"]
        agent.messages.append(msg)
        agent.messages.append({"role": "user", "content": results or [{"type": "text", "text":
            "The episode is still running. Continue with the tools: python to act and look, "
            "finish_episode to end it."}]})
        agent.turn = accepted["turn"]
        agent.tool_calls += len(results)
        state["resume_attempt"] = 0
        state["turn_wait_start"] = totals["resume_wait_s"]
        state["nudges"] = 0 if results else state["nudges"] + 1
    agent.totals.update(totals)
    agent.limits = {k: min(agent.limits[k], state["limits"][k]) for k in agent.limits}
    agent.started_at = state["started_at"]
    agent.t0 = time.monotonic() - max(0, time.time() - agent.started_at)
    agent.phase = state["phase"]
    agent.reattaches = state["reattaches"] + 1
    if (agent.reattaches > MAX_REATTACHES or agent.phase != "work"
            or state["nudges"] > NUDGES or agent.limit_hit()):
        raise ValueError("reattach count, phase or episode budget forbids recovery")
    agent.nudges, agent.report_turns = state["nudges"], state["report_turns"]
    agent.resume_attempt = state["resume_attempt"]
    agent.turn_wait_start = state["turn_wait_start"]
    live = agent.ep.recovery_status()  # no reset, claim, step, or finish
    if not state["session"] or live.get("session") != state["session"] or live.get("mode") not in {
            "awaiting_plan", "executing"}:
        raise ValueError("robot server/simulator session changed or ended")
    if agent.last_obs.get("steps_left") is not None and agent.last_obs["steps_left"] <= 0:
        raise ValueError("robot step budget exhausted")
    agent.recovery_session = state["session"]
    for msg in agent.messages[1:]:
        if msg["role"] == "user":
            agent.ctx.register(msg["content"])
    agent.ctx.budget_fraction = state["budget_fraction"]
    agent.ctx.token_ratio = state["token_ratio"]
    if hasattr(agent.llm, "executed_tools"):
        agent.llm.executed_tools.update(b["tool_use_id"] for m in agent.messages
                                       for b in m["content"] if b.get("type") == "tool_result")
    agent.restored_kernel_tag = state.get("kernel_tag")
    agent._begun = True
    # A new kernel cannot reproduce Python variables; communicate this without replaying code.
    if len(agent.messages) == 1:
        agent.messages.append({"role": "user", "content": []})
    agent.messages[-1]["content"].append({"type": "text", "text":
        "The agent process restarted and reattached to the same robot episode. Earlier actions "
        "must not be replayed. Python variables are gone; the preloaded modules are available."})


def retire_kernel(tag):
    """Retire only descendants carrying this episode kernel's existing ownership tag."""
    if tag is None:
        return 0
    if not isinstance(tag, str) or not re.fullmatch(r"[A-Za-z0-9_-]{16,128}", tag):
        raise ValueError("invalid previous kernel ownership tag")
    from amp.kernel.process import kill_tagged, tagged

    killed = kill_tagged(tag)
    until = time.monotonic() + 1
    while tagged(tag):
        if time.monotonic() >= until:
            raise ValueError("previous kernel processes could not be retired")
        time.sleep(.02)
    return len(killed)
