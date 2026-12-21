#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""The agent process: `python -m amp.agents.run <episode_dir>`.

Reads <episode_dir>/agent_config.json (AgentRunConfig), composes the system prompt from the
profile's template and the harness's reference docs, starts the kernel, and runs the loop.

Exit 0 whenever the loop ended (any outcome; the trace says which), 1 when the loop crashed, 2 when
the process failed before or around it (a missing or unreadable episode dir included), and 143
(128 + SIGTERM) when terminated: the loop still writes agent.run.end with end_reason "killed".
agent.log passes through the trace's redactor, which knows the gateway token.
"""

from __future__ import annotations

import argparse
import fcntl
import os
import dataclasses
import logging
import shutil
import signal
import sys
import urllib.parse
from pathlib import Path

from amp.agents.credentials import register_secret
from amp.agents.episode import EpisodeClient
from amp.agents.factory import build_llm, describe_llm
from amp.agents.loop import Agent
from amp.agents.official import Official, take_key
from amp.agents.prompt import (  # noqa: F401
    PROMPT_ID,
    PROMPTS,
    compose_system,
    prompt_text,
    system_text,
)
from amp.agents.runtime import detect_runtime
from amp.agents.surface import self_judged
from amp.agents.tools import DEFAULT_IMAGE_POLICY, tools_for, tools_sha256
from amp.contracts import CONTRACT_VERSION
from amp.contracts.eval import AGENT_CONFIG_FILE, EPISODE_FILE, AgentRunConfig
from amp.trace import from_env
from amp.trace.redact import DEFAULT

log = logging.getLogger("amp.agents.run")

LOG_FILE = "agent.log"
SDK_DIR = "sdk"


def gateway_port(info: dict) -> int:
    return urllib.parse.urlsplit(info["gateway"]).port or 80


def install_sdk(spec, source: Path, ep_dir: Path) -> Path:
    """<episode>/sdk/<package>, copied from the harness unless already there."""
    sdk = ep_dir / SDK_DIR
    dest = sdk / Path(spec.sdk_package).name
    if not dest.exists():
        sdk.mkdir(parents=True, exist_ok=True)
        shutil.copytree(source, dest, ignore=shutil.ignore_patterns(*spec.sdk_exclude))
    return sdk


def install_w01_geometry(flags, sdk_dir):
    from amp.contracts.feedback import binding
    if binding(flags).backend == "newton":
        root = Path(flags.get("AMP_NEWTON_ROOT") or Path(__file__).resolve().parents[3]/"external/newton-w01")
        source = Path(flags.get("AMP_NEWTON_GEOMETRY") or root/"sdk/w01.npz")
        if not source.is_file():
            raise FileNotFoundError(f"Prepare the Newton W01 bundle with scripts/amp-newton.sh --prepare {source}")
    else:
        source = Path(flags["AMP_W01_GEOMETRY"])
    shutil.copyfile(source, sdk_dir / "robolab_harness" / "w01.npz")


def register_episode_secrets(ep_dir: Path) -> None:
    """The gateway token and base from episode.json, so neither reaches the trace or agent.log."""
    import json

    try:
        info = json.loads((ep_dir / EPISODE_FILE).read_text())
    except (OSError, ValueError):
        return
    for key in ("token", "base"):
        if isinstance(info.get(key), str):
            register_secret(info[key])


class RedactingFilter(logging.Filter):
    """Rewrites each record's message and traceback through the trace redactor."""

    def __init__(self, redactor=None):
        super().__init__()
        self.redactor = redactor or DEFAULT

    def filter(self, record: logging.LogRecord) -> bool:
        record.msg, record.args = self.redactor.text(record.getMessage()), None
        if record.exc_info:
            record.exc_text = self.redactor.text(
                logging.Formatter().formatException(record.exc_info))
            record.exc_info = None
        if record.stack_info:
            record.stack_info = self.redactor.text(record.stack_info)
        return True


def _registry():
    from amp.harnesses import registry

    return registry


def _kernel_cls():
    from amp.kernel import Kernel

    return Kernel


def run(ep_dir: Path, *, tracer=None, registry=None, kernel_cls=None, episode_client=None,
        environ=None, agent_runtime: str | None = None, resume_from: Path | None = None) -> int:
    """One episode's agent."""
    import json

    key = take_key(environ)
    cfg = AgentRunConfig.read(ep_dir)
    if cfg.agent.vision != "image":
        raise ValueError(f"vision {cfg.agent.vision!r}: only 'image' is supported yet")
    registry = registry or _registry()
    kernel_cls = kernel_cls or _kernel_cls()
    tracer = tracer or from_env("agent")
    spec = registry.load(cfg.harness)
    prof, model = cfg.agent, cfg.agent.model
    info = json.loads((ep_dir / EPISODE_FILE).read_text())
    runtime = detect_runtime(environ)
    text = system_text(spec.prompt_overrides.get(prof.prompt, prof.prompt), registry.reference_text(spec))
    judged_by_self = self_judged(prof.prompt)
    tools = tools_for(spec.preloaded, judged_by_self)
    selected_runtime = agent_runtime or prof.extra.get("agent_runtime", "amp")
    if selected_runtime == "pi":
        from amp.agents.pi import PiClient

        llm = PiClient(prof, environ=environ)
    elif selected_runtime == "amp":
        llm = build_llm(prof, runtime, environ=environ)
    else:
        raise ValueError(f"unknown agent runtime {selected_runtime!r}")
    sdk_dir = install_sdk(spec, registry.sdk_source(spec), ep_dir)
    port = gateway_port(info)

    bootstrap = spec.bootstrap or None
    if (os.environ if environ is None else environ).get("AMP_C1") == "1":
        from amp.contracts.feedback import binding
        from amp.agents.coffee_control import REFERENCE
        text += "\n" + REFERENCE
        if spec.name != binding(environ).harness or not cfg.protocol.sandbox or not key:
            raise ValueError("C1 requires a sandboxed official coffee episode")
        bootstrap = (bootstrap or "") + (
            "\nfrom robolab_harness import control as c1\n"
            "ep = c1.attach(ep)\nAction, Stop, Hold = c1.Action, c1.Stop, c1.Hold\n"
            "ep.control_observe()\n")

        if (os.environ if environ is None else environ).get("AMP_C2") == "1":
            from amp.agents.coffee_control import FEEDBACK_REFERENCE
            if (os.environ if environ is None else environ).get("AMP_CV1") == "1":
                from amp.agents.coffee_control import cv1_prompt
                flags = os.environ if environ is None else environ
                if flags.get("AMP_CV11") == "1":
                    from amp.agents.coffee_control import cv11_prompt
                    text = cv11_prompt(text)
                    if binding(flags).backend == "newton":
                        from amp.agents.coffee_control import newton_reference
                        text = newton_reference(text, binding(flags).horizon)
                    install_w01_geometry(flags, sdk_dir)
                    bootstrap += "from robolab_harness import w01\n"
                else:
                    text = cv1_prompt(text)
            else:
                text += "\n" + FEEDBACK_REFERENCE
            bootstrap += "Feedback = c1.Feedback\n"

    def kernel_factory():
        return kernel_cls(ep_dir, python=Path(cfg.kernel_python), sdk_dir=sdk_dir,
                          gateway_port=port, sandbox=cfg.protocol.sandbox,
                          bootstrap=bootstrap, tracer=tracer.child("kernel"),
                          **({"deadline": True} if key else {}))

    reasoning = prof.reasoning or model.default_reasoning
    meta = {"profile": dataclasses.asdict(prof), "agent": prof.label, "model_key": model.key,
            "model_id": model.model_id, "model_provider": model.provider,
            "reasoning": reasoning, "reasoning_kind": model.reasoning_kind,
            "prompt_id": prof.prompt, "harness": spec.name, "harness_version": spec.version,
            "contract": CONTRACT_VERSION, "sandbox": cfg.protocol.sandbox,
            "runtime": dataclasses.asdict(runtime), **describe_llm(llm)}
    if selected_runtime == "pi":
        meta["agent_runtime"] = "pi"
    log.info("agent %s harness %s@%s tools %s %s", prof.label, spec.name, spec.version,
             tools_sha256(tools)[:12], describe_llm(llm))
    client = (episode_client or EpisodeClient.from_file)(ep_dir / EPISODE_FILE)
    image_policy = prof.extra.get("image_policy") or DEFAULT_IMAGE_POLICY
    agent = Agent(ep_dir, llm=llm, kernel_factory=kernel_factory, episode=client,
                  system_text=text, tracer=tracer, tools=tools, preloaded=spec.preloaded,
                  zero_shot=cfg.protocol.zero_shot, max_turns=prof.max_turns,
                  wall_s=prof.wall_s, max_cost_usd=prof.max_cost_usd, meta=meta,
                  raw_responses=bool(prof.extra.get("raw_responses", True)),
                  judged_by_self=judged_by_self, resume_from=resume_from,
                  official=Official(client, key) if key else None, image_policy=image_policy)
    flags = os.environ if environ is None else environ
    agent.c1 = flags.get("AMP_C1") == "1"
    agent.c2 = agent.c1 and flags.get("AMP_C2") == "1" and selected_runtime == "pi"
    try:
        agent.run()
    finally:
        try:
            if selected_runtime == "pi":
                llm.close()
        finally:
            close = getattr(tracer, "close", None)
            if close:
                close()
    log.info("loop ended: %s", agent.end_reason)
    return 1 if agent.end_reason == "crash" else 0


def setup_logging(ep_dir: Path) -> list[logging.Handler]:
    """INFO and up to <episode>/agent.log, WARNING and up to stderr."""
    root = logging.getLogger()
    root.setLevel(logging.INFO)
    fmt = logging.Formatter("%(asctime)s %(name)s %(levelname)s %(message)s")
    fh = logging.FileHandler(ep_dir / LOG_FILE, encoding="utf-8")
    err = logging.StreamHandler(sys.stderr)
    err.setLevel(logging.WARNING)
    for h in (fh, err):
        h.setFormatter(fmt)
        h.addFilter(RedactingFilter())
        root.addHandler(h)
    return [fh, err]


def main(argv=None, **kw) -> int:
    ap = argparse.ArgumentParser(prog="python -m amp.agents.run", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("episode_dir", type=Path, help=f"holds {EPISODE_FILE} and "
                    f"{AGENT_CONFIG_FILE}")
    ap.add_argument("--agent-runtime", choices=("amp", "pi"),
                    help="override the runtime in the episode profile (default amp)")
    ap.add_argument("--resume-from", type=Path, help="reattach using the existing trace/agent.jsonl")
    a = ap.parse_args(argv)
    ep_dir = a.episode_dir.resolve()
    handlers: list[logging.Handler] = []

    def on_term(signum, frame):
        raise SystemExit(128 + signum)

    signal.signal(signal.SIGTERM, on_term)
    lock = None
    try:
        lock = (ep_dir / ".agent-owner.lock").open("a")
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if a.resume_from is not None:
            resume_path = a.resume_from.resolve()
            # Continue appending to the source trace, even outside an eval supervisor.
            os.environ["AMP_TRACE_DIR"] = str(resume_path.parent)
            kw["resume_from"] = resume_path
        register_episode_secrets(ep_dir)
        handlers = setup_logging(ep_dir)
        if a.agent_runtime is not None:
            kw["agent_runtime"] = a.agent_runtime
        return run(ep_dir, **kw)
    except Exception as e:
        if handlers:
            log.exception("agent process crashed")
        else:
            print(f"agent process failed before logging: {DEFAULT.text(str(e))}",
                  file=sys.stderr)
        return 2
    finally:
        if lock is not None:
            lock.close()
        for h in handlers:
            logging.getLogger().removeHandler(h)
            h.close()


if __name__ == "__main__":
    sys.exit(main())
