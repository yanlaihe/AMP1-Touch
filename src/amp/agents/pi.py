"""Pi provider and turn driver for AMP's existing image agent and robot tools."""

from __future__ import annotations

import contextlib
import json
import math
import os
import queue
import shutil
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from amp.agents import modelconfig
from amp.agents.context_windows import context_window
from amp.agents.credentials import ProviderKeyError, register_secret
from amp.agents.factory import SECRET_HEADER, per_token
from amp.agents.llm.anthropic import is_opus_45
from amp.agents.llm.base import Aborted, ContextOverflow, LLMError, PromptSizeError, Turn, per_token_cost
from amp.trace.redact import DEFAULT

WORKER = Path(__file__).resolve().parents[3] / "tools" / "pi-runtime" / "worker.mjs"
EOF_TIMEOUT_S = 30
API_TIMEOUT_S = {"anthropic": 600, "gemini": 900, "openai-chat": 900}

# AMP wire names and Pi's corresponding API and provider names.
APIS = {
    "anthropic": ("anthropic-messages", "anthropic"),
    "gemini": ("google-generative-ai", "google"),
    "openai-chat": ("openai-completions", "openai"),
}
THINKING_LEVELS = frozenset({"off", "minimal", "low", "medium", "high", "xhigh", "max"})


class PiBridgeError(RuntimeError):
    """Typed transport failures are restartable only before reply acceptance."""

    def __init__(self, message, *, recoverable=False, classification="worker_disconnect"):
        super().__init__(message)
        self.recoverable = recoverable
        self.classification = classification


@dataclass
class PiTurn(Turn):
    backend_ref: int | None = None
    tool_results: list[dict] = field(default_factory=list)


def read_worker(stdout, inbox: queue.Queue) -> None:
    try:
        for line in stdout:
            inbox.put(line)
    finally:
        inbox.put(None)


def nonnegative(value) -> float | None:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) and result >= 0 else None


class PiClient:
    """One local Node worker per episode. The Python owner still controls the robot and budgets."""

    def __init__(self, profile, *, environ=None):
        env = os.environ if environ is None else environ
        spec = profile.model
        resolved = modelconfig.resolve(spec, env, endpoint=profile.resolved_endpoint)
        if resolved.key_required and not resolved.api_key:
            raise ProviderKeyError(f"{spec.key}: set {resolved.api_key_env} for Pi")
        if resolved.wire == "anthropic" and "sk-ant-oat" in (resolved.api_key or ""):
            raise ProviderKeyError("Pi runtime requires an Anthropic API key, not a Claude OAuth token")
        register_secret(resolved.api_key)
        for name, value in resolved.headers.items():
            if any(part in name.lower() for part in SECRET_HEADER):
                register_secret(value)

        self.provider = resolved.wire
        # Reserve a complete provider request plus the worker's protocol grace when resuming.
        self.read_timeout_s = API_TIMEOUT_S[self.provider] + EOF_TIMEOUT_S
        self.model = resolved.served_model
        self.model_config = resolved.describe()
        self.prompt_token_limit = resolved.prompt_token_limit
        self.max_images = resolved.max_images
        self.context_window = context_window(spec.model_id) or resolved.context_tokens
        self.context_tokens = resolved.context_tokens or self.context_window
        self.max_tokens = profile.max_tokens or (65_536 if self.provider == "gemini" else 64_000)
        self.thinking = profile.reasoning or spec.default_reasoning or "off"
        level = {"none": "off", "med": "medium", "on": "high"}.get(self.thinking, self.thinking)
        if level not in THINKING_LEVELS:
            raise ValueError(f"Pi does not support AMP reasoning level {self.thinking!r}")
        api, provider = APIS[self.provider]
        if env.get("AMP_C2") == "1":
            protocol = env.get("AMP_C2_API", "chat")
            if protocol not in ("chat", "responses"):
                raise ValueError("invalid AMP_C2_API")
            if protocol == "responses":
                if api != "openai-completions":
                    raise ValueError("C2 Responses requires an OpenAI endpoint")
                api = "openai-responses"
        self.model_config["pi_api"] = api
        compat = {}
        if (api == "anthropic-messages" and spec.reasoning_kind == "effort"
                and not is_opus_45(resolved.served_model)):
            compat = {"forceAdaptiveThinking": True}
        elif api == "openai-responses":
            # AMP's existing JSON schemas contain optional arguments.
            compat = {"supportsStrictMode": True}
        elif api == "openai-completions":
            # Only api.openai.com takes the developer role Pi sends to reasoning models.
            compat = {"supportsDeveloperRole": False}
        self.price = per_token(resolved.price_per_mtok)
        self.cost_header = resolved.cost_header
        self.settings = {
            "model": {
                "id": self.model, "name": spec.model_id, "api": api, "provider": provider,
                "baseUrl": resolved.base_url.rstrip("/"),
                "contextWindow": self.context_window or 128_000,
                "maxTokens": self.max_tokens,
                "input": ["text", "image"] if spec.supports_images else ["text"],
                "reasoning": spec.reasoning_kind != "none",
                "cost": {"input": 0, "output": 0, "cacheRead": 0, "cacheWrite": 0},
                **({"compat": compat} if compat else {}),
            },
            "resizeOnTimeout": bool(self.prompt_token_limit or self.context_tokens),
            "thinking": level,
            "apiKey": resolved.api_key,
            "apiKeyHeader": resolved.api_key_header,
            "headers": resolved.headers,
            "costHeader": resolved.cost_header,
        }
        self.deadline: float | None = None
        self.should_abort = None
        self.proc: subprocess.Popen | None = None
        self.inbox: queue.Queue = queue.Queue()
        self.reader: threading.Thread | None = None
        self.executed_tools: set[str] = set()
        # The token is sent over the private stdin pipe, never in argv or the child environment.
        keep = {"PATH", "HOME", "USER", "LANG", "LC_ALL", "TMPDIR", "TZ",
                "HTTP_PROXY", "HTTPS_PROXY", "NO_PROXY", "http_proxy", "https_proxy", "no_proxy"}
        self.worker_env = {k: v for k, v in env.items() if k in keep}
        if ca_file := env.get("SSL_CERT_FILE"):
            self.worker_env["NODE_EXTRA_CA_CERTS"] = ca_file
        self.node = shutil.which("node", path=self.worker_env.get("PATH"))
        self.worker = Path(env.get("AMP_PI_WORKER", str(WORKER))).resolve()

    def send(self, event: dict) -> None:
        assert self.proc is not None and self.proc.stdin is not None
        try:
            self.proc.stdin.write(json.dumps(event, ensure_ascii=True, separators=(",", ":")) + "\n")
            self.proc.stdin.flush()
        except OSError as exc:
            raise PiBridgeError("Pi worker closed its input", recoverable=True) from exc

    def receive(self, deadline: float) -> dict:
        try:
            line = self.inbox.get(timeout=max(0, deadline - time.monotonic()))
        except queue.Empty:
            raise PiBridgeError("Pi worker did not respond before its deadline",
                                recoverable=True) from None
        if line is None:
            raise PiBridgeError("Pi worker exited before the exchange completed", recoverable=True)
        try:
            event = json.loads(line)
        except ValueError:
            raise PiBridgeError("Pi worker produced incomplete JSON", recoverable=True,
                                classification="incomplete_reply") from None
        if not isinstance(event, dict):
            raise PiBridgeError("Pi worker produced an invalid protocol frame")
        if event.get("type") == "fatal":
            raise PiBridgeError(DEFAULT.text(str(event.get("error", "Pi worker failed")))[:2000])
        return event

    def start(self) -> None:
        if self.proc is not None:
            return
        if not self.node or not self.worker.is_file() or not (self.worker.parent / "node_modules").is_dir():
            raise PiBridgeError("Pi requires Node.js 24+ and npm ci --prefix tools/pi-runtime")
        self.inbox = queue.Queue()  # discard the old reader's EOF on restart
        self.proc = subprocess.Popen(
            [self.node, str(self.worker)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, text=True, encoding="utf-8", env=self.worker_env,
            cwd=self.worker.parent,
        )
        assert self.proc.stdout is not None
        self.reader = threading.Thread(target=read_worker, args=(self.proc.stdout, self.inbox),
                                       daemon=True)
        self.reader.start()
        self.send({"type": "init", **self.settings})
        if self.receive(time.monotonic() + EOF_TIMEOUT_S).get("type") != "ready":
            raise PiBridgeError("Pi worker did not acknowledge initialization")

    def close(self) -> None:
        proc, self.proc = self.proc, None
        if proc is None:
            return
        if proc.stdin is not None:
            with contextlib.suppress(OSError):
                proc.stdin.close()
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2)
        if self.reader is not None:
            self.reader.join(timeout=2)
        if proc.stdout is not None:
            proc.stdout.close()

    def prompt_tokens(self, usage: dict | None) -> int | None:
        if usage is None:
            return None
        return sum(usage.get(k, 0) for k in
                   ("input_tokens", "cache_read_input_tokens", "cache_creation_input_tokens"))

    def _turn(self, event: dict, started: float) -> PiTurn:
        u = event["usage"]
        usage = {
            "input_tokens": u["input"], "output_tokens": u["output"],
            "cache_read_input_tokens": u["cacheRead"],
            "cache_creation_input_tokens": u["cacheWrite"],
            "output_tokens_details": {"thinking_tokens": u.get("reasoning", 0)},
        }
        cost = nonnegative(event.get("cost"))
        return PiTurn(event["content"], event["stop_reason"], usage,
                      per_token_cost(usage, self.price) if cost is None else cost,
                      event.get("request_id") or "", time.monotonic() - started,
                      event["attempts"], {}, cost_source=(
                          "header" if cost is not None else "pi_estimated" if self.price else "unknown"),
                      message_id=event.get("message_id") or "", backend_ref=event["ref"],
                      native=event.get("native"))

    def exchange(self, agent) -> PiTurn:
        """Accept one finished Pi reply, then let Pi dispatch its tools back into AMP."""
        turn = None
        seen = {}
        try:
            self.start()
            started = time.monotonic()
            if self.should_abort and (reason := self.should_abort()):
                raise Aborted(reason)
            remaining = math.inf if self.deadline is None else self.deadline - started
            if remaining <= 0:
                raise Aborted("wall-clock deadline passed before the Pi request")
            left = min(API_TIMEOUT_S[self.provider], remaining)
            deadline = started + left + EOF_TIMEOUT_S
            with contextlib.ExitStack() as thinking:
                thinking.enter_context(agent.keepalive())
                tools = agent.tools
                if getattr(agent, "c1", False) is True and agent.phase == "report":
                    tools = agent.c1_report_tools()
                self.send({"type": "turn", "system": agent.system, "tools": tools,
                           # One HTTP attempt per C2 exchange. Only the agent owns retries.
                           **({"max_attempts": 1} if getattr(agent, "c2", False) is True else {}),
                           "messages": agent.messages, "timeout_ms": max(1, int(left * 1000)),
                           "ends_at_amp_deadline": left == remaining,
                           "cost_left": (max(0, agent.limits["max_cost_usd"] - agent.totals["cost_usd"])
                                         if agent.phase == "work" else None)})
                while True:
                    event = self.receive(deadline)
                    kind = event.get("type")
                    if kind in {"request", "retry", "response", "payload", "stream", "stream_failure"}:
                        info = {k: v for k, v in event.items() if k != "type"}
                        if kind == "response" and not 200 <= info["status"] < 300:
                            cost = nonnegative(info.get("cost"))
                            if cost is not None:
                                agent.totals["cost_usd"] += cost
                                agent.totals["failed_cost_usd"] += cost
                        agent.ev(f"agent.llm.{kind}", {"turn": agent.turn + 1, "backend": "pi", **info},
                                 lvl="warn" if kind in {"retry", "stream_failure"} else "info")
                    elif kind == "error" and turn is None:
                        # worker.exchange sends this terminal frame then returns to its receive
                        # loop (and clears its timer in finally). Reuse that worker: restarting
                        # would lose assistantHistory/callNames for earlier accepted replies.
                        # No tools can be dispatched by Python until an assistant is accepted.
                        self._raise_api_error(event)
                    elif kind == "assistant" and turn is None:
                        thinking.close()
                        turn = agent.record_model_turn(self._turn(event, started))
                        deadline = time.monotonic() + EOF_TIMEOUT_S
                    elif kind in {"tool", "rejected_tool"} and turn is not None:
                        result = self._tool(agent, turn, event, seen)
                        if kind == "tool":
                            self.send({"type": "tool_result", "id": event["id"], **result})
                        deadline = time.monotonic() + EOF_TIMEOUT_S
                    elif kind == "done" and turn is not None:
                        return turn
                    else:
                        raise PiBridgeError(f"Unexpected Pi worker event: {kind!r}")
        except PiBridgeError as exc:
            self.close()
            if turn is None:
                raise LLMError(str(exc), transient=exc.recoverable, classification=(
                    exc.classification if exc.recoverable else "nonretryable_bridge_error")) from exc
            # We cannot tell whether every accepted command reached the worker. Do not retry.
            agent.ev("agent.llm.error", {"backend": "pi", "fatal": True, "error": str(exc)})
            raise

    @staticmethod
    def _raise_api_error(event: dict) -> None:
        msg = DEFAULT.text(str(event.get("error") or "Pi model request failed"))[:2000]
        status, attempts = event.get("status"), event.get("attempts", 0)
        from amp.agents.recovery_guard import blocked_reason
        if blocked_reason("agent.llm.stream_failure", event):
            raise LLMError(msg, status=status, attempts=attempts,
                           classification="nonretryable_provider_error")
        if event.get("deadline") or event.get("budget"):
            raise Aborted(msg, status=status, attempts=attempts)
        if (status == 524 or event.get("classification") == "prompt_size_timeout"
                or "origin_response_timeout" in msg.lower()
                or event.get("timeout") and event.get("before_first_byte")):
            raise PromptSizeError(msg, status=status, attempts=attempts)
        if event.get("overflow"):
            raise ContextOverflow(msg, status=status or 400, attempts=attempts)
        provider_error = event.get("provider_error") or {}
        raise LLMError(msg, status=status, attempts=attempts, timeout=bool(event.get("timeout")),
                       classification=provider_error.get("classification") or event.get("classification"),
                       transient=event.get("classification") == "incomplete_reply")

    def _tool(self, agent, turn: PiTurn, event: dict, seen: dict) -> dict:
        key = event["id"]
        if key in seen:
            agent.ev("agent.pi.duplicate_tool", {"id": key, "turn": agent.turn}, lvl="warn")
            return seen[key]
        call = next((b for b in turn.content if b.get("type") == "tool_use" and b["id"] == key), None)
        if call is None or call["name"] != event["name"]:
            raise PiBridgeError("Pi worker attempted an unannounced tool call")
        stopped = agent.report is not None or agent.attempt_over
        if not stopped and key in self.executed_tools:
            agent.ev("agent.pi.duplicate_tool", {"id": key, "turn": agent.turn}, lvl="warn")
            call = {**call, "_backend_rejection": "This tool ID was already handled. No action was sent."}
        if stopped:
            reply = {"content": [{"type": "text", "text": "AMP has ended this attempt."}],
                     "is_error": True}
        else:
            if event["type"] == "rejected_tool":
                call = {**call, "_backend_rejection": DEFAULT.text(event["error"])}
            elif "_backend_rejection" not in call and "args" in event:
                call = {**call, "input": event["args"]}
            results = agent.handle_tools([call], turn.stop_reason)
            turn.tool_results.extend(results)
            if results:
                reply = {k: results[0][k] for k in ("content", "is_error")}
            else:
                reply = {"content": [{"type": "text", "text": "AMP has ended this attempt."}],
                         "is_error": False}
        seen[key] = reply
        if not stopped and event["type"] == "tool":
            self.executed_tools.add(key)
        return reply
