#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Keeping the request inside the provider's limits: the image budget every model has, and
stage-by-stage elision for models with a known context window."""

from __future__ import annotations

import base64
import json

from amp.agents.llm.base import ContextOverflow, LLMError, PromptSizeError

IMAGE_LONG_SIDE = 1280
MAX_IMAGES = 80
MAX_IMAGE_B64 = 18_000_000
PROMPT_BUDGET_FRACTION = 0.70
CHARS_PER_TOKEN = 3.0
KEEP_NEWEST = 6
LONG_TEXT = 2000
KEEP_TEXT = 600
LONG_INPUT = 1500
KEEP_INPUT = 500
OVERFLOW_SHRINK = 0.8
# With an endpoint prompt_token_limit the trim target sits below the limit: estimates assume
# CHARS_PER_TOKEN, but numeric tool output tokenizes denser.
PROMPT_TARGET = 0.8
# A pre-first-byte timeout on a prompt estimated under this share of the limit cannot be the
# prompt's size (first-byte time grows ~1 s per 1k tokens): it is a relay fault, resumed instead.
SIZE_TIMEOUT_SHARE = 0.5
# Accepted turns after which one overflow shrink step is undone.
RESTORE_AFTER = 5
REASONING_ELIDED = "[earlier reasoning elided to fit the context window]"
RESULT_ELIDED = ("[tool result elided to fit the context window; show() or view_image displays saved images "
                 "again]")
REFUSED_NOTE = ("[image not attached: the API refused it in this result; view_image shows it "
                "again]")
STAGES = ("thinking", "tool_text", "tool_input", "assistant_text", "images", "tool_results")


def image_pointer(label: str) -> dict:
    """The text that replaces an image dropped from the context; label is its caption block."""
    path = label.split(":", 1)[0][:160].removeprefix("image ").strip() if label else "?"
    return {"type": "text", "text": f"[{path}: no longer attached to keep the request small; "
                                    "show() or view_image can display it again]"}


def image_size(data: str) -> tuple[int, int] | None:
    """(w, h) from a base64 PNG or JPEG header; None when unreadable."""
    for chunk in (data[:65536], data):
        try:
            raw = base64.b64decode(chunk[: len(chunk) // 4 * 4])
        except ValueError:
            return None
        if raw[:8] == b"\x89PNG\r\n\x1a\n" and len(raw) >= 24:
            return int.from_bytes(raw[16:20], "big"), int.from_bytes(raw[20:24], "big")
        if raw[:2] == b"\xff\xd8":
            i = 2
            while i + 9 <= len(raw) and raw[i] == 0xFF:
                kind = raw[i + 1]
                if 0xC0 <= kind <= 0xCF and kind not in (0xC4, 0xC8, 0xCC):
                    return (int.from_bytes(raw[i + 7:i + 9], "big"),
                            int.from_bytes(raw[i + 5:i + 7], "big"))
                i += 2 + int.from_bytes(raw[i + 2:i + 4], "big")
            if chunk is data:
                return None
            continue
        return None
    return None


def shorten(text: str, keep: int) -> str:
    return (f"{text[:keep]}\n...[{len(text) - 2 * keep} characters elided to fit the context "
            f"window]...\n{text[-keep:]}")


def shorten_input(v, changed: list):
    """v with every string longer than LONG_INPUT shortened; changed[0] set when one was."""
    if isinstance(v, str) and len(v) > LONG_INPUT:
        changed[0] = True
        return shorten(v, KEEP_INPUT)
    if isinstance(v, dict):
        return {k: shorten_input(x, changed) for k, x in v.items()}
    if isinstance(v, list):
        return [shorten_input(x, changed) for x in v]
    return v


class ContextWindow:
    """The images in the history (oldest first) and, given context_tokens, the token budget."""

    def __init__(self, context_tokens: int | None = None, image_cost=None,
                 max_images: int = MAX_IMAGES, max_image_b64: int = MAX_IMAGE_B64,
                 prompt_token_limit: int | None = None):
        self.context_tokens = context_tokens
        self.prompt_token_limit = prompt_token_limit
        self._reasoning_cost: dict[int, float] = {}
        self.image_cost = image_cost
        self.max_images, self.max_image_b64 = max_images, max_image_b64
        self.budget_fraction = PROMPT_BUDGET_FRACTION
        self.accepted_since_shrink = 0
        self.token_ratio = 1.0
        self.images: list[tuple[list, dict, str, int]] = []
        self._image_tokens: dict[int, tuple[int, str, int]] = {}

    @classmethod
    def for_client(cls, llm):
        return cls(getattr(llm, "context_tokens", None), getattr(llm, "estimate_image_tokens", None),
                   getattr(llm, "max_images", None) or MAX_IMAGES,
                   prompt_token_limit=getattr(llm, "prompt_token_limit", None))

    def register(self, content: list) -> None:
        for b in content:
            if b.get("type") == "image":
                self.images.append((content, b, "", len(b["source"]["data"])))
            elif b.get("type") == "tool_result" and isinstance(b.get("content"), list):
                label = ""
                for c in b["content"]:
                    if c.get("type") == "text":
                        label = c["text"]
                    elif c.get("type") == "image":
                        self.images.append((b["content"], c, label, len(c["source"]["data"])))

    def trim_images(self) -> int:
        """Replace the oldest images by pointers once a cap is near; how many were."""
        if len(self.images) <= self.max_images and \
                sum(n for *_, n in self.images) <= self.max_image_b64:
            return 0
        dropped = 0
        image_target = self.max_images if self.prompt_token_limit else self.max_images * 3 // 4
        while self.images and (len(self.images) > image_target
                               or sum(n for *_, n in self.images) > self.max_image_b64 * 3 // 4):
            container, block, label, _ = self.images.pop(0)
            for i, c in enumerate(container):
                if c is block:
                    container[i] = image_pointer(label)
            dropped += 1
        return dropped

    def strip_newest(self, messages: list[dict]) -> int:
        """Replace the image blocks of the newest user turn by a note; how many there were."""
        if not messages or messages[-1].get("role") != "user":
            return 0
        removed = set()

        def strip(blocks):
            for i, b in enumerate(blocks):
                if b.get("type") == "image":
                    removed.add(id(b))
                    blocks[i] = {"type": "text", "text": REFUSED_NOTE}
                elif b.get("type") == "tool_result" and isinstance(b.get("content"), list):
                    strip(b["content"])

        content = messages[-1].get("content")
        if isinstance(content, list):
            strip(content)
        self.images = [x for x in self.images if id(x[1]) not in removed]
        return len(removed)

    def image_tokens(self, block: dict) -> int:
        data = block.get("source", {}).get("data") or ""
        key = id(block)
        hit = self._image_tokens.get(key)
        if hit and hit[0] == len(data) and hit[1] == data[-64:]:
            return hit[2]
        w, h = image_size(data) or (IMAGE_LONG_SIDE, IMAGE_LONG_SIDE)
        n = int(self.image_cost(w, h)) if self.image_cost else w * h // 750
        self._image_tokens[key] = (len(data), data[-64:], n)
        return n

    def block_tokens(self, b: dict) -> float:
        kind = b.get("type")
        if kind in {"thinking", "redacted_thinking"} and id(b) in self._reasoning_cost:
            return self._reasoning_cost[id(b)]
        if kind == "image":
            return self.image_tokens(b)
        if kind == "tool_result":
            c = b.get("content")
            if isinstance(c, str):
                return len(c) / CHARS_PER_TOKEN
            return sum(self.block_tokens(x) for x in c or [])
        if kind == "tool_use":
            n = len(json.dumps(b.get("input") or {})) + len(b.get("name") or "")
            return n / CHARS_PER_TOKEN
        return len(b.get("text") or b.get("thinking") or "") / CHARS_PER_TOKEN

    def message_tokens(self, m: dict) -> float:
        c = m.get("content")
        if isinstance(c, str):
            return len(c) / CHARS_PER_TOKEN
        return sum(self.block_tokens(b) for b in c or [])

    def estimate(self, system: list[dict], tools: list[dict], messages: list[dict]) -> int:
        """The request's size in tokens: chars / 3 for text, image_cost for images."""
        # Pi may return a short visible summary of thousands of billed thinking tokens.
        self._reasoning_cost.clear()
        if self.prompt_token_limit:
            for msg in messages:
                reasoning = (msg.get("_pi_native") or {}).get("usage", {}).get("reasoning") or 0
                if not reasoning:
                    continue
                blocks = [b for b in msg["content"] if isinstance(b, dict)
                          and b.get("type") in {"thinking", "redacted_thinking"}
                          and b.get("thinking") != REASONING_ELIDED]
                if blocks:
                    native = msg["_pi_native"]["content"]
                    count = sum(x["type"] == "thinking" for x in native)
                    for b in blocks:
                        self._reasoning_cost[id(b)] = reasoning / max(1, count)
        fixed = sum(len(b.get("text") or "") for b in system) + len(json.dumps(tools))
        return round(fixed / CHARS_PER_TOKEN + sum(self.message_tokens(m) for m in messages))

    def calibrate(self, estimated: int, actual: int | None, overflow: bool = False) -> None:
        """Learn the server/estimate ratio from a reply's prompt tokens or an overflow's count."""
        if not ((self.prompt_token_limit or self.context_tokens) and estimated and actual):
            return
        ratio = actual / estimated
        self.token_ratio = max(self.token_ratio, ratio) if overflow else max(1.0, ratio)

    def shrink(self) -> None:
        self.budget_fraction *= OVERFLOW_SHRINK
        self.accepted_since_shrink = 0

    def accepted(self) -> None:
        """An accepted reply: after RESTORE_AFTER of them, undo one shrink step."""
        if self.budget_fraction >= PROMPT_BUDGET_FRACTION:
            return
        self.accepted_since_shrink += 1
        if self.accepted_since_shrink >= RESTORE_AFTER:
            self.budget_fraction = min(PROMPT_BUDGET_FRACTION, self.budget_fraction / OVERFLOW_SHRINK)
            self.accepted_since_shrink = 0

    @property
    def budget(self) -> float:
        window = self.context_tokens or float("inf")
        base = min(window, self.prompt_token_limit * PROMPT_TARGET / PROMPT_BUDGET_FRACTION
                   if self.prompt_token_limit else window)
        return self.budget_fraction * base

    def size_related(self, estimated: int) -> bool:
        """Whether a pre-first-byte timeout at this estimate may be the prompt's size."""
        return not self.prompt_token_limit or estimated >= SIZE_TIMEOUT_SHARE * self.prompt_token_limit

    def shrink_request(self, estimated: int) -> None:
        self.budget_fraction *= OVERFLOW_SHRINK * min(1.0, estimated / self.budget)
        self.accepted_since_shrink = 0

    def fit(self, system: list[dict], tools: list[dict], messages: list[dict]) -> dict | None:
        """Elide old context, stage by stage and oldest first, until the request fits
        budget_fraction of the window; the first user message and the newest KEEP_NEWEST messages
        are never touched."""
        if not (self.context_tokens or self.prompt_token_limit):
            return None
        budget = self.budget
        ratio = self.token_ratio
        before = total = self.estimate(system, tools, messages) * ratio
        if total <= budget:
            return None
        old = messages[1:max(1, len(messages) - KEEP_NEWEST)]

        def blocks(role):
            for m in old:
                if m.get("role") == role and isinstance(m.get("content"), list):
                    yield m["content"]

        def results():
            for cont in blocks("user"):
                for i, r in enumerate(cont):
                    if r.get("type") == "tool_result" and isinstance(r.get("content"), list):
                        yield cont, i, r

        def thinking():
            for cont in blocks("assistant"):
                for i, b in enumerate(cont):
                    if self.prompt_token_limit and b.get("type") in {"thinking", "redacted_thinking"}:
                        yield cont, i, {"type": "text", "text": REASONING_ELIDED}
                    elif b.get("type") == "thinking":
                        yield cont, i, {**b, "thinking": REASONING_ELIDED}

        def tool_text():
            for _, _, r in results():
                for i, b in enumerate(r["content"]):
                    t = b.get("text") or ""
                    if b.get("type") == "text" and len(t) > LONG_TEXT:
                        yield r["content"], i, {**b, "text": shorten(t, KEEP_TEXT)}

        def tool_input():
            for cont in blocks("assistant"):
                for i, b in enumerate(cont):
                    changed = [False]
                    if b.get("type") == "tool_use":
                        inp = shorten_input(b.get("input"), changed)
                        if changed[0]:
                            yield cont, i, {**b, "input": inp}

        def assistant_text():
            for cont in blocks("assistant"):
                for i, b in enumerate(cont):
                    t = b.get("text") or ""
                    if b.get("type") == "text" and len(t) > LONG_TEXT:
                        yield cont, i, {**b, "text": shorten(t, KEEP_TEXT)}

        def images():
            for top in blocks("user"):
                for cont in [top] + [r["content"] for r in top if r.get("type") == "tool_result"
                                     and isinstance(r.get("content"), list)]:
                    label = ""
                    for i, b in enumerate(cont):
                        if b.get("type") == "text":
                            label = b.get("text") or ""
                        elif b.get("type") == "image":
                            yield cont, i, image_pointer(label)

        def whole_results():
            for cont, i, r in results():
                yield cont, i, {**r, "content": [{"type": "text", "text": RESULT_ELIDED}]}

        def image_ids(b):
            if b.get("type") == "image":
                return {id(b)}
            if isinstance(b.get("content"), list):
                return set().union(*(image_ids(x) for x in b["content"]))
            return set()

        stages = dict(zip(STAGES, (thinking, tool_text, tool_input, assistant_text, images,
                                   whole_results)))
        counts = dict.fromkeys(STAGES, 0)
        dropped: set[int] = set()
        order = ("images", "tool_text", "thinking", "tool_input", "assistant_text", "tool_results"
                 ) if self.prompt_token_limit else STAGES
        for name in order:
            if total <= budget:
                break
            for cont, i, repl in stages[name]():
                gain = (self.block_tokens(cont[i]) - self.block_tokens(repl)) * ratio
                if gain <= 0:
                    continue
                dropped |= image_ids(cont[i])
                cont[i] = repl
                total -= gain
                counts[name] += 1
                if total <= budget:
                    break
        # Even fully shortened calls accumulate identifiers, code and placeholders.
        # At the endpoint hard limit, retire only complete old tool exchanges.
        # Never split a multi-call turn, remove user instructions or touch the tail.
        if self.prompt_token_limit and total > self.prompt_token_limit:
            removed = set()
            for i in range(0, len(old) - 1, 2):
                reply, results_msg = old[i:i + 2]
                calls, answers = reply.get("content"), results_msg.get("content")
                if (reply.get("role") != "assistant" or results_msg.get("role") != "user"
                        or not isinstance(calls, list) or not isinstance(answers, list) or not answers):
                    continue
                ids = [b.get("id") for b in calls if b.get("type") == "tool_use"]
                if (not all(ids) or any(b.get("type") != "tool_result" for b in answers)
                        or ids != [b.get("tool_use_id") for b in answers]):
                    continue
                removed.update((i + 1, i + 2))
                dropped |= image_ids(results_msg)
                total -= (self.message_tokens(reply) + self.message_tokens(results_msg)) * ratio
                if total <= budget:
                    break
            if removed:
                messages[:] = [m for i, m in enumerate(messages) if i not in removed]
                counts["retired_exchanges"] = len(removed) // 2
        if dropped:
            self.images = [x for x in self.images if id(x[1]) not in dropped]
            for k in dropped:
                self._image_tokens.pop(k, None)
        after = self.estimate(system, tools, messages) * ratio
        return {**counts, "tokens_before": round(before), "tokens_after": round(after),
                "budget_tokens": round(budget), "fraction": round(self.budget_fraction, 4),
                "token_ratio": round(ratio, 3), "context_tokens": self.context_tokens,
                "fits": after <= budget}


OVERFLOW_RETRIES = 3


def call_model_fitting(agent, *, resume: bool = False):
    """call_model_recovering on a fitted context; on ContextOverflow shrink the budget and
    retry, OVERFLOW_RETRIES times at most."""
    turn_number = agent.turn + 1
    resizing = False
    for attempt in range(OVERFLOW_RETRIES + 1):
        # Legacy transient retries preserve their payload. Endpoint limits also apply on restore.
        trim = None if resume and attempt == 0 and not agent.ctx.prompt_token_limit else agent.ctx.fit(
            agent.system, agent.tools, agent.messages)
        if trim is not None:
            agent.ev("agent.context.trim", {"turn": agent.turn + 1, **trim})
            # Over the trim target but under the endpoint's own limit is still sendable.
            if agent.ctx.prompt_token_limit and trim["tokens_after"] > agent.ctx.prompt_token_limit:
                raise PromptSizeError("protected recent turns exceed the endpoint prompt budget")
        raw = agent.ctx.estimate(agent.system, agent.tools, agent.messages) \
            if agent.ctx.context_tokens or agent.ctx.prompt_token_limit else 0
        try:
            turn = agent.call_model_recovering()
        except PromptSizeError as e:
            if resizing:
                agent.ev("agent.context.shrink_result", {"turn": turn_number, "result": "timeout",
                                                         "attempt": attempt, "status": e.status})
            before = round(raw * agent.ctx.token_ratio)
            if before and not agent.ctx.size_related(before):
                agent.ev("agent.context.shrink", {"turn": turn_number, "attempt": attempt + 1,
                        "status": e.status, "tokens_before": before, "result": "relay_fault"})
                raise LLMError(str(e), status=e.status, body=e.body, attempts=e.attempts,
                               timeout=True, transient=True,
                               classification="relay_timeout_small_prompt") from e
            if attempt == OVERFLOW_RETRIES or not before:
                raise
            agent.ctx.shrink_request(before)
            change = agent.ctx.fit(agent.system, agent.tools, agent.messages)
            fits = change and change["tokens_after"] <= agent.ctx.prompt_token_limit \
                and change["tokens_after"] < before if agent.ctx.prompt_token_limit else \
                change and change["fits"] and change["tokens_after"] < before
            agent.ev("agent.context.shrink", {"turn": agent.turn + 1, "attempt": attempt + 1,
                    "status": e.status, "tokens_before": before,
                    "tokens_after": change["tokens_after"] if change else before,
                    "budget_tokens": round(agent.ctx.budget), "result": "retry" if fits else "cannot_fit"})
            if not fits:
                raise
            resizing = True
            continue
        except ContextOverflow as e:
            if not agent.ctx.context_tokens:
                raise
            agent.ctx.calibrate(raw, e.prompt_tokens, overflow=True)
            last = attempt == OVERFLOW_RETRIES
            frac = agent.ctx.budget_fraction
            agent.llm_error(e, False, context_overflow=True, prompt_tokens=e.prompt_tokens,
                           estimated_tokens=agent.ctx.estimate(agent.system, agent.tools,
                                                              agent.messages),
                           fraction=round(frac, 4),
                           recovery="none left" if last else
                           f"budget fraction to {frac * 0.8:.4f}; retrying")
            if last:
                raise
            agent.ctx.shrink()
            continue
        except LLMError as e:
            if resizing:
                agent.ev("agent.context.shrink_result", {"turn": turn_number, "attempt": attempt,
                                                         "result": "error", "status": e.status})
            raise
        if resizing:
            agent.ev("agent.context.shrink_result", {"turn": turn_number, "attempt": attempt,
                                                     "result": "accepted"})
        agent.ctx.calibrate(raw, agent.prompt_tokens(turn.usage))
        agent.ctx.accepted()
        return turn
    raise AssertionError("unreachable")
