// Pure policy tests: no sockets, provider SDK calls, credentials or model API.
import test from "node:test";
import assert from "node:assert/strict";
import { recoveryDecision, DEFAULT_RECOVERY_POLICY } from "./recovery.mjs";

const transient = { status: 200, error: "stream ended before message_stop", attempts: 1,
  accepted: false, invoked: 0, uncertain: false, aborted: false, remainingMs: 10_000 };

test("probe attempt limit prevents any replay", () => {
  const decision = recoveryDecision(transient, { ...DEFAULT_RECOVERY_POLICY, maxAttempts: 1 });
  assert.equal(decision.retry, false);
  assert.equal(decision.reason, "attempt_limit");
});

test("ordinary Pi turns retain the default recovery limit", () => {
  assert.equal(DEFAULT_RECOVERY_POLICY.maxAttempts, 3);
  assert.equal(recoveryDecision(transient).retry, true);
  assert.equal(recoveryDecision({ ...transient, attempts: 3 }).retry, false);
});

test("accepted replies and tools are never replayed", () => {
  assert.equal(recoveryDecision({ ...transient, accepted: true }).retry, false);
  assert.equal(recoveryDecision({ ...transient, invoked: 1 }).retry, false);
});

import { providerError } from "./provider-errors.mjs";

test("relay outages seen in formal episodes are transient", () => {
  // Episodes 1-2: HTTP 502 upstream_error; hang_mugs: an untyped mid-stream relay error.
  for (const data of [
    { type: "error", error: { type: "upstream_error", message: "Upstream service temporarily unavailable" } },
    { type: "error", error: { message: "receiving stream data error" } },
  ]) {
    const info = providerError(data, "error");
    assert.equal(info.retryable, true);
    assert.equal(info.classification, "transient_provider_error");
  }
});

test("relay outages are retried with back-off only before any reply or tool", () => {
  const providerErrorInfo = { retryable: true, classification: "transient_provider_error" };
  const state = { ...transient, error: "receiving stream data error", providerError: providerErrorInfo,
                  remainingMs: 60_000 };
  assert.deepEqual(recoveryDecision(state), { retry: true, reason: "transient_provider_error", delayMs: 1000 });
  assert.equal(recoveryDecision({ ...state, attempts: 2 }).delayMs, 3000);
  assert.equal(recoveryDecision({ ...state, invoked: 1 }).retry, false);
  assert.equal(recoveryDecision({ ...state, accepted: true }).retry, false);
  assert.equal(recoveryDecision({ ...state, uncertain: true }).retry, false);
});

test("refusal, auth and billing stay non-retryable even with relay wording", () => {
  const info = providerError({ type: "error", error: { type: "upstream_error", message: "invalid API key" } }, "error");
  assert.equal(info.retryable, false);
});

test("moderation dominates transient upstream errors even on a truncated stream", () => {
  for (const data of [
    {error: {type: "upstream_error", message: "prompt was flagged"}},
    {error: {type: "api_error", code: "content_filter"}},
    {choices: [{finish_reason: "content_filter"}]},
  ]) {
    const info = providerError(data);
    assert.equal(info.classification, "nonretryable_provider_error");
    assert.equal(recoveryDecision({...transient, providerError: info}).retry, false);
  }
  assert.equal(providerError({choices: [{delta: {content: "prompt was flagged"}}]}), null);
});

test("transport wording does not turn outages into refusals or change the recorded text", () => {
  for (const message of [
    "Network policy service temporarily unavailable",
    "Routing policy service is temporarily unavailable",
    "Network policy service timed out",
    "Connection refusal from gateway",
    "TCP connection refused by proxy",
    "ECONNREFUSED",
  ]) {
    for (const type of [undefined, "upstream_error"]) {
      const info = providerError({ error: { type, message } });
      assert.equal(info.message, message);
      assert.equal(info.classification, "transient_provider_error", message);
      assert.equal(recoveryDecision({ ...transient, providerError: info }).retry, true);
    }
  }
});

test("transport wording never overrides a separate denial", () => {
  const outage = "Connection refusal from gateway";
  for (const details of [
    { code: "content_filter" }, { category: "policy_violation" }, { retryable: false },
    { type: "authentication_error" }, { code: "insufficient_quota" },
    { explanation: "prompt was flagged" }, { message: outage + ": blocked by network policy" },
    { message: "Network policy service temporarily unavailable; invalid API key" },
    { message: outage + ": provider refusal" },
  ]) {
    const info = providerError({error: {type: "upstream_error", message: outage, ...details}});
    assert.equal(info.classification, "nonretryable_provider_error");
    assert.equal(recoveryDecision({ ...transient, providerError: info }).retry, false);
  }
});
