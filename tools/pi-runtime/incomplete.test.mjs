// Pure Response/ReadableStream fixtures: no sockets, worker dependencies or real model.
import test from "node:test";
import assert from "node:assert/strict";
import { observeResponse } from "./transport.mjs";
import { recoveryDecision } from "./recovery.mjs";
const sse = value => `data: ${JSON.stringify(value)}\n\n`;
const response = (raw, api = "anthropic-messages", type = "text/event-stream") =>
  observeResponse(new Response(raw, { headers: { "content-type": type } }), () => {}, { api });

test("missing terminal event and broken JSON fail before accepting a reply", async () => {
  for (const raw of [sse({ type: "message_start" }), 'data: {"type":',
    sse({ type: "message_start" }) + 'data: {bad}\n\n' + sse({ type: "message_stop" })]) {
    await assert.rejects(response(raw).text(), /incomplete reply/);
  }
  await assert.rejects(response('{"candidates":', "google-generative-ai", "application/json").text(), /incomplete reply/);
});

test("incomplete tool JSON is discarded even with a message_stop", async () => {
  const raw = sse({ type: "content_block_delta", index: 0,
    delta: { type: "input_json_delta", partial_json: '{"code":"act()"' } });
  await assert.rejects(response(raw + sse({ type: "message_stop" })).text(), /incomplete reply/);
  // Even at the output limit, an unfinished tool input must never be dispatched.
  const limited = raw + sse({ type: "message_delta", delta: { stop_reason: "max_tokens" } })
    + sse({ type: "message_stop" });
  await assert.rejects(response(limited).text(), /incomplete reply/);
});

test("valid Anthropic/OpenAI/Gemini completion markers preserve bytes", async () => {
  for (const [api, raw] of [
    ["anthropic-messages", sse({ type: "message_stop" })],
    ["openai-completions", 'data: [DONE]\n\n'],
    ["google-generative-ai", sse({ candidates: [{ finishReason: "STOP" }] })],
  ]) assert.equal(await response(raw, api).text(), raw);
});

test("new truncation diagnosis uses the existing bounded worker recovery policy", () => {
  const state = { error: "incomplete reply: invalid JSON", status: 200, attempts: 1,
    accepted: false, invoked: 0, remainingMs: 10000 };
  assert.equal(recoveryDecision(state).retry, true);
  for (const patch of [{ accepted: true }, { invoked: 1 }, { uncertain: true }, { attempts: 3 }])
    assert.equal(recoveryDecision({ ...state, ...patch }).retry, false);
});
