// Drive the installed Pi SDK and the real worker over stdio. Replace fetch before importing Pi.
import assert from "node:assert/strict";
import { spawnSync } from "node:child_process";
import { existsSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import test from "node:test";

const worker = process.env.AMP_PI_WORKER ?? fileURLToPath(new URL("./worker.mjs", import.meta.url));
const installed = existsSync(path.join(path.dirname(worker), "node_modules"));

for (const [name, mock] of [
  ["524", 'return new Response("origin timeout", {status: 524, headers: {"retry-after": "120"}})'],
  ["origin_response_timeout", 'return Response.json({error_name: "origin_response_timeout"}, {status: 503})'],
  ["empty stream timeout", 'return new Response(new ReadableStream({pull(c) { c.error(new DOMException("Body timed out", "TimeoutError")); }}), {headers: {"content-type":"text/event-stream"}})'],
  ["pre-header timeout", 'throw new DOMException("Headers timed out", "TimeoutError")'],
]) {
  test(`Pi delegates ${name} without retrying the original fetch`, { skip: !installed }, () => {
    const preload = "data:text/javascript," + encodeURIComponent("globalThis.fetch = async () => {" + mock + "}");
    const settings = { type: "init", resizeOnTimeout: true, apiKey: "offline-test", thinking: "off",
      model: { id: "fixture", name: "fixture", provider: "anthropic", api: "anthropic-messages",
        baseUrl: "http://invalid.invalid", maxTokens: 64, contextWindow: 100000, input: ["text"],
        cost: { input: 0, output: 0, cacheRead: 0, cacheWrite: 0 } } };
    const turn = { type: "turn", timeout_ms: 30000, cost_left: null, system: [], tools: [],
      messages: [{ role: "user", content: [{type: "text", text: "test"}] }] };
    const result = spawnSync(process.execPath, ["--import", preload, worker], {
      input: [settings, turn].map(x => JSON.stringify(x)).join("\n") + "\n", encoding: "utf8", timeout: 10000,
    });
    assert.equal(result.status, 0, result.error?.message ?? result.stderr);
    const frames = result.stdout.trim().split("\n").map(line => JSON.parse(line));
    assert.equal(frames.filter(f => f.type === "request").length, 1);
    assert.equal(frames.at(-1).type, "error");
    assert.equal(frames.at(-1).classification, "prompt_size_timeout");
  });
}
