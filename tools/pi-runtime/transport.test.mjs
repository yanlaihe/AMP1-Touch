import test from "node:test";
import assert from "node:assert/strict";
import http from "node:http";
import { spawn } from "node:child_process";
import { createInterface } from "node:readline";
import { observeResponse } from "./transport.mjs";
import { canRetryStream, recoveryDecision } from "./recovery.mjs";

function sse(complete) {
  const events = [
    { type: "message_start", message: { id: "msg_test", type: "message", role: "assistant",
      model: "mock-opus", content: [], stop_reason: null, usage: { input_tokens: 10, output_tokens: 0 } } },
    { type: "content_block_start", index: 0, content_block: { type: "tool_use", id: "tool_same",
      name: "python", input: {} } },
    { type: "content_block_delta", index: 0, delta: { type: "input_json_delta", partial_json: '{"code":"private-sentinel"}' } },
    { type: "content_block_stop", index: 0 },
    { type: "message_delta", delta: { stop_reason: "tool_use", stop_sequence: null }, usage: { output_tokens: 10 } },
  ];
  if (complete) events.push({ type: "message_stop" });
  return events.map(e => `event: ${e.type}\ndata: ${JSON.stringify(e)}\n\n`).join("");
}

// Socket fixtures require an environment allowing listen(127.0.0.1) and npm ci.
async function fixture(t, handler, turnPatch = {}, responses = false) {
  const bodies = [];
  const server = http.createServer(async (req, res) => {
    let body = "";
    for await (const chunk of req) body += chunk;
    bodies.push(body);
    handler(res, bodies.length, req.url);
  });
  await new Promise(resolve => server.listen(0, "127.0.0.1", resolve));
  const child = spawn(process.execPath, [new URL("./worker.mjs", import.meta.url).pathname],
    { stdio: ["pipe", "pipe", "pipe"] });
  const frames = [], waiting = [];
  let stderr = "";
  child.stderr.on("data", c => stderr += c);
  const lines = createInterface({ input: child.stdout });
  lines.on("line", l => { const f = JSON.parse(l); frames.push(f); waiting.shift()?.(); });
  t.after(() => { child.kill(); server.closeAllConnections(); server.close(); lines.close(); });
  let cursor = 0;
  async function next() {
    if (cursor === frames.length) {
      await new Promise((resolve, reject) => {
        const timer = setTimeout(() => reject(new Error("worker timed out: " + stderr)), 8000);
        waiting.push(() => { clearTimeout(timer); resolve(); });
      });
    }
    return frames[cursor++];
  }
  const send = f => child.stdin.write(JSON.stringify(f) + "\n");
  send({ type: "init", model: { id: "mock-opus", name: "mock", api: responses ? "openai-responses" : "anthropic-messages",
    provider: responses ? "openai" : "anthropic", baseUrl: `http://127.0.0.1:${server.address().port}`,
    contextWindow: 200000, maxTokens: 1024, input: ["text", "image"], reasoning: responses, compat: {supportsStrictMode: responses},
    cost: { input: 0, output: 0, cacheRead: 0, cacheWrite: 0 } }, thinking: responses ? "high" : "off",
    apiKey: "test-only-key", apiKeyHeader: responses ? "authorization" : "x-api-key", headers: {}, costHeader: null });
  assert.equal((await next()).type, "ready");
  const turn = { type: "turn", system: [], tools: [{ name: "python", description: "persistent Python",
    input_schema: { type: "object", properties: { code: { type: "string" } }, required: ["code"] } }],
    messages: [{ role: "user", content: [{ type: "text", text: "Execute once" }] }],
    timeout_ms: 10000, ends_at_amp_deadline: false, cost_left: null, ...turnPatch };
  send(turn);
  return { next, send, frames, bodies, turn, child };
}

test("terminal pre-acceptance error leaves worker ready for the same turn", async t => {
  const f = await fixture(t, (res, n) => {
    res.writeHead(200, { "content-type": "text/event-stream" });
    res.end(sse(n > 3));
  });
  for (;;) {
    const event = await f.next();
    assert.notEqual(event.type, "assistant");
    assert.notEqual(event.type, "tool");
    assert.notEqual(event.type, "fatal");
    if (event.type === "error") break;
  }
  assert.equal(f.bodies.length, 3);
  f.send(f.turn);
  for (;;) {
    const event = await f.next();
    if (event.type === "tool") f.send({ type: "tool_result", id: event.id,
      content: [{ type: "text", text: "executed once" }], is_error: false });
    if (event.type === "fatal" || event.type === "error") assert.fail(JSON.stringify(event));
    if (event.type === "done") break;
  }
  assert.equal(f.bodies.length, 4);
  assert.ok(f.bodies.every(body => body === f.bodies[0]));
  assert.equal(f.frames.filter(event => event.type === "assistant").length, 1);
  assert.equal(f.frames.filter(event => event.type === "tool").length, 1);
});

test("truncated tool reply is discarded; retry executes exactly once with identical history", async t => {
  const f = await fixture(t, (res, n) => { res.writeHead(200, { "content-type": "text/event-stream", "request-id": `req${n}` }); res.end(sse(n > 1)); });
  for (;;) {
    const e = await f.next();
    if (e.type === "tool") f.send({ type: "tool_result", id: e.id, content: [{ type: "text", text: "executed" }], is_error: false });
    if (e.type === "error" || e.type === "fatal") assert.fail(JSON.stringify(e));
    if (e.type === "done") break;
  }
  assert.equal(f.bodies.length, 2);
  assert.equal(f.bodies[0], f.bodies[1]);
  assert.equal(f.frames.filter(x => x.type === "tool").length, 1);
  assert.equal(f.frames.filter(x => x.type === "assistant").length, 1);
  const streams = f.frames.filter(x => x.type === "stream");
  assert.equal(streams[0].ending, "eof");
  assert.equal(streams[0].data_types.message_stop, undefined);
  assert.equal(streams[1].data_types.message_stop, 1);
  assert.ok(!JSON.stringify(streams).includes("private-sentinel"));
  assert.equal(f.frames.find(x => x.type === "retry").reason, "incomplete_stream");
});

test("persistent truncation is capped at three attempts and executes no tools", async t => {
  const f = await fixture(t, res => { res.writeHead(200, { "content-type": "text/event-stream" }); res.end(sse(false)); });
  while ((await f.next()).type !== "error") {}
  assert.equal(f.bodies.length, 3);
  assert.equal(f.frames.filter(x => x.type === "retry").length, 2);
  assert.equal(f.frames.filter(x => ["tool", "assistant"].includes(x.type)).length, 0);
  assert.equal(f.frames.filter(x => x.type === "stream_failure").at(-1).will_retry, false);
});

test("HTTP 400 is not retried", async t => {
  const f = await fixture(t, res => { res.writeHead(400, { "content-type": "application/json" }); res.end('{"type":"error","error":{"type":"invalid_request_error","message":"bad request"}}'); });
  while ((await f.next()).type !== "error") {}
  assert.equal(f.bodies.length, 1);
});

test("uncertain tool acknowledgement fails without replay", async t => {
  const f = await fixture(t, res => { res.writeHead(200, { "content-type": "text/event-stream" }); res.end(sse(true)); });
  for (;;) {
    const e = await f.next();
    if (e.type === "tool") { f.send({ type: "wrong_receipt", id: e.id }); break; }
  }
  for (;;) {
    const e = await f.next();
    if (["done", "fatal", "error"].includes(e.type)) { assert.equal(e.type, "fatal"); break; }
  }
  assert.equal(f.bodies.length, 1);
  assert.equal(f.frames.filter(x => x.type === "tool").length, 1);
});

test("SDK HTTP retries and incomplete-stream retries share the three-attempt cap", async t => {
  const f = await fixture(t, (res, n) => {
    if (n === 1) { res.writeHead(503, { "content-type": "application/json" }); res.end('{"type":"error","error":{"type":"api_error","message":"busy"}}'); }
    else { res.writeHead(200, { "content-type": "text/event-stream" }); res.end(sse(false)); }
  });
  while ((await f.next()).type !== "error") {}
  assert.equal(f.bodies.length, 3);
  assert.equal(f.frames.filter(x => x.type === "tool").length, 0);
});

test("retry guard rejects accepted tools, expired deadlines, cancellation and non-transient errors", () => {
  const base = { error: "Anthropic stream ended before message_stop", status: 200,
    attempts: 1, accepted: false, invoked: 0, aborted: false, remainingMs: 10000 };
  assert.equal(canRetryStream(base), true);
  for (const patch of [{ accepted: true }, { invoked: 1 }, { attempts: 3 }, { aborted: true },
    { remainingMs: 1000 }, { error: "invalid signature" }, { status: 403 }]) {
    assert.equal(canRetryStream({ ...base, ...patch }), false);
  }
});

test("observer preserves bytes and reports read failures without logging raw content", async () => {
  const diagnostics = [];
  const raw = sse(true).replaceAll("\n", "\r\n");
  const response = observeResponse(new Response(raw, { headers: { "content-type": "text/event-stream" } }), d => diagnostics.push(d));
  assert.equal(await response.text(), raw);
  assert.equal(diagnostics[0].data_types.message_stop, 1);
  assert.ok(!JSON.stringify(diagnostics).includes("private-sentinel"));
  const failure = observeResponse(new Response(new ReadableStream({ pull(c) { c.error(new Error("secret-value")); } })), d => diagnostics.push(d));
  await assert.rejects(failure.text());
  assert.equal(diagnostics.at(-1).ending, "read_error");
  assert.ok(!JSON.stringify(diagnostics).includes("secret-value"));
});

test("recovery policy is configurable, fail-closed, and reports why it stopped", () => {
  const state = { error: "Anthropic stream ended before message_stop", status: 200, attempts: 1, accepted: false, invoked: 0, aborted: false, remainingMs: 10000 };
  assert.equal(recoveryDecision({ ...state, uncertain: true }).retry, false);
  assert.equal(recoveryDecision(state, { maxAttempts: 1, delayMs: 0, reserveMs: 500 }).reason, "attempt_limit");
  assert.equal(recoveryDecision({ ...state, remainingMs: NaN }).retry, false);
  assert.throws(() => recoveryDecision(state, { maxAttempts: Infinity, delayMs: 0, reserveMs: 0 }));
});

function errorSse(error, label = "", newline = "\n") {
  return `${label ? `event: ${label}${newline}` : ""}data: ${JSON.stringify({ type: "error", error })}${newline}${newline}`;
}
async function terminal(f) {
  for (;;) {
    const e = await f.next();
    assert.notEqual(e.type, "tool", "failed provider replies must not execute robot tools");
    if (["error", "fatal", "done"].includes(e.type)) return e;
  }
}

for (const [name, details, classification] of [
  ["refusal", { type: "invalid_request_error", category: "reasoning_extraction", message: "request blocked" }, "nonretryable_provider_error"],
  ["billing", { type: "api_error", message: "insufficient balance" }, "nonretryable_provider_error"],
  ["auth", { type: "authentication_error", message: "invalid API key" }, "nonretryable_provider_error"],
  ["unknown", { type: "mystery_error", message: "socket hang up" }, "unknown_provider_error"],
]) {
  test(`unlabeled ${name} error preserves details and never retries`, async t => {
    const f = await fixture(t, res => {
      res.writeHead(200, { "content-type": "text/event-stream", "request-id": "req-error" });
      res.end(sse(false) + errorSse(details));
    });
    const e = await terminal(f);
    assert.equal(e.type, "error");
    assert.equal(e.request_id, "req-error");
    assert.equal(e.provider_error.classification, classification);
    assert.equal(e.provider_error.message, details.message);
    assert.equal(e.provider_error.category, details.category);
    assert.equal(e.partial_usage.input, 10);
    assert.equal(f.bodies.length, 1);
    assert.equal(f.frames.filter(x => x.type === "assistant").length, 0);
    assert.equal(f.frames.find(x => x.type === "stream").data_types.error, 1);
    assert.equal(f.frames.find(x => x.type === "stream_failure").will_retry, false);
  });
}

for (const complete of [false, true]) test(`standard refusal retains stop_details (complete=${complete})`, async t => {
  const details = { type: "refusal", category: "reasoning_extraction", explanation: "request blocked" };
  const f = await fixture(t, res => {
    res.writeHead(200, { "content-type": "text/event-stream" });
    res.end(sse(false) + `event: message_delta\ndata: ${JSON.stringify({ type: "message_delta",
      delta: { stop_reason: "refusal", stop_details: details }, usage: { output_tokens: 12 } })}\n\n` +
      (complete ? 'event: message_stop\ndata: {"type":"message_stop"}\n\n' : ""));
  });
  const e = await terminal(f);
  assert.deepEqual(e.provider_error.stop_details, details);
  assert.equal(e.provider_error.stop_reason, "refusal");
  assert.equal(e.partial_usage.output, 12);
  assert.equal(f.bodies.length, 1);
});

test("explicit transient SSE errors recover within the shared attempt cap", async t => {
  const f = await fixture(t, res => {
    res.writeHead(200, { "content-type": "text/event-stream" });
    res.end(errorSse({ type: "overloaded_error", message: "busy" }));
  });
  const e = await terminal(f);
  assert.equal(e.provider_error.type, "overloaded_error");
  assert.equal(f.bodies.length, 3);
  assert.equal(f.frames.filter(x => x.type === "retry").length, 2);
  assert.equal(f.frames.find(x => x.type === "retry").reason, "transient_provider_error");
});

test("a transient error followed by success executes only the successful tool", async t => {
  const f = await fixture(t, (res, n) => {
    res.writeHead(200, { "content-type": "text/event-stream" });
    res.end(n === 1 ? errorSse({ type: "api_error", message: "temporary server error" }) : sse(true));
  });
  for (;;) {
    const e = await f.next();
    if (e.type === "tool") f.send({ type: "tool_result", id: e.id, content: [{ type: "text", text: "executed" }], is_error: false });
    if (["error", "fatal"].includes(e.type)) assert.fail(JSON.stringify(e));
    if (e.type === "done") break;
  }
  assert.equal(f.bodies.length, 2);
  assert.equal(f.frames.filter(x => x.type === "tool").length, 1);
});

test("HTTP 503 with a billing error cannot be retried by the SDK", async t => {
  const f = await fixture(t, res => {
    res.writeHead(503, { "content-type": "application/json" });
    res.end(JSON.stringify({ type: "error", error: { type: "api_error", message: "insufficient balance" } }));
  });
  const e = await terminal(f);
  assert.equal(e.provider_error.classification, "nonretryable_provider_error");
  assert.equal(f.bodies.length, 1);
});

test("error parsing handles multiline SSE, split UTF-8/CRLF, and redacts bounded metadata", async () => {
  const diagnostics = [];
  const raw = 'event: error\r\ndata: {"type":"error",\r\ndata: "error":{"type":"invalid_request_error",' +
    '"category":"reasoning_extraction","message":"错误 test-only-key Bearer abcdef sk-secretvalue",' +
    '"explanation":"' + 'x'.repeat(3000) + '","prompt":"DO_NOT_LOG","thinking":"DO_NOT_LOG"}}\r\n\r\n';
  const bytes = new TextEncoder().encode(raw);
  let index = 0;
  const response = observeResponse(new Response(new ReadableStream({ pull(c) {
    if (index === bytes.length) c.close(); else c.enqueue(bytes.slice(index, ++index));
  } }), { headers: { "content-type": "text/event-stream" } }), d => diagnostics.push(d), { secrets: ["test-only-key"] });
  await assert.rejects(response.text(), /Provider error/);
  const d = diagnostics[0];
  assert.equal(d.data_types.error, 1);
  assert.equal(d.events.error, 1);
  assert.match(d.provider_error.message, /错误/);
  assert.equal(d.provider_error.explanation.length, 2048);
  assert.ok(!JSON.stringify(d).match(/test-only-key|abcdef|sk-secretvalue|DO_NOT_LOG/));
});

test("unterminated and malformed explicit errors fail closed", async () => {
  for (const raw of [
    errorSse({ type: "authentication_error", message: "denied" }).trimEnd(),
    "event: error\ndata: invalid-json\n\n",
    "event: error\ndata: " + "x".repeat(70000) + "\n\n",
  ]) {
    const diagnostics = [];
    const r = observeResponse(new Response(raw, { headers: { "content-type": "text/event-stream" } }), d => diagnostics.push(d));
    await assert.rejects(r.text());
    assert.equal(diagnostics[0].provider_error.retryable, false);
  }
});


test("a fresh worker restores accepted native history and tool names after a crash", async t => {
  const first = await fixture(t, res => {
    res.writeHead(200, { "content-type": "text/event-stream" }); res.end(sse(true));
  });
  let accepted;
  for (;;) {
    const event = await first.next();
    if (event.type === "assistant") accepted = event;
    if (event.type === "tool") first.send({ type: "tool_result", id: event.id,
      content: [{ type: "text", text: "already executed" }], is_error: false });
    if (["error", "fatal"].includes(event.type)) assert.fail(JSON.stringify(event));
    if (event.type === "done") break;
  }
  assert.ok(accepted.native);
  first.child.kill();
  const second = await fixture(t, res => {
    res.writeHead(200, { "content-type": "text/event-stream" });
    res.end(sse(true).replaceAll("tool_same", "tool_next"));
  }, { messages: [...first.turn.messages,
    { role: "assistant", content: accepted.content, _pi_native: accepted.native },
    { role: "user", content: [{ type: "tool_result", tool_use_id: "tool_same",
      content: [{ type: "text", text: "already executed" }], is_error: false }] }],
  });
  for (;;) {
    const event = await second.next();
    if (event.type === "tool") {
      assert.equal(event.id, "tool_next");
      second.send({ type: "tool_result", id: event.id, content: [], is_error: false });
    }
    if (["error", "fatal"].includes(event.type)) assert.fail(JSON.stringify(event));
    if (event.type === "done") break;
  }
  assert.equal(second.bodies.length, 1);
  assert.ok(second.bodies[0].includes("already executed"));
});

test("C2 delegates gateway connection refusal to the outer retry budget", async t => {
  const f = await fixture(t, res => {
    res.writeHead(200, { "content-type": "text/event-stream" });
    res.end(errorSse({ type: "upstream_error", message: "Connection refusal from gateway" }));
  }, { max_attempts: 1 });
  const result = await terminal(f);
  assert.equal(result.provider_error.classification, "transient_provider_error");
  assert.equal(result.provider_error.retryable, true);
  assert.equal(f.bodies.length, 1);
});

const reasoningItem = {type:"reasoning", id:"rs_1", summary:[], encrypted_content:"opaque-test"};
const functionItem = {type:"function_call", id:"fc_1", call_id:"call_1", name:"python",
  arguments:'{"code":"mock"}', status:"completed"};
const messageItem = {type:"message", id:"msg_1", role:"assistant", status:"completed",
  content:[{type:"output_text",text:"OK",annotations:[]}]};
function responseEvents(items, terminal="completed") {
  const response = {id:"resp_1", status:terminal, output:items,
    usage:{input_tokens:60, input_tokens_details:{cached_tokens:10},
      output_tokens:22, output_tokens_details:{reasoning_tokens:5}, total_tokens:82}};
  const events = [{type:"response.created",response:{id:"resp_1",status:"in_progress"}}];
  for (const [index,item] of items.entries()) {
    events.push({type:"response.output_item.added",output_index:index,item:{...item,status:"in_progress"}});
    events.push({type:"response.output_item.done",output_index:index,item});
  }
  if (terminal) events.push({type:"response."+terminal,response});
  return events;
}
function respond(res,events) {
  res.writeHead(200, {"content-type":"text/event-stream"});
  for (const e of events) res.write("event: "+e.type+"\ndata: "+JSON.stringify(e)+"\n\n");
  res.end("data: [DONE]\n\n");
}
test("Responses preserves image tool results, call IDs, opaque items and usage across turns", async t => {
  const paths=[];
  const f=await fixture(t,(res,n,path)=>{
    paths.push(path);
    respond(res,responseEvents(n===1?[reasoningItem,functionItem]:[messageItem]));
  },{max_attempts:1},true);
  const result=[{type:"text",text:"image"}, {type:"image",source:{type:"base64",media_type:"image/png",data:"YWJj"}}];
  let tools=0, first;
  for (let n=0;n<2;n++) {
    for (;;) {
      const e=await f.next();
      if (e.type==="assistant") {
        assert.equal(e.usage.input,50);
        assert.equal(e.usage.cacheRead,10);
        assert.equal(e.usage.reasoning,5);
        if (!n) first=e;
        else assert.equal(e.content.at(-1).text,"OK");
      }
      if (e.type==="tool") {
        tools++;
        assert.equal(e.id,"call_1|fc_1");
        f.send({type:"tool_result",id:e.id,content:result,is_error:false});
      }
      if (["fatal","error"].includes(e.type)) assert.fail(JSON.stringify(e));
      if (e.type==="done") break;
    }
    if (!n) f.send({...f.turn,messages:[...f.turn.messages,
      {role:"assistant",content:first.content,_pi_native:first.native},
      {role:"user",content:[{type:"tool_result",tool_use_id:"call_1|fc_1",content:result,is_error:false}]}]});
  }
  assert.equal(tools,1);
  assert.deepEqual(paths,["/responses","/responses"]);
  const body=JSON.parse(f.bodies[1]);
  assert.equal(body.store,false);
  assert.equal(body.reasoning.effort,"high");
  assert.equal(body.stream,true);
  assert.equal(body.tools[0].strict,false);
  assert.ok(body.input.some(i=>i.encrypted_content==="opaque-test"));
  assert.ok(body.input.some(i=>i.type==="function_call"&&i.call_id==="call_1"));
  assert.ok(body.input.some(i=>i.type==="function_call_output"&&i.call_id==="call_1"));
  assert.match(JSON.stringify(body.input),/input_image/);
});
for (const [name,events] of [
  ["truncated",responseEvents([functionItem],"")],
  ["bad JSON",responseEvents([{...functionItem,arguments:'{"code":'}])],
  ["refusal",responseEvents([{...messageItem,content:[{type:"refusal",refusal:"denied"}]}])],
  ["incomplete call",responseEvents([functionItem],"incomplete")],
  ["failed",[{type:"response.failed",response:{status:"failed",error:{code:"content_filter",message:"blocked"}}}]],
]) test("Responses rejects "+name+" without executing tools",async t=>{
  const f=await fixture(t,res=>respond(res,events),{max_attempts:1},true);
  const e=await terminal(f);
  assert.equal(e.type,"error");
  assert.equal(f.bodies.length,1);
  assert.equal(f.frames.some(x=>x.type==="assistant"),false);
  if (["refusal","failed"].includes(name)) assert.equal(e.provider_error.retryable,false);
});
