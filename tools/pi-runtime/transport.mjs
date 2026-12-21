// Observe transport structure and bounded error metadata, without retaining model content.
import { createHash } from "node:crypto";
import { providerError, providerErrorMessage } from "./provider-errors.mjs";

const EVENTS = new Set(["response.created", "response.completed", "response.failed", "response.incomplete",
  "response.output_item.added", "response.output_item.done", "response.function_call_arguments.done",
  "response.function_call_arguments.delta", "response.output_text.delta", "response.refusal.delta",
  "message_start", "message_delta", "message_stop",
  "content_block_start", "content_block_delta", "content_block_stop", "ping", "error"]);
const MAX_EVENT = 65536;
const MAX_JSON = 8 * 1024 * 1024;

export function observeResponse(response, emit, { secrets = [], api = "", onFirstByte, onReadError } = {}) {
  const started = performance.now();
  const responses = api === "openai-responses";
  // The final Responses event repeats the complete output, including opaque items.
  const maxEvent = responses ? MAX_JSON : MAX_EVENT;
  const finishedCalls = new Map();
  const hash = createHash("sha256");
  const decoder = new TextDecoder();
  const events = {}, dataTypes = {}, partialUsage = {};
  const isSse = response.headers.get("content-type")?.includes("text/event-stream");
  const isJson = response.headers.get("content-type")?.includes("json");
  let bytes = 0, chunks = 0, line = "", dropping = false, oversizedLines = 0;
  let done = false, firstByteMs = null, afterCR = false, partialLine = false;
  let event = "", data = [], dataSize = 0, eventOversized = false, json = "";
  let errorInfo = null;
  let terminal = false, malformed = false, badToolJson = false;
  const toolJson = new Map();
  const count = (target, value) => {
    const key = EVENTS.has(value) ? value : "other";
    target[key] = (target[key] ?? 0) + 1;
  };
  const inspect = (value, label) => {
    if (responses) {
      const item = value?.item;
      const response = value?.response;
      if (value?.type === "response.output_item.done" && item?.type === "function_call") {
        if (!item.call_id || !item.name || finishedCalls.has(item.call_id)) badToolJson = true;
        try {
          const args = JSON.parse(item.arguments);
          if (!args || typeof args !== "object" || Array.isArray(args)) badToolJson = true;
        } catch { badToolJson = true; }
        finishedCalls.set(item.call_id, item);
      }
      if (value?.type === "response.completed" || value?.type === "response.incomplete") {
        terminal = true;
        const complete = value.type === "response.completed" && response?.status === "completed";
        const calls = (response?.output ?? []).filter(i => i.type === "function_call");
        if (!complete && (finishedCalls.size || calls.length)) badToolJson = true;
        if (calls.length !== finishedCalls.size) badToolJson = true;
        for (const call of calls) {
          const sent = finishedCalls.get(call.call_id);
          if (!sent || call.name !== sent.name || call.arguments !== sent.arguments ||
              (call.status && call.status !== "completed")) badToolJson = true;
        }
        if (value.type === "response.completed" && !complete) malformed = true;
      }
    } else if (value?.type === "message_stop" || value?.candidates?.some(c => c.finishReason)) terminal = true;
    const appendTool = (id, fragment) => {
      const text = (toolJson.get(id) ?? "") + fragment;
      if (text.length > 8 * 1024 * 1024) { badToolJson = true; toolJson.delete(id); }
      else toolJson.set(id, text);
    };
    if (value?.delta?.type === "input_json_delta") appendTool(value.index, value.delta.partial_json ?? "");
    for (const choice of value?.choices ?? []) {
      for (const call of choice.delta?.tool_calls ?? []) {
        if (call.function?.arguments) appendTool(call.index, call.function.arguments);
      }
    }
    if (terminal) {
      for (const text of toolJson.values()) {
        try { if (text.trim()) JSON.parse(text); } catch { badToolJson = true; }
      }
    }
    const info = providerError(value, label, secrets);
    if (info && (!errorInfo || (errorInfo.retryable && !info.retryable))) errorInfo = info;
    const usage = value?.response?.usage ?? value?.message?.usage ?? value?.usage;
    for (const [wire, key] of Object.entries({ input_tokens: "input", output_tokens: "output",
      cache_read_input_tokens: "cacheRead", cache_creation_input_tokens: "cacheWrite" })) {
      if (Number.isFinite(usage?.[wire]) && usage[wire] >= 0) partialUsage[key] = Math.max(partialUsage[key] ?? 0, usage[wire]);
    }
  };
  const dispatch = () => {
    if (data.length && !eventOversized) {
      try {
        if (data.join("\n") === "[DONE]") {
          if (!responses) terminal = true;
          for (const text of toolJson.values()) {
            try { if (text.trim()) JSON.parse(text); } catch { badToolJson = true; }
          }
          data = []; dataSize = 0; event = "";
          return;
        }
        const value = JSON.parse(data.join("\n"));
        count(dataTypes, value.type);
        inspect(value, event);
      } catch {
        malformed = true;
        dataTypes.unparsed = (dataTypes.unparsed ?? 0) + 1;
        // Malformed explicit error events must not become retryable truncations.
        if (event === "error") inspect({ type: "error", message: "Unparseable SSE error event" }, event);
      }
    } else if (responses && eventOversized) {
      malformed = true;
    } else if (event === "error") {
      inspect({ type: "error", message: "Empty or oversized SSE error event" }, event);
    }
    event = ""; data = []; dataSize = 0; eventOversized = false;
  };
  const consumeLine = () => {
    if (dropping) { dropping = false; line = ""; eventOversized = true; return; }
    if (!line) dispatch();
    else if (line.startsWith("event:")) { event = line.slice(6).trim(); count(events, event); }
    else if (line.startsWith("data:")) {
      const value = line.slice(5).replace(/^ /, "");
      dataSize += value.length;
      if (dataSize <= maxEvent) data.push(value);
      else eventOversized = true;
    }
    line = "";
  };
  const consume = (text) => {
    if (!isSse) { if (isJson && json.length <= MAX_JSON) json += text.slice(0, MAX_JSON + 1 - json.length); return; }
    for (const char of text) {
      if (char === "\n" && afterCR) { afterCR = false; continue; }
      afterCR = char === "\r";
      if (char === "\n" || char === "\r") { consumeLine(); continue; }
      if (dropping) continue;
      if (line.length >= maxEvent) { line = ""; dropping = true; oversizedLines++; }
      else line += char;
    }
  };
  const finish = (ending) => {
    if (done) return;
    done = true;
    consume(decoder.decode());
    partialLine = Boolean(line.length || dropping);
    // Inspect a final unterminated error for diagnosis, without accepting a reply.
    if (isSse) { if (partialLine) consumeLine(); dispatch(); }
    else if (isJson) {
      try {
        if (json.length > MAX_JSON) throw new Error("oversized JSON");
        inspect(JSON.parse(json), "");
      } catch { malformed = true; }
    }
    emit({ ending, bytes, chunks, sha256: hash.digest("hex"),
      content_type: isSse ? "sse" : "other", events, data_types: dataTypes,
      partial_line: partialLine, oversized_lines: oversizedLines,
      ...(errorInfo ? { provider_error: errorInfo, partial_usage: partialUsage } : {}),
      first_byte_ms: firstByteMs, duration_ms: Math.round(performance.now() - started) });
  };
  if (!response.body) { finish("no_body"); return response; }
  const reader = response.body.getReader();
  const body = new ReadableStream({
    async pull(controller) {
      try {
        const item = await reader.read();
        if (item.done) {
          finish("eof");
          if (isSse && errorInfo) controller.error(new Error(providerErrorMessage(errorInfo)));
          else if (malformed || badToolJson || (isSse && api && !terminal)) {
            controller.error(new Error("incomplete reply: invalid JSON or missing terminal event"));
          } else controller.close();
          return;
        }
        if (!chunks) onFirstByte?.();
        firstByteMs ??= Math.round(performance.now() - started);
        bytes += item.value.byteLength; chunks++;
        hash.update(item.value);
        consume(decoder.decode(item.value, { stream: true }));
        if (!errorInfo && (malformed || (terminal && badToolJson))) {
          finish("incomplete_reply");
          controller.error(new Error("incomplete reply: invalid JSON"));
          await reader.cancel();
          return;
        }
        if (errorInfo && isSse) {
          finish("provider_error");
          // Never let an ignored error plus a tool reply execute robot actions.
          controller.error(new Error(providerErrorMessage(errorInfo)));
          await reader.cancel();
          return;
        }
        controller.enqueue(item.value);
      } catch (error) {
        onReadError?.(error);
        finish("read_error"); controller.error(error);
      }
    },
    async cancel(reason) { finish("cancelled"); await reader.cancel(reason); },
  });
  return new Response(body, { status: response.status, statusText: response.statusText,
    headers: response.headers });
}
