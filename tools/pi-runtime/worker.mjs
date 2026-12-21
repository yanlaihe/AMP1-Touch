// One private stdio connection to the AMP episode process. No Coding Agent filesystem tools.
import { createHash } from "node:crypto";
import { createInterface } from "node:readline";
import { isDeepStrictEqual } from "node:util";
import { setTimeout as delay } from "node:timers/promises";
import { observeResponse } from "./transport.mjs";
import { providerErrorMessage, safeErrorText } from "./provider-errors.mjs";
import { recoveryDecision, DEFAULT_RECOVERY_POLICY } from "./recovery.mjs";

import { runAgentLoopContinue } from "@earendil-works/pi-agent-core";
import {
  createInitialSystemMessage, isContextOverflow, toToolDeclaration,
} from "@earendil-works/pi-ai";

const providers = {
  "anthropic-messages": {
    load: () => import("@earendil-works/pi-ai/api/anthropic-messages"),
    keyHeader: "x-api-key",
  },
  "google-generative-ai": {
    load: () => import("@earendil-works/pi-ai/api/google-generative-ai"),
    keyHeader: "x-goog-api-key",
  },
  "openai-responses": {
    load: () => import("@earendil-works/pi-ai/api/openai-responses"),
    keyHeader: "authorization",
  },
  "openai-completions": {
    load: () => import("@earendil-works/pi-ai/api/openai-completions"),
    keyHeader: "authorization",
  },
};

const input = createInterface({ input: process.stdin, crlfDelay: Infinity, terminal: false });
const lines = input[Symbol.asyncIterator]();
const assistantHistory = new Map();
const callNames = new Map();
let sequence = 0;

async function receive() {
  const line = await lines.next();
  return line.done ? null : JSON.parse(line.value);
}

function send(frame) {
  process.stdout.write(JSON.stringify(frame) + "\n");
}

function toPiContent(blocks) {
  return blocks.map((block) => {
    if (block.type === "text") return { type: "text", text: block.text };
    if (block.type === "image" && block.source?.type === "base64") {
      return { type: "image", data: block.source.data, mimeType: block.source.media_type };
    }
    throw new Error("Unsupported AMP content block: " + block.type);
  });
}

function toAmpContent(blocks) {
  return blocks.map((block) => {
    if (block.type === "image") {
      return {
        type: "image",
        source: { type: "base64", data: block.data, media_type: block.mimeType },
      };
    }
    return { type: "text", text: block.text };
  });
}

function toAmpAssistantBlock(block) {
  switch (block.type) {
    case "toolCall":
      return { type: "tool_use", id: block.id, name: block.name, input: block.arguments };
    case "thinking":
      return block.redacted
        ? { type: "redacted_thinking", data: block.thinkingSignature }
        : {
            type: "thinking", thinking: block.thinking,
            ...(block.thinkingSignature ? { signature: block.thinkingSignature } : {}),
          };
    case "text":
      return { type: "text", text: block.text };
    default:
      throw new Error("Unsupported Pi assistant block: " + block.type);
  }
}

function restoreAssistant(message) {
  const original = message._pi_native ?? assistantHistory.get(message._backend_ref);
  if (!original) throw new Error("Missing Pi assistant history");
  const content = [];
  for (const [index, block] of message.content.entries()) {
    const native = original.content[index];
    if (!native) throw new Error("Unexpected change to AMP assistant block ordering");
    if (isDeepStrictEqual(block, toAmpAssistantBlock(native))) {
      content.push(native);
    } else if (block.type === "text") {
      // AMP's context policy clipped this text, so its original signature no longer applies.
      content.push({ type: "text", text: block.text });
    } else if (block.type === "tool_use") {
      content.push({ type: "toolCall", id: block.id, name: block.name, arguments: block.input });
    }
    // Clipped thinking cannot be paired with its original provider signature.
  }
  for (const block of content) {
    if (block.type === "toolCall") callNames.set(block.id, block.name);
  }
  return { ...original, content };
}

function transcript(system, messages, tools) {
  const initial = createInitialSystemMessage(
    system.map((block) => block.text).join("\n\n"), tools.map(toToolDeclaration),
  );
  const result = initial ? [initial] : [];
  for (const message of messages) {
    if (message.role === "assistant") {
      result.push(restoreAssistant(message));
      continue;
    }
    if (message.role !== "user") throw new Error("Unsupported AMP message role: " + message.role);
    let userBlocks = [];
    const flush = () => {
      if (userBlocks.length) {
        result.push({ role: "user", content: toPiContent(userBlocks), timestamp: Date.now() });
        userBlocks = [];
      }
    };
    for (const block of message.content) {
      if (block.type !== "tool_result") {
        userBlocks.push(block);
        continue;
      }
      flush();
      const toolName = callNames.get(block.tool_use_id);
      if (!toolName) throw new Error("Unknown tool result in AMP history");
      result.push({
        role: "toolResult", toolCallId: block.tool_use_id, toolName,
        content: toPiContent(block.content), isError: Boolean(block.is_error),
        timestamp: Date.now(),
      });
    }
    flush();
  }
  return result;
}

function buildTools(definitions, invoked, exchangeState) {
  return definitions.map((definition) => ({
    name: definition.name,
    label: definition.name,
    description: definition.description,
    parameters: definition.input_schema,
    executionMode: "sequential",
    replay: "never",
    async execute(id, args, signal) {
      if (exchangeState.uncertain) throw new Error("Previous AMP tool receipt is uncertain");
      if (signal?.aborted) throw new Error("AMP canceled this tool call");
      invoked.add(id);
      send({ type: "tool", id, name: definition.name, args });
      const reply = await receive();
      if (reply?.type !== "tool_result" || reply.id !== id) {
        exchangeState.uncertain = true;
        throw new Error("Missing or mismatched AMP tool result");
      }
      return { content: toPiContent(reply.content), isError: reply.is_error, details: {} };
    },
  }));
}

function isTimeout(error) {
  return /timeout|timed out/i.test([error?.name, error?.message, error?.cause?.code].join(" "));
}

function errorText(error) {
  return error instanceof Error ? error.message : String(error);
}

function sendAssistant(message, state) {
  const ref = ++sequence;
  assistantHistory.set(ref, message);
  for (const block of message.content) {
    if (block.type === "toolCall") callNames.set(block.id, block.name);
  }
  send({
    type: "assistant", ref, native: message, content: message.content.map(toAmpAssistantBlock),
    usage: message.usage, attempts: state.attempt,
    cost: state.cost, request_id: state.requestId, message_id: message.responseId,
    stop_reason: { length: "max_tokens", toolUse: "tool_use", stop: "end_turn" }[message.stopReason]
      ?? message.stopReason,
  });
}

async function exchange(settings, provider, turn) {
  const maxAttempts = turn.max_attempts ?? DEFAULT_RECOVERY_POLICY.maxAttempts;
  if (!Number.isInteger(maxAttempts) || maxAttempts < 1 || maxAttempts > DEFAULT_RECOVERY_POLICY.maxAttempts) {
    throw new Error("Invalid Pi turn attempt limit");
  }
  const recoveryPolicy = { ...DEFAULT_RECOVERY_POLICY, maxAttempts };
  const transport = { attempt: 0, status: null, requestId: null, cost: null };
  const secrets = [settings.apiKey, ...Object.values(settings.headers ?? {})].filter(Boolean);
  const invoked = new Set();
  const exchangeState = { uncertain: false };
  const tools = buildTools(turn.tools, invoked, exchangeState);
  const messages = transcript(turn.system, turn.messages, tools);
  const controller = new AbortController();
  let expired = false;
  let budgetHit = false;
  let firstByte = false;
  let sizeTimeout = false;
  function requestResize() {
    if (settings.resizeOnTimeout) {
      sizeTimeout = true;
      controller.abort(); // Cancel the provider SDK's identical-payload retry, including its delay.
    }
  }
  let costLeft = turn.cost_left;
  const timer = setTimeout(() => {
    expired = true;
    if (!firstByte && !turn.ends_at_amp_deadline) requestResize();
    controller.abort();
  }, turn.timeout_ms);
  let assistant;
  let failure;
  let retryReason;
  const deadline = performance.now() + turn.timeout_ms;

  // This fetch wrapper counts actual provider transport attempts, including SDK retries.
  // Credentials, URLs, headers and message payloads are never sent to the trace.
  const trackedFetch = async (resource, init) => {
    // SDK HTTP retries must not override an explicit refusal/auth/billing error.
    if (transport.providerError && !transport.providerError.retryable) {
      throw new Error(providerErrorMessage(transport.providerError));
    }
    if (transport.attempt >= maxAttempts) throw new Error("Pi HTTP attempt limit reached");
    if (costLeft !== null && costLeft <= 0) {
      budgetHit = true;
      controller.abort();
      throw new Error("AMP model cost limit reached during Pi retries");
    }
    transport.attempt += 1;
    if (transport.attempt > 1) {
      send({ type: "retry", attempt: transport.attempt, previous_status: transport.status,
        reason: retryReason ?? "provider_sdk" });
      retryReason = undefined;
    }
    firstByte = false;
    transport.status = null;
    transport.requestId = null;
    transport.cost = null;
    transport.providerError = null;
    transport.partialUsage = {};
    send({ type: "request", attempt: transport.attempt, provider: settings.model.provider, api: settings.model.api,
      model: settings.model.id });
    const headers = new Headers(init?.headers ?? (resource instanceof Request ? resource.headers : undefined));
    const keyHeader = settings.apiKeyHeader?.toLowerCase();
    if (settings.apiKey && keyHeader && keyHeader !== provider.keyHeader) {
      headers.delete(provider.keyHeader);
      headers.set(keyHeader, keyHeader === "authorization" ? "Bearer " + settings.apiKey : settings.apiKey);
    } else if (!settings.apiKey && headers.get("authorization") === "Bearer local"
        && !Object.keys(settings.headers).some((key) => key.toLowerCase() === "authorization")) {
      // The OpenAI SDK needs a client key even on AMP's keyless local endpoints.
      headers.delete("authorization");
    }
    let response;
    try {
      response = await fetch(resource, { ...init, headers, redirect: "error" });
    } catch (error) {
      if (isTimeout(error)) requestResize();
      send({ type: "stream", attempt: transport.attempt, ending: "fetch_error", status: null });
      throw error;
    }
    transport.status = response.status;
    transport.requestId = response.headers.get("request-id")
      || response.headers.get("x-request-id") || response.headers.get("x-goog-request-id");
    transport.cost = settings.costHeader && response.headers.get(settings.costHeader);
    if (costLeft !== null && !response.ok && transport.cost !== null) {
      const charged = Number(transport.cost);
      if (Number.isFinite(charged) && charged >= 0) costLeft -= charged;
    }
    send({ type: "response", attempt: transport.attempt, status: transport.status,
      request_id: transport.requestId, cost: transport.cost });
    if (response.status === 524) requestResize();
    const attempt = transport.attempt;
    const requestId = transport.requestId;
    return observeResponse(response, (diagnostic) => {
      transport.providerError = diagnostic.provider_error ?? null;
      if (transport.providerError?.classification === "prompt_size_timeout") requestResize();
      transport.partialUsage = diagnostic.partial_usage ?? {};
      send({ type: "stream", attempt, status: response.status, request_id: requestId, ...diagnostic });
    }, { secrets, api: settings.model.api, onFirstByte: () => { firstByte = true; },
      onReadError: error => { if (!firstByte && isTimeout(error)) requestResize(); } });
  };

  async function emit(event) {
    if (event.type === "message_end" && event.message.role === "assistant") {
      const reply = event.message;
      if (transport.providerError?.classification === "nonretryable_provider_error" ||
          reply.stopReason === "error" || reply.stopReason === "aborted" || reply.stopReason === "deferred") {
        failure = {
          type: "error", status: transport.status, attempts: transport.attempt,
          deadline: expired && turn.ends_at_amp_deadline, budget: budgetHit,
          timeout: expired || /timed? out|timeout/i.test(reply.errorMessage ?? ""),
          overflow: isContextOverflow(reply, settings.model.contextWindow),
          error: transport.providerError ? providerErrorMessage(transport.providerError)
            : safeErrorText(reply.errorMessage ?? "Pi did not return a synchronous assistant turn", secrets),
          request_id: transport.requestId,
          ...(/incomplete|unexpected end|unterminated|missing.*stop|stream ended/i.test(reply.errorMessage ?? "")
            ? { classification: "incomplete_reply" } : {}),
          ...(transport.providerError ? { provider_error: transport.providerError } : {}),
          partial_usage: Object.fromEntries(["input", "output", "cacheRead", "cacheWrite"]
            .map(key => [key, Math.max(Number.isFinite(reply.usage?.[key]) ? reply.usage[key] : 0,
              transport.partialUsage?.[key] ?? 0)])),
        };
        return;
      }
      clearTimeout(timer);
      assistant = reply;
      sendAssistant(reply, transport);
    }
    if (event.type === "message_end" && event.message.role === "toolResult"
        && !invoked.has(event.message.toolCallId)) {
      const reply = event.message;
      send({
        type: "rejected_tool", id: reply.toolCallId, name: reply.toolName,
        error: reply.content.find((block) => block.type === "text")?.text ?? "Pi rejected the tool call.",
      });
    }
  }

  try {
    for (;;) {
      failure = undefined;
      // The loop appends assistant messages. Never carry an incomplete reply into a retry.
      await runAgentLoopContinue({ messages: structuredClone(messages), tools }, {
        model: settings.model,
        reasoning: settings.thinking === "off" ? undefined : settings.thinking,
        convertToLlm: (messages) => messages,
        toolExecution: "sequential",
        finishTurn: () => ({ action: "end" }),
      }, emit, controller.signal, (model, context, options) => provider.streamSimple(model, context, {
        ...options,
        apiKey: settings.apiKey ?? (provider.keyHeader === "authorization" ? "local" : undefined),
        headers: settings.headers,
        maxTokens: settings.model.maxTokens,
        timeoutMs: Math.max(1, Math.floor(deadline - performance.now())),
        maxRetries: Math.max(0, maxAttempts - 1 - transport.attempt),
        fetch: trackedFetch,
        onPayload(payload) {
          const body = JSON.stringify(payload) ?? "";
          send({ type: "payload", bytes: Buffer.byteLength(body),
            sha256: createHash("sha256").update(body).digest("hex") });
        },
      }));
      if (exchangeState.uncertain) throw new Error("AMP tool receipt is uncertain; attempt cannot continue");
      if (sizeTimeout && !assistant) {
        const frame = { ...failure, type: "error", status: transport.status, attempts: transport.attempt,
          classification: "prompt_size_timeout", error: "Origin timed out before generation",
          before_first_byte: !firstByte, deadline: expired && turn.ends_at_amp_deadline, budget: budgetHit };
        send({ ...frame, type: "stream_failure", will_retry: false, recovery_reason: "resize_prompt" });
        send(frame);
        break;
      }
      if (!failure) break;
      const decision = recoveryDecision({ error: failure.error, status: transport.status,
        providerError: transport.providerError,
        attempts: transport.attempt, accepted: Boolean(assistant), invoked: invoked.size, uncertain: exchangeState.uncertain,
        aborted: controller.signal.aborted || budgetHit,
        remainingMs: deadline - performance.now() }, recoveryPolicy);
      send({ ...failure, type: "stream_failure", request_id: transport.requestId, will_retry: decision.retry, recovery_reason: decision.reason });
      if (!decision.retry) { send(failure); break; }
      retryReason = decision.reason;
      try { await delay(decision.delayMs, undefined, { signal: controller.signal }); }
      catch { send({ ...failure, timeout: true, deadline: Boolean(turn.ends_at_amp_deadline) }); break; }
    }
    if (assistant) send({ type: "done" });
  } finally {
    clearTimeout(timer);
  }
}

try {
  const settings = await receive();
  if (settings?.type !== "init" || !Object.hasOwn(providers, settings.model?.api)) {
    throw new Error("Pi worker requires a supported AMP provider configuration");
  }
  const spec = providers[settings.model.api];
  const api = await spec.load();
  const provider = { ...spec, streamSimple: api.streamSimple };
  send({ type: "ready" });
  for (let turn = await receive(); turn !== null; turn = await receive()) {
    if (turn.type !== "turn") throw new Error("Unexpected AMP worker command");
    await exchange(settings, provider, turn);
  }
} catch (error) {
  send({ type: "fatal", error: errorText(error) });
  process.exitCode = 1;
} finally {
  input.close();
}
