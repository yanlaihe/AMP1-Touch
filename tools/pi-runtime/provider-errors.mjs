// Retain only bounded error metadata, never response content or request credentials.
const LIMIT = 2048;
export function safeErrorText(value, secrets = []) {
  let text = typeof value === "string" ? value : "";
  for (const secret of secrets) if (secret) text = text.replaceAll(secret, "[REDACTED]");
  text = text.replace(/\b(?:sk-|ghp_|github_pat_)[A-Za-z0-9_-]+/g, "[REDACTED]")
    .replace(/\bBearer\s+[A-Za-z0-9._~+\/-]+=*/gi, "Bearer [REDACTED]");
  return text.slice(0, LIMIT);
}

// Normalize only transport phrases, never erase a separate denial or change the log.
// Keep these cases in sync with amp.agents.recovery_guard.endpoint_text.
function endpointText(text = "") {
  return text
    .replace(/\bconnection[ _-]+(?:refusal|refused)\b(?:\s+by\b)?/gi, "ECONNREFUSED")
    .replace(/\b(?:network|retry|routing)[ _-]+policy[ _-]+service\s+(?:is\s+)?(?:temporarily unavailable|unavailable|timed out|timeout|offline)\b/gi,
      "service temporarily unavailable");
}

const REVIEW = /prompt (?:was |is )?flagged|prompt_flagged|content[ _-]?filter|safety[ _-]?(?:block|filter)|reasoning_extraction|refusal|refused by|policy/i;
const ACCOUNT = /permission|authentication|unauthorized|invalid.api.key|insufficient.{0,20}(balance|credit|quota)|billing|credit.balance/i;
const OUTAGE = /\bupstream_error\b|service temporarily unavailable|receiving stream data error|bad gateway|gateway time-?out|\bECONNREFUSED\b/i;

export function providerError(data, event, secrets = []) {
  // Responses reports errors inside the terminal response and refusals inside
  // message items. Never turn a refusal into an ordinary assistant/tool turn.
  if (data?.type === "response.failed" || data?.response?.error) {
    data = { type: "error", error: data.response?.error ?? data.error ?? {message: "response.failed"} };
  } else if (data?.type === "response.refusal.delta" || data?.type === "response.refusal.done"
      || data?.response?.incomplete_details?.reason === "content_filter"
      || data?.part?.type === "refusal"
      || [data?.item, ...(Array.isArray(data?.response?.output) ? data.response.output : [])]
          .some(item => Array.isArray(item?.content) && item.content.some(c => c?.type === "refusal"))) {
    return { source: "refusal", code: "content_filter", message: "content_filter",
      classification: "nonretryable_provider_error", retryable: false };
  }
  if (data?.error_name === "origin_response_timeout") {
    return { source: "error", type: data.error_name, classification: "prompt_size_timeout", retryable: false };
  }
  if (Array.isArray(data?.choices) && data.choices.some(c => c?.finish_reason === "content_filter")) {
    return { source: "refusal", code: "content_filter", message: "content_filter",
      classification: "nonretryable_provider_error", retryable: false };
  }
  const refusal = data?.delta?.stop_reason === "refusal" || data?.stop_reason === "refusal";
  if (!refusal && data?.type !== "error" && !data?.error && event !== "error") return null;
  const details = data?.delta?.stop_details ?? data?.stop_details;
  const raw = refusal ? details : (data?.error ?? data);
  const info = { source: refusal ? "refusal" : "error" };
  for (const key of ["type", "code", "category", "message", "explanation"]) {
    const value = raw?.[key] ?? data?.[key];
    if (typeof value === "string") info[key] = safeErrorText(value, secrets);
  }
  if (typeof raw === "string") info.message = safeErrorText(raw, secrets);
  if (refusal) {
    info.stop_reason = "refusal";
    info.stop_details = Object.fromEntries(["type", "category", "explanation"]
      .filter(key => typeof details?.[key] === "string")
      .map(key => [key, safeErrorText(details[key], secrets)]));
  }
  const description = [info.type, info.code, info.category, info.message, info.explanation]
    .map(endpointText).join(" ");
  if (refusal || raw?.retryable === false || data?.retryable === false ||
      REVIEW.test(description) || ACCOUNT.test(description)) {
    info.retryable = false;
    info.classification = "nonretryable_provider_error";
  } else if (["overloaded_error", "api_error", "rate_limit_error"].includes(info.type)
             || OUTAGE.test(description)) {
    // Relay-side outages and mid-stream relay disconnects carry no robot effect; the caller's
    // recovery policy still refuses replay once a reply was accepted or a tool ran.
    info.retryable = true;
    info.classification = "transient_provider_error";
  } else {
    info.retryable = false;
    info.classification = "unknown_provider_error";
  }
  return info;
}

export function providerErrorMessage(info) {
  return `Provider ${info.source}: ${info.explanation || info.message || info.category || info.type || "unspecified error"}`;
}
