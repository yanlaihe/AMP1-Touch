// Recovery policy only: no network, credentials, messages, robot actions or timers.
// The caller owns execution and must supply actual transport/tool/deadline state.
// delayMs is the first back-off; each further attempt waits 3x longer (1 s, then 3 s by default).
export const DEFAULT_RECOVERY_POLICY = Object.freeze({ maxAttempts: 3, delayMs: 1000, reserveMs: 500 });

export function recoveryDecision(state, policy = DEFAULT_RECOVERY_POLICY) {
  const { maxAttempts, delayMs, reserveMs } = policy;
  if (!Number.isInteger(maxAttempts) || maxAttempts < 1 || maxAttempts > 10
      || !Number.isFinite(delayMs) || delayMs < 0
      || !Number.isFinite(reserveMs) || reserveMs < 0) {
    throw new Error("Invalid Pi recovery policy");
  }
  const stop = reason => ({ retry: false, reason, delayMs: 0 });
  const wait = Number.isInteger(state.attempts) && state.attempts > 0 ? delayMs * 3 ** (state.attempts - 1) : delayMs;
  if (state.accepted || state.invoked > 0 || state.uncertain) return stop("tool_or_reply_already_accepted");
  if (state.aborted) return stop("aborted_or_budget_exhausted");
  if (!(state.remainingMs > wait + reserveMs)) return stop("insufficient_deadline");
  if (!(state.attempts > 0 && state.attempts < maxAttempts)) return stop("attempt_limit");
  if (state.providerError && state.providerError.retryable !== true) {
    return stop(state.providerError.classification ?? "unknown_provider_error");
  }
  if (state.status !== 200) return stop("delegate_http_errors_to_provider_sdk");
  if (state.providerError?.retryable === true) {
    return { retry: true, reason: "transient_provider_error", delayMs: wait };
  }
  if (!/incomplete reply|stream ended before message_stop|^terminated$|ECONNRESET|socket hang up|other side closed/i.test(state.error ?? "")) {
    return stop("not_allowlisted_transient_stream_error");
  }
  return { retry: true, reason: "incomplete_stream", delayMs: wait };
}

export function canRetryStream(state) {
  return recoveryDecision(state).retry;
}
