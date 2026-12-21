"""Terminal provider decisions take precedence over transient transport hints."""
import re

# Match Pi's endpointText without changing the diagnostic saved in the trace.
_CONNECTION = re.compile(r"\bconnection[ _-]+(?:refusal|refused)\b(?:\s+by\b)?", re.I)
_POLICY_OUTAGE = re.compile(
    r"\b(?:network|retry|routing)[ _-]+policy[ _-]+service\s+(?:is\s+)?"
    r"(?:temporarily unavailable|unavailable|timed out|timeout|offline)\b", re.I)


def endpoint_text(value):
    text = _CONNECTION.sub("ECONNREFUSED", str(value or ""))
    return _POLICY_OUTAGE.sub("service temporarily unavailable", text)


REVIEW = re.compile(
    r"prompt (?:was |is )?flagged|prompt_flagged|content[ _-]?filter|"
    r"content[ _-]?policy|usage polic(?:y|ies)|policy[ _-]?violation|"
    r"responsibleai[ _-]?policy|safety[ _-]?(?:block|filter)|\brefusal\b", re.I)


def blocked_reason(kind, data):
    # Only inspect provider metadata, never the model's code, tool output or prompt.
    if kind not in {"agent.llm.stream", "agent.llm.stream_failure", "agent.llm.error",
                    "agent.llm.response"}:
        return None
    info = data.get("provider_error") or {}
    if not isinstance(info, dict):
        info = {"message": info}
    fields = ("error", "code", "classification", "stop_reason", "type", "category", "explanation")
    details = [endpoint_text(obj.get(k)) for obj in (data, info) for k in fields]
    details.append(endpoint_text(info.get("message")))
    if data.get("review_required") or any(REVIEW.search(value) for value in details):
        return "provider_prompt_flagged"
    if any(obj.get("classification") in {"nonretryable_provider_error", "nonretryable_bridge_error"}
           for obj in (info, data)):
        return "provider_error"
    return None


def recovery_block(events):
    for event in events:
        reason = blocked_reason(event.kind, event.data)
        if reason:
            return reason
    return None
