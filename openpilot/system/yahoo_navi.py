"""Yahoo! Car Navi guidance relay receiver (device side).

No official Yahoo guidance-event API exists, so guidance text relayed
from the phone app's notification listener is parsed here. Parsing is
conservative: unknown text is ignored, never guessed, and negated
phrases ("右折禁止", "一時停止は不要") never trigger an event.
"""

STOP_PHRASES = ("一時停止",)
TURN_PHRASES = {"右折": "right", "左折": "left"}
NEGATIONS = ("禁止", "不要", "なし", "ではありません", "しません", "できない", "不可")


def parse_guidance_detail(text) -> dict | None:
  if not isinstance(text, str) or not text or len(text) > 500:
    return None
  if any(n in text for n in NEGATIONS):
    return None
  if any(p in text for p in STOP_PHRASES):
    return {"event": "stop_ahead"}
  for phrase, direction in TURN_PHRASES.items():
    if phrase in text:
      return {"event": "turn_ahead", "direction": direction}
  return None


def parse_guidance(text: str) -> str | None:
  detail = parse_guidance_detail(text)
  return detail["event"] if detail else None
