"""Yahoo! Car Navi guidance relay receiver (device side).

No official Yahoo guidance-event API exists, so guidance text relayed
from the phone app's notification listener is parsed here. Parsing is
conservative: unknown text is ignored, never guessed.
"""

STOP_PHRASES = ("一時停止",)
TURN_PHRASES = ("右折", "左折")


def parse_guidance(text: str) -> str | None:
  if not text:
    return None
  if any(p in text for p in STOP_PHRASES):
    return "stop_ahead"
  if any(p in text for p in TURN_PHRASES):
    return "turn_ahead"
  return None
