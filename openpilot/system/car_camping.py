"""Car-camping (RV park) offroad display/update status.

Builds the status shown on the device display while parked. Update
execution itself requires explicit driver confirmation on the display;
this module never starts an update on its own.
"""


def camping_status(is_onroad: bool, wifi_connected: bool, update_available: bool) -> dict:
  if is_onroad:
    return {"show": False, "lines": []}
  lines = ["車中泊モード"]
  lines.append("Wi-Fi接続中" if wifi_connected else "Wi-Fi未接続")
  if wifi_connected and update_available:
    lines.append("アップデートがあります。画面で確認してください")
  elif wifi_connected:
    lines.append("アップデートはありません")
  return {"show": True, "lines": lines, "update_requires_confirmation": True}
