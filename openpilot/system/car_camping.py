"""Car-camping (RV park) offroad display/update status.

Builds the status shown on the device display while parked. Update
execution itself requires explicit driver confirmation on the display;
this module never starts an update on its own.

Unknown state is shown as unknown: a non-bool is_onroad hides the
display (fail closed), and a non-bool update_available is never
reported as "no update".
"""


def camping_status(is_onroad: bool, wifi_connected: bool, update_available: bool) -> dict:
  if is_onroad is not False:
    return {"show": False, "lines": []}
  lines = ["車中泊モード"]
  if wifi_connected is True:
    lines.append("Wi-Fi接続中")
    if update_available is True:
      lines.append("アップデートがあります。画面で確認してください")
    elif update_available is False:
      lines.append("アップデートはありません")
    else:
      lines.append("アップデート確認中")
  elif wifi_connected is False:
    lines.append("Wi-Fi未接続")
  else:
    lines.append("Wi-Fi状態不明")
  return {"show": True, "lines": lines, "update_requires_confirmation": True}
