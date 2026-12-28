import hashlib
import json
import threading
import urllib.request

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.qrcode import make_texture
from openpilot.common.swaglog import cloudlog
from openpilot.system.qr_link import QrLink
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.widgets.button import IconButton


class FalconPairingDialog(Widget):
  """Falcon Pilot app pairing QR. Payload: falconpilot://pair?device=...&token=..."""

  def __init__(self):
    super().__init__()
    self.qr_texture: rl.Texture | None = None
    self._close_btn = IconButton(gui_app.texture("icons/close.png", 80, 80))
    self._close_btn.set_click_callback(gui_app.pop_widget)
    try:
      device_id = Params().get("DongleId") or "falcon-pilot"
      if isinstance(device_id, bytes):
        device_id = device_id.decode()
      self._payload = QrLink(str(device_id)).issue()
      token = self._payload.rsplit("token=", 1)[-1]
      threading.Thread(target=self._register, args=(str(device_id), token), daemon=True).start()
      self.qr_texture = make_texture(self._payload)
    except Exception:
      cloudlog.exception("Falcon QR code generation failed")
      self.qr_texture = None

  @staticmethod
  def _register(device_id: str, token: str) -> None:
    try:
      body = json.dumps({"deviceId": device_id,
                         "tokenHash": hashlib.sha256(token.encode()).hexdigest()}).encode()
      req = urllib.request.Request(
        "https://us-central1-falcon-pilot-926e7.cloudfunctions.net/qrPairingRegister",
        data=body, headers={"Content-Type": "application/json"})
      urllib.request.urlopen(req, timeout=10)
    except Exception:
      cloudlog.exception("Falcon QR pairing register failed")

  def _render(self, rect: rl.Rectangle) -> int:
    rl.clear_background(rl.Color(224, 224, 224, 255))
    margin = 70
    content = rl.Rectangle(rect.x + margin, rect.y + margin, rect.width - 2 * margin, rect.height - 2 * margin)
    self._close_btn.render(rl.Rectangle(content.x - 20, content.y - 20, 120, 120))
    title = "Falcon Pilot"
    rl.draw_text_ex(gui_app.font(FontWeight.NORMAL), title,
                    rl.Vector2(int(content.x), int(content.y + 120)), 75, 0.0, rl.BLACK)
    rl.draw_text_ex(gui_app.font(FontWeight.NORMAL), "スマホアプリでQRコードを読み取ってください",
                    rl.Vector2(int(content.x), int(content.y + 220)), 48, 0.0, rl.BLACK)
    if self.qr_texture and self.qr_texture.id != 0:
      size = int(min(content.width, content.height) * 0.55)
      x = int(content.x + (content.width - size) // 2)
      y = int(content.y + 320)
      rl.draw_texture_pro(self.qr_texture, rl.Rectangle(0, 0, self.qr_texture.width, self.qr_texture.height),
                          rl.Rectangle(x, y, size, size), rl.Vector2(0, 0), 0, rl.WHITE)
    return 0
