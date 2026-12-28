import hashlib
import json
import threading
import time
import urllib.request

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.qrcode import make_texture
from openpilot.common.swaglog import cloudlog
from openpilot.system.qr_link import QrLink, TOKEN_TTL_S
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.widgets.button import IconButton


class FalconPairingDialog(Widget):
  """Falcon Pilot app pairing QR. Payload: falconpilot://pair?device=...&token=..."""

  def __init__(self):
    super().__init__()
    self.qr_texture: rl.Texture | None = None
    self._status = ""
    self._expires_at = 0.0
    self._close_btn = IconButton(gui_app.texture("icons/close.png", 80, 80))
    self._generation = 0
    self._failed = False
    self._close_btn.set_click_callback(self._close)
    self._generate()

  def _close(self) -> None:
    self._generation += 1
    if self.qr_texture and self.qr_texture.id != 0:
      rl.unload_texture(self.qr_texture)
    self.qr_texture = None
    gui_app.pop_widget()

  def _generate(self) -> None:
    self._generation += 1
    generation = self._generation
    self._failed = False
    try:
      # Fail-closed: no DongleId, no QR. Never fall back to a shared id.
      device_id = Params().get("DongleId")
      if isinstance(device_id, bytes):
        device_id = device_id.decode()
      if not device_id:
        self.qr_texture = None
        self._status = "デバイスIDがありません。連携できません"
        self._expires_at = 0.0
        self._failed = True
        return
      payload = QrLink(str(device_id)).issue()
      token = payload.rsplit("token=", 1)[-1]
      if self.qr_texture and self.qr_texture.id != 0:
        rl.unload_texture(self.qr_texture)
      self.qr_texture = make_texture(payload)
      self._expires_at = time.monotonic() + TOKEN_TTL_S
      self._status = "登録中…"
      threading.Thread(target=self._register, args=(str(device_id), token, generation), daemon=True).start()
    except Exception:
      cloudlog.exception("Falcon QR code generation failed")
      self.qr_texture = None
      self._status = "QRコードを作成できませんでした"
      self._failed = True

  def _register(self, device_id: str, token: str, generation: int) -> None:
    try:
      body = json.dumps({"deviceId": device_id,
                         "tokenHash": hashlib.sha256(token.encode()).hexdigest()}).encode()
      req = urllib.request.Request(
        "https://us-central1-falcon-pilot-926e7.cloudfunctions.net/qrPairingRegister",
        data=body, headers={"Content-Type": "application/json"})
      with urllib.request.urlopen(req, timeout=10) as resp:
        ok = resp.status == 200
      if generation == self._generation:
        self._failed = not ok
        self._status = "スマホアプリでQRコードを読み取ってください" if ok else "登録に失敗しました。連携できません"
    except Exception:
      cloudlog.exception("Falcon QR pairing register failed")
      if generation == self._generation:
        self._failed = True
        self._status = "登録に失敗しました。連携できません"

  def _render(self, rect: rl.Rectangle) -> int:
    rl.clear_background(rl.Color(224, 224, 224, 255))
    margin = 70
    content = rl.Rectangle(rect.x + margin, rect.y + margin, rect.width - 2 * margin, rect.height - 2 * margin)
    self._close_btn.render(rl.Rectangle(content.x - 20, content.y - 20, 120, 120))
    rl.draw_text_ex(gui_app.font(FontWeight.NORMAL), "Falcon Pilot",
                    rl.Vector2(int(content.x), int(content.y + 120)), 75, 0.0, rl.BLACK)
    remaining = int(self._expires_at - time.monotonic()) if self._expires_at else 0
    if self.qr_texture is not None and remaining <= 0:
      self._generate()  # expired: regenerate instead of showing a dead QR
      remaining = int(self._expires_at - time.monotonic()) if self._expires_at else 0
    status = self._status
    if self.qr_texture is not None and remaining > 0:
      status = f"{status}（有効期限 {remaining // 60}:{remaining % 60:02d}）"
    rl.draw_text_ex(gui_app.font(FontWeight.NORMAL), status,
                    rl.Vector2(int(content.x), int(content.y + 220)), 48, 0.0, rl.BLACK)
    if not self._failed and self.qr_texture and self.qr_texture.id != 0:
      size = int(min(content.width, content.height) * 0.55)
      x = int(content.x + (content.width - size) // 2)
      y = int(content.y + 320)
      rl.draw_texture_pro(self.qr_texture, rl.Rectangle(0, 0, self.qr_texture.width, self.qr_texture.height),
                          rl.Rectangle(x, y, size, size), rl.Vector2(0, 0), 0, rl.WHITE)
    return 0
