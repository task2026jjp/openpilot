import hashlib
import json
import os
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
    self._lock = threading.Lock()
    self._closed = False
    self._failed = False
    self._close_btn.set_click_callback(self._close)
    self._generate()

  def _close(self) -> None:
    if self._closed:
      return
    self._closed = True
    with self._lock:
      self._generation += 1
    if self.qr_texture and self.qr_texture.id != 0:
      rl.unload_texture(self.qr_texture)
    self.qr_texture = None
    gui_app.pop_widget()

  def _drop_texture(self) -> None:
    if self.qr_texture and self.qr_texture.id != 0:
      rl.unload_texture(self.qr_texture)
    self.qr_texture = None

  def _generate(self) -> None:
    with self._lock:
      self._generation += 1
      generation = self._generation
    self._failed = False
    try:
      # Fail-closed: no DongleId, no QR. Never fall back to a shared id.
      device_id = Params().get("DongleId")
      if isinstance(device_id, bytes):
        device_id = device_id.decode()
      if isinstance(device_id, str):
        device_id = device_id.strip()
      if not device_id:
        self._drop_texture()
        self._status = "No device ID"
        self._expires_at = time.monotonic() + 10
        self._failed = True
        return
      # The bundled libparams may not know Falcon keys yet (params_keys.h
      # is not compiled into the prebuilt .so), so get_bool raises
      # UnknownKeyName. That must not kill the QR: the intended default
      # for FalconQrLinkEnabled is "1", and opening this dialog is the
      # driver's explicit pairing action. A readable False still wins.
      try:
        enabled = Params().get_bool("FalconQrLinkEnabled")
      except Exception:
        cloudlog.warning("FalconQrLinkEnabled unreadable, using default enabled")
        enabled = True
      payload = QrLink(str(device_id), enabled=enabled).issue()
      if not payload:
        self._drop_texture()
        self._status = "QR disabled"
        self._expires_at = time.monotonic() + 10
        self._failed = True
        return
      token = payload.rsplit("token=", 1)[-1]
      self._drop_texture()
      self.qr_texture = make_texture(payload)
      if not self.qr_texture or self.qr_texture.id == 0:
        raise RuntimeError("QR texture creation failed")
      self._expires_at = time.monotonic() + TOKEN_TTL_S
      self._status = "Registering..."
      threading.Thread(target=self._register, args=(str(device_id), token, generation), daemon=True).start()
    except Exception as e:
      cloudlog.exception("Falcon QR code generation failed")
      self._drop_texture()
      self._status = f"QR failed: {type(e).__name__}"
      self._failed = True
      self._expires_at = time.monotonic() + 10

  def _register(self, device_id: str, token: str, generation: int) -> None:
    try:
      body = json.dumps({"deviceId": device_id,
                         "tokenHash": hashlib.sha256(token.encode()).hexdigest()}).encode()
      req = urllib.request.Request(
        "https://us-central1-falcon-pilot-926e7.cloudfunctions.net/qrPairingRegister",
        data=body, headers={"Content-Type": "application/json"})
      with urllib.request.urlopen(req, timeout=10) as resp:
        ok = resp.status == 200 and json.loads(resp.read() or b"{}").get("ok") is True
      if ok:
        with self._lock:
          current = generation == self._generation
        if current:
          try:
            tmp = "/data/falcon_pair_token.tmp"
            fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
            with os.fdopen(fd, "w") as f:
              f.write(token)
            os.replace(tmp, "/data/falcon_pair_token")
          except Exception:
            cloudlog.exception("Falcon QR token save failed")
            ok = False
      with self._lock:
        if generation == self._generation:
          self._failed = not ok
          self._status = "Scan QR" if ok else "Register failed"
          if not ok:
            self._expires_at = time.monotonic() + 10
    except Exception:
      cloudlog.exception("Falcon QR pairing register failed")
      with self._lock:
        if generation == self._generation:
          self._failed = True
          self._status = "Register failed"
          self._expires_at = time.monotonic() + 10

  def _render(self, rect: rl.Rectangle) -> int:
    rl.clear_background(rl.Color(224, 224, 224, 255))
    remaining = int(self._expires_at - time.monotonic()) if self._expires_at else 0
    if remaining <= 0 and (self.qr_texture is not None or self._failed) and self._expires_at:
      self._generate()
      remaining = int(self._expires_at - time.monotonic()) if self._expires_at else 0
    # mici screen is wide and short: QR on the left, text on the right.
    size = int(min(rect.height - 16, rect.width * 0.45))
    if not self._failed and self.qr_texture and self.qr_texture.id != 0 and size > 0:
      rl.draw_texture_pro(self.qr_texture, rl.Rectangle(0, 0, self.qr_texture.width, self.qr_texture.height),
                          rl.Rectangle(rect.x + 8, rect.y + (rect.height - size) / 2, size, size), rl.Vector2(0, 0), 0, rl.WHITE)
    tx = int(rect.x + size + 24)
    rl.draw_text_ex(gui_app.font(FontWeight.NORMAL), "Falcon Pilot",
                    rl.Vector2(tx, int(rect.y + rect.height * 0.18)), 32, 0.0, rl.BLACK)
    status = self._status
    if self.qr_texture is not None and remaining > 0 and not self._failed:
      status = f"{status} {remaining // 60}:{remaining % 60:02d}"
    rl.draw_text_ex(gui_app.font(FontWeight.NORMAL), status,
                    rl.Vector2(tx, int(rect.y + rect.height * 0.45)), 24, 0.0, rl.BLACK)
    self._close_btn.render(rl.Rectangle(rect.x + rect.width - 90, rect.y + 10, 80, 80))
    return 0
