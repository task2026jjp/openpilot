# Falcon Pilot v8 status (audit fix)

Signal braking: OFF in code (pedestrian check unimplemented). Never enable.

Wired: residential 30, speed-limit cap (lowering only), hill hold (Drive only),
stop-sign hold, detection warning, narrow-road warning/slow, lane-position
warning, JARTIC stop voice, Japanese voice (Drive only), Tailscale always-on,
Lawson Wi-Fi (offroad, default OFF), QR pairing, settings sync.

NOT wired / disabled (do not expect operation):
- speed_limit_link_raise (raising cruise): NOT connected. Needs warning +
  cancel UI + manual-set respect before connection.
- signal_experiment: NOT connected, no camera detector, no JARTIC signal
  data bundled. Log/voice proxy only via model shouldStop.
- narrow_warning: NOT connected (narrow_road is the wired module).
- detectors: NOT implemented (DETECTORS_IMPLEMENTED=False).
- jartic_data.verify_dataset: NOT connected.

Unverified: device boot, driving, QR pairing, Tailscale SSH, app notification,
voice playback, upload blocking end-to-end. Release NOT APPROVED.
