# FalconPilot item 12: stop at the stop line for a red light.
# Safety rules (Task judgment):
# - Stop at the road stop line, not by distance to the signal.
# - Never brake from map data alone.
# - A red-light hold never releases on a timeout.
# - Release only on green + pedestrian-absence confirmation, or
#   explicit driver operation.
# - Pedestrian confirmation is not implemented in this tree, so
#   signal braking cannot be turned ON at all (forced OFF in code,
#   regardless of any saved setting). Warning only.
PEDESTRIAN_CHECK_IMPLEMENTED = False


def signal_braking_allowed(setting_enabled, pedestrian_check_available=None):
  if pedestrian_check_available is None:
    pedestrian_check_available = PEDESTRIAN_CHECK_IMPLEMENTED
  return setting_enabled is True and PEDESTRIAN_CHECK_IMPLEMENTED is True


class SignalStopHold:
  """Red-light hold state machine. No timeout release, ever."""

  def __init__(self):
    self.holding = False

  def update(self, red_confirmed, green_confirmed, pedestrian_clear,
             pedestrian_present, driver_start, standstill):
    """Return (force_should_stop, holding)."""
    # Strict bools only: strings like "false" must never release a hold.
    red_confirmed = red_confirmed is True
    green_confirmed = green_confirmed is True
    pedestrian_clear = pedestrian_clear is True
    pedestrian_present = pedestrian_present is True
    driver_start = driver_start is True
    standstill = standstill is True
    if driver_start:
      self.holding = False
      return False, False
    if red_confirmed and standstill:
      self.holding = True
    if self.holding:
      if green_confirmed and not red_confirmed and pedestrian_clear and not pedestrian_present:
        self.holding = False
        return False, False
      return True, True
    return False, False
