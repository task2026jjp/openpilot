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
  return (setting_enabled is True and PEDESTRIAN_CHECK_IMPLEMENTED is True
          and pedestrian_check_available is True)


class SignalStopHold:
  """Red-light hold state machine. No timeout release, ever."""

  def __init__(self):
    self.holding = False

  def reset(self):
    # Explicit disengagement only (planner reset_state). There is
    # deliberately no elapsed-time input: a hold never times out.
    self.holding = False

  def update(self, red_confirmed, green_confirmed, pedestrian_clear,
             pedestrian_present, driver_start, standstill):
    """Return (force_should_stop, holding)."""
    if driver_start is True:
      self.holding = False
      return False, False
    if red_confirmed is True and standstill is True:
      self.holding = True
    if self.holding:
      if (green_confirmed is True and red_confirmed is not True
          and pedestrian_clear is True and pedestrian_present is not True):
        self.holding = False
        return False, False
      return True, True
    return False, False
