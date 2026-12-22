"""
Driver-adjustable gas, brake and coasting feel, on top of every driving personality.
Each setting is an index into OPTIONS. Stock leaves openpilot unchanged.

Softer brakes never lower the hard braking limit, and don't change braking requested by
the driving model itself (Experimental mode). Coasting does apply there: above 10 mph it
ignores very gentle braking requests, whatever they come from.
"""
import json
import os

PATH = "/data/long_tune.json"
OPTIONS = ("stock", "soft", "softer", "softest")
DEFAULTS = {"gas": 2, "brakes": 2, "coasting": 1}  # until the driver picks something

GAS_SCALE = (1.0, 0.85, 0.7, 0.55)    # of the maximum acceleration
BRAKE_SCALE = (1.0, 0.85, 0.7, 0.6)   # of the braking rate the planner aims for

# Toyota only allows its brakes while PERMIT_BRAKING is set. Stock sets it below +0.2 m/s^2, so holding speed
# uses the brakes for tiny corrections. Thresholds and approach from StarPilot (MIT), toyota/prius_longitudinal.py
PERMIT_BRAKING = ((0.2, 0.3), (-0.10, -0.06), (-0.20, -0.10), (-0.30, -0.15))  # permit below, release above (m/s^2)
# when slower than this the car creeps forward by itself without gas, so it needs the brakes to hold a slow speed
COAST_MIN_SPEED = (4.5, 5.0)  # m/s, stop and start coasting. ~10 and 11 mph


def permit_braking(level, current, request, stopping, long_active, v_ego, lead_visible):
  if stopping or not long_active:
    return True
  if v_ego < COAST_MIN_SPEED[int(current)]:
    level = 0
  elif level > 0 and not lead_visible:
    level = 3  # empty road: coast as much as possible
  permit_below, release_above = PERMIT_BRAKING[level]
  if permit_below <= request <= release_above:
    return current
  return request < permit_below


def load(path=PATH):
  try:
    with open(path) as f:
      raw = json.load(f)
    return {k: raw[k] if type(raw.get(k)) is int and 0 <= raw[k] < len(OPTIONS) else 0 for k in DEFAULTS}
  except FileNotFoundError:
    return dict(DEFAULTS)
  except Exception:  # runs in the control loop: a bad file means stock, never a crash
    return dict.fromkeys(DEFAULTS, 0)


def save(levels, path=PATH):
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump(levels, f)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, path)


class LongTune:
  def __init__(self):
    self.frame = 0
    self.reload()

  def reload(self):
    levels = load()
    self.gas_scale = GAS_SCALE[levels["gas"]]
    self.brake_scale = BRAKE_SCALE[levels["brakes"]]
    self.coasting = levels["coasting"]

  def update(self, allow_change):
    # about once a second, and only while stopped or disengaged: never in the middle of a maneuver
    self.frame += 1
    if allow_change and self.frame >= 20:
      self.frame = 0
      self.reload()
