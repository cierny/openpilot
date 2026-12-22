"""
Driver-adjustable gas, brake and coasting feel, on top of every driving personality.
Each setting is an index into OPTIONS. Stock leaves openpilot unchanged.

Softer brakes never lower the hard braking limit, and don't change braking requested by
the driving model itself (Experimental mode). Coasting does apply there: above 10 mph it
ignores very gentle braking requests, whatever they come from.
"""
import json
import os

import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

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
# m/s^2. Without the brakes the car can't follow a command below this, so don't let the car's PID build up any more
# braking: it would all come at once when the brakes are allowed. Higher also blocks real corrections, like less gas
COAST_WINDUP_LIMIT = -0.5
MODEL_BRAKE_KEY = "modelBrake"  # in CarControlSP.params


def permit_braking(level, current, request, v_ego, lead_visible):
  if v_ego < COAST_MIN_SPEED[int(current)]:
    level = 0
  elif level > 0 and not lead_visible:
    level = 3  # empty road: coast as much as possible
  permit_below, release_above = PERMIT_BRAKING[level]
  if permit_below <= request <= release_above:
    return current
  return request < permit_below


class Coasting:
  """Coasts the same in every mode: braking for the lead or the set speed follows the driver's setting,
  and braking that only the driving model asks for counts as on an empty road."""
  def __init__(self):
    self.permit_lead = True
    self.permit_model = True
    self.model_brake = 0.

  def update(self, level, request, CC_SP, windup_limit, force_permit, v_ego, lead_visible):
    # request is rate limited while it rises, so the model's part of it has to be too
    self.model_brake = min(read_model_brake(CC_SP), self.model_brake + windup_limit)
    self.permit_lead = force_permit or permit_braking(level, self.permit_lead, request - self.model_brake, v_ego, lead_visible)
    self.permit_model = force_permit or permit_braking(level, self.permit_model, request, v_ego, False)
    return self.permit_lead or self.permit_model


def get_no_gas_accel(pitch):
  """Lifts off the gas without using the brakes. The car code adds the downhill part, uphill the hill does the slowing"""
  flat = PERMIT_BRAKING[3][0] + 0.05  # just short of using the brakes on an empty road
  hill = -ACCELERATION_DUE_TO_GRAVITY * np.sin(pitch)
  return flat + hill if hill > 0. else min(flat, hill)


def read_model_brake(CC_SP):
  try:
    return min(next((float(p.value) for p in CC_SP.params if p.key == MODEL_BRAKE_KEY), 0.), 0.)
  except ValueError:
    return 0.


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
    self.engaged = False
    self.reload()

  def reload(self):
    levels = load()
    self.gas_scale = GAS_SCALE[levels["gas"]]
    self.brake_scale = BRAKE_SCALE[levels["brakes"]]
    self.coasting = levels["coasting"]

  def update(self, engaged, standstill):
    # about once a second while stopped or disengaged, and when engaging: never in the middle of a maneuver
    self.frame += 1
    if (engaged and not self.engaged) or (self.frame >= 20 and (standstill or not engaged)):
      self.frame = 0
      self.reload()
    self.engaged = engaged
