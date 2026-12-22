"""
Driver-adjustable gas, brake and coasting feel, on top of every driving personality.
Each setting is an index into its options. The first option leaves openpilot unchanged.

Softer brakes never lower the hard braking limit, and don't change braking requested by the
driving model itself. Coasting does apply there: above 10 mph it ignores very gentle braking
requests, whatever they come from.

Mode "chill" ignores the driving model's own speed: only the set speed and the cars ahead count,
as in openpilot before 1.0. It does NOT stop for lights or signs.
"""
import json
import os

import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

PATH = "/data/long_tune.json"
LEVELS = ("stock", "soft", "softer", "softest")
OPTIONS = {"gas": LEVELS, "brakes": LEVELS, "coasting": LEVELS, "mode": ("autospeed", "chill")}
DEFAULTS = {"gas": 2, "brakes": 2, "coasting": 1, "mode": 0}  # until the driver picks something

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

# acceleration limits from openpilot 0.11, for softer gas and chill mode
MAX_ACCEL_BP, MAX_ACCEL_V = (0., 10., 25., 40.), (1.6, 1.2, 0.8, 0.6)
TOTAL_ACCEL_BP, TOTAL_ACCEL_V = (20., 40.), (1.7, 3.2)
GAS_PROB_THRESHOLD = 0.4
NO_GAS_SPEED = (2.5, 5.0)  # m/s, fades in: the car creeps by itself when slower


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


def get_model_brake(a_target, a_mpc, a_mpc_later, a_cruise):
  """The part of a braking target that only the driving model asks for, 0 or negative"""
  a_needed = min(a_mpc, a_cruise)
  if a_target < a_needed:
    # the MPC starts from the model's braking and needs time to leave it: what it wants later shows if the lead needs any
    a_needed = min(max(a_mpc, a_mpc_later), a_cruise)
  return float(min(a_target - min(a_needed, 0.), 0.))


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
    return {k: raw[k] if type(raw.get(k)) is int and 0 <= raw[k] < len(OPTIONS[k]) else 0 for k in DEFAULTS}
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
    self.reload(engaged=False)

  def reload(self, engaged):
    levels = load()
    self.gas_scale = GAS_SCALE[levels["gas"]]
    self.brake_scale = BRAKE_SCALE[levels["brakes"]]
    self.coasting = levels["coasting"]
    if not engaged:  # the driving model may be holding the car at a red light
      self.chill = levels["mode"] == 1

  def update(self, engaged, standstill):
    # about once a second while stopped or disengaged, and when engaging: never in the middle of a maneuver
    self.frame += 1
    engaging = engaged and not self.engaged
    if engaging or (self.frame >= 20 and (standstill or not engaged)):
      self.frame = 0
      self.reload(engaged and not engaging)
    self.engaged = engaged

  def get_max_accel(self, sm, CP, stock_max):
    if self.gas_scale == 1. and not self.chill:
      return stock_max
    v_ego = sm['carState'].vEgo
    max_accel = np.interp(v_ego, MAX_ACCEL_BP, MAX_ACCEL_V) * self.gas_scale
    if self.chill:
      # nothing else uses the driving model here, so don't speed up in turns or where it expects no gas
      steer_angle = np.radians(sm['carState'].steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg)
      a_y = v_ego**2 * steer_angle / (CP.steerRatio * CP.wheelbase)
      max_accel = min(max_accel, np.sqrt(max(np.interp(v_ego, TOTAL_ACCEL_BP, TOTAL_ACCEL_V)**2 - a_y**2, 0.)))

      gas_probs = sm['modelV2'].meta.disengagePredictions.gasPressProbs
      orientation = sm['carControl'].orientationNED
      if len(gas_probs) > 1 and gas_probs[1] <= GAS_PROB_THRESHOLD and len(orientation) == 3:
        pitch = orientation[1]
        accel_coast = get_no_gas_accel(pitch) if self.coasting else -0.3 - 5.65 * np.sin(pitch)
        max_accel = min(max_accel, np.interp(v_ego, NO_GAS_SPEED, (max_accel, accel_coast)))
    return max_accel
