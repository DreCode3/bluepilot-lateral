# DogPilot: test fakes for the DogPilot angle-mode tests (test_dogpilot_*.py).
#
# These tests were written against the old sunnypilot/car/ford mixin layout (LateralCurvExt + LateralAngleExt on one
# object, _Harness in the old test_lateral_angle_ext.py). This module keeps those names so the tests port unchanged,
# mapped onto the library's classes: the model lives on InputTracker, the human-turn detector on SharedLateralState,
# and settings come through a ParamStore.

from dataclasses import dataclass

from ...car.ford.interface import CarInterface
from ...car.ford.values import CAR
from ..core.carcontroller_ext import InputTracker, SharedLateralState
from ..core.lateral_angle_ext import LateralAngleExt
from ..params.param_store import ParamStore


def _explorer_cp():
  """The 2021 Explorer (CAN) CarParams, as the car builds them."""
  return CarInterface.get_non_essential_params(CAR.FORD_EXPLORER_MK6)


class _ForcedDetector:
  def __init__(self, active):
    self.active = active

  def update(self, *_args):
    return self.active

  def reset(self):
    pass


class _FakeParams(ParamStore):
  """The old tests pass a {key: bytes} dict; the library reads a ParamStore of this frame's pairs."""

  def __init__(self, values):
    super().__init__(values.items())


class _XY:
  def __init__(self, x, y):
    self.x = x
    self.y = y


class _Meta:
  laneChangeState = 0
  laneChangeDirection = 0


class _OrientationRate:
  def __init__(self, z):
    self.z = z


class _Model:
  """Minimal fake model, with the attribute paths of the library's ModelView."""

  def __init__(self, lane_center_y=0.0, model_y=0.0, width=3.7, lane_change_state=0):
    xs = list(range(0, 60, 2))
    half = width / 2.0
    self.laneLines = [
      _XY(xs, [lane_center_y - half - 3.7] * len(xs)),
      _XY(xs, [lane_center_y - half] * len(xs)),
      _XY(xs, [lane_center_y + half] * len(xs)),
      _XY(xs, [lane_center_y + half + 3.7] * len(xs)),
    ]
    self.laneLineProbs = [0.9, 0.9, 0.9, 0.9]
    self.laneLineStds = [0.1, 0.1, 0.1, 0.1]
    self.position = _XY(xs, [model_y] * len(xs))
    # 33 points, to match MODEL_T_IDXS (update_angle_strategy interpolates orientationRate.z against it)
    self.orientationRate = _OrientationRate([0.0] * 33)
    self.meta = _Meta()
    self.meta.laneChangeState = lane_change_state


@dataclass
class _CSOut:
  vEgoRaw: float = 15.0
  vEgo: float = 15.0
  steeringPressed: bool = False
  steeringAngleDeg: float = 0.0
  yawRate: float = 0.0


class _CS:
  def __init__(self, **kwargs):
    self.out = _CSOut(**kwargs)
    self.lat_ctl_lim_stat = 0


@dataclass
class _CC:
  latActive: bool = True


@dataclass
class _Actuators:
  curvature: float = 0.0


class _Harness(LateralAngleExt):
  """LateralAngleExt with its own InputTracker and SharedLateralState, under the old mixin's attribute names."""

  def __init__(self, CP, lateral_delay=0.2):
    inputs = InputTracker(CP, 0)
    inputs.lateral_delay = lateral_delay  # the old harness's fake liveDelay
    super().__init__(CP, inputs, SharedLateralState())

  @property
  def model(self):
    return self.inputs.model

  @model.setter
  def model(self, m):
    self.inputs.model = m

  @property
  def human_turn_detector(self):
    return self.shared.human_turn_detector

  @human_turn_detector.setter
  def human_turn_detector(self, d):
    self.shared.human_turn_detector = d

  def update_angle_strategy(self, CC, CS, actuators, CP=None):  # the old mixin also took CP; the library doesn't
    return super().update_angle_strategy(CC, CS, actuators)
