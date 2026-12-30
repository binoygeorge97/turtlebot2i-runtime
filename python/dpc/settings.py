"""The numbers the path follower works with, in one place.

They are the drive program's own (src/control/path_follower.hpp, PathConfig
and MpcConfig) with the "keen" weights every run on the robot used. A
controller trained here is written to a file that records them, and the
drive program refuses a controller trained for others.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

DT = 0.02                 # s, one packet from the base
WHEEL_BASE_M = 0.230      # kobuki::kWheelBaseM


@dataclass(frozen=True)
class Settings:
    wheel_max_m_s: float = 0.05
    wheel_min_m_s: float = 0.025
    y_tolerance_m: float = 0.02          # "keen": lqr 0.02 20
    heading_tolerance_deg: float = 20.0
    max_approach_deg: float = 40.0       # LQR's clip far from the path
    horizon: int = 30                    # MPC's plan: 30 steps ...
    step_s: float = 0.2                  # ... of 0.2 s
    arc_share: float = 0.6               # an arc may use this share of the turn rate
    stop_lag_s: float = 0.10             # zero is sent this long before the end
    # The range a network is trained on and trusted in (as the copies').
    max_e_y_m: float = 0.30
    max_e_th_deg: float = 60.0
    min_swing_deg: float = 5.0
    max_swing_deg: float = 40.0

    @property
    def speed(self) -> float:            # m/s: the middle of the wheel range
        return 0.5 * (self.wheel_max_m_s + self.wheel_min_m_s)

    @property
    def w_limit(self) -> float:          # rad/s: what is left for turning
        return (self.wheel_max_m_s - self.wheel_min_m_s) / WHEEL_BASE_M

    @property
    def q_y(self) -> float:              # Bryson's rule, as PathFollower::set_weights
        return 1.0 / self.y_tolerance_m ** 2

    @property
    def q_th(self) -> float:
        return 1.0 / np.deg2rad(self.heading_tolerance_deg) ** 2

    @property
    def r(self) -> float:
        return 1.0 / self.w_limit ** 2

    @property
    def stride(self) -> float:           # path length per planned step of MPC
        return self.speed * self.step_s

    @property
    def max_curvature(self) -> float:    # the tightest arc the follower accepts
        return self.arc_share * self.w_limit / self.speed


# The scales of a network's inputs (PathPolicy in src/control/path_policy.hpp).
Y_SCALE_M = 0.05
HEADING_SCALE_RAD = 0.25
CURVATURE_SCALE_M = 0.5
SWING_SCALE_DEG = 40.0
TURN_RATE_SCALE_RAD_S = 0.1   # the twelfth input, only for a controller trained here
BASE_INPUTS = 11
PREVIEW = 6
