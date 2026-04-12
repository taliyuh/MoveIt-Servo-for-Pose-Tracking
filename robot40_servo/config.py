import numpy as np
from dataclasses import dataclass
from enum import Enum, auto

# all parameters related to servo controller

class ServoState(Enum):
    OFF = auto()             # controllers are not properly set, servo is inactive
    IDLE = auto()            # active, but no target or at target
    MOVING = auto()          # actively tracking a regular target
    PAUSED = auto()          # paused by user
    HALTED_ERROR = auto()    # stopped due to collision/singularity
    DETOUR = auto()          # attempting detour from singularity

@dataclass
class ServoConfig:
    control_rate: float
    
    # pid params: position [x, y, z]
    kp_pos: np.ndarray
    ki_pos: np.ndarray
    kd_pos: np.ndarray
    
    # pid params: orientation
    kp_angular: float
    ki_angular: float
    kd_angular: float
    
    # tolerances
    pos_tol: float # meters
    ori_tol: float # radians
    
    # velocity and acceleration limits
    min_linear_vel: float
    min_angular_vel: float
    max_linear_vel: float
    max_angular_vel: float
    max_linear_accel: float
    max_angular_accel: float
    
    # pid filters and limits
    integral_windup_limit: float
    derivative_filter_alpha: float
