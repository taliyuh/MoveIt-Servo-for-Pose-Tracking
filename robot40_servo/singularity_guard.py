import numpy as np
from enum import Enum, auto

class SingularityAction(Enum):
    NONE = auto()
    RESET_ACCUMULATORS = auto()
    DETOUR = auto()

class SingularityGuard:
    # checks if the commanded velocity is the same as actual velocity
    # if not, singularity is likely and the motions is stopped to prevent damate
    def __init__(self, control_rate: float):
        self.control_rate = control_rate
        self.stuck_counter = 0
        self.detour_active_frames = 0
        
    def update(self, is_idle: bool, servo_status: int,
               cmd_linear_vel: np.ndarray, cmd_angular_vel: np.ndarray,
               actual_linear_vel: float, actual_angular_vel: float) -> SingularityAction:
        
        # check stuck condition based on commanded vs actual velocities
        cmd_lin_speed = np.linalg.norm(cmd_linear_vel)
        cmd_rot_speed = np.linalg.norm(cmd_angular_vel)
        
        is_stuck = False
        if cmd_rot_speed > 0.15 and actual_angular_vel < 0.02:
            is_stuck = True
        if cmd_lin_speed > 0.05 and actual_linear_vel < 0.01:
            is_stuck = True
            
        if is_stuck and not is_idle:
            self.stuck_counter += 1
        else:
            self.stuck_counter = 0
            
        action = SingularityAction.NONE
        
        stuck_frames_threshold = int(0.15 * self.control_rate)
        # servo_status == 1 is DECELERATE_FOR_APPROACHING_SINGULARITY
        if self.stuck_counter > stuck_frames_threshold or servo_status == 1:
            if self.stuck_counter > 0:
                action = SingularityAction.RESET_ACCUMULATORS
                self.stuck_counter = 0
            
            self.detour_active_frames = stuck_frames_threshold
            
        if self.detour_active_frames > 0:
            self.detour_active_frames -= 1
            if action == SingularityAction.NONE:
                action = SingularityAction.DETOUR
                
        return action
        
    def get_detour_velocity(self, ori_error: np.ndarray, ori_dist: float) -> tuple[np.ndarray, np.ndarray]:
        # still in beta
        # calculate slight detour to avoid singularity
        rotation_axis = ori_error / (ori_dist + 1e-6)
        detour_dir = np.cross(rotation_axis, np.array([0.0, 0.0, 1.0]))
        if np.linalg.norm(detour_dir) < 1e-3:
            detour_dir = np.cross(rotation_axis, np.array([0.0, 1.0, 0.0]))
        detour_dir = detour_dir / np.linalg.norm(detour_dir)
        
        # move slowly along the new vector
        target_linear_vel = detour_dir * 0.10
        target_angular_vel = np.zeros(3)
        return target_linear_vel, target_angular_vel
