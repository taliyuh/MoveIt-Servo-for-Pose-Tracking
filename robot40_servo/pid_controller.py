import numpy as np

class PIDController:
    # generic pid controllers
    # features include derivative filtering and integral anti-windup, although these are not currently used 
    def __init__(self, kp: np.ndarray, ki: np.ndarray, kd: np.ndarray, 
        windup_limit: float, filter_alpha: float):
        # ensure paras are scalar arrays or shape (3,) arrays
        self.kp = np.array(kp, dtype=float)
        self.ki = np.array(ki, dtype=float)
        self.kd = np.array(kd, dtype=float)
        self.windup_limit = windup_limit
        self.filter_alpha = filter_alpha
        
        self.reset()

    def reset(self):
        # reset the internal history of pid
        self.prev_error = None
        self.integral = np.zeros(3)
        self.filtered_derivative = np.zeros(3)

    def update(self, error: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        # calculate pid output
        '''
        args:
            error: current error vector (shape: 3)
            dt: Time elapsed since last update in seconds
            
        returns:
            output: total pid correction term
            p_term, i_term, d_term: individual components for debugging
        '''
        error = np.array(error, dtype=float)
        
        # derivative term with ema filtering feature
        if self.prev_error is not None and dt > 0:
            raw_derivative = (error - self.prev_error) / dt
            self.filtered_derivative = (self.filter_alpha * raw_derivative) + \
                                       ((1.0 - self.filter_alpha) * self.filtered_derivative)
        else:
            self.filtered_derivative = np.zeros(3)

        # integral terma anti windup
        if dt > 0:
            self.integral += error * dt
            self.integral = np.clip(self.integral, -self.windup_limit, self.windup_limit)

        self.prev_error = error.copy()

        # compute actual terms
        p_term = self.kp * error
        i_term = self.ki * self.integral
        d_term = self.kd * self.filtered_derivative

        output = p_term + i_term + d_term
        return output, p_term, i_term, d_term

    def get_filtered_derivative(self) -> np.ndarray:
        return self.filtered_derivative
