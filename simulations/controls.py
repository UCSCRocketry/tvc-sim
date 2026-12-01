
# libraries
import numpy as np

# PID controller class functions
class PIDController:

    def __init__(self, kp, ki, kd, max_integral):
        # PID gains
        self.kp = kp
        self.ki = ki
        self.kd = kd

        # integral limit
        self.max_integral = max_integral

        # storing accumulated error
        self.integral_error = 0.0

    def update(self, error, angular_velocity, dt):

        # current error (P)
        p = self.kp * error 

        # error over time (I)
        proposed_integral = self.integral_error + error * dt

        # accounting for windup by limiting the integral
        proposed_integral = np.clip(
            proposed_integral,
            -self.max_integral,
            self.max_integral
        )

        i = self.ki * proposed_integral

        # anglular velocity measurement (D)
        # This avoids having to differentiate noisy angle measurements
        d = -self.kd * angular_velocity

        # PID
        output = p + i + d

        return output, proposed_integral

# Control: PID gains for pitch and yaw (initial)

pitch_pid = PIDController(
    kp = 1.0,
    ki = 0.0,
    kd = 0.5,
    max_integral = 1.0
)

yaw_pid = PIDController(
    kp = 1.0,
    ki = 0.0,
    kd = 0.5,
    max_integral = 1.0
)


# MAXIMUM gimbal angle (rad)
MAX_GIMBAL = np.radians(10.0)

# MINIMUM thrust for gimbal
T_MIN = 0.1

# main control function
def control(x_hat, targets, dt, thrust, inertia, lever_arm):

    # current hopper orientation (rad)
    pitch = x_hat["pitch"]
    yaw = x_hat["yaw"]

    # current hopper angular velocity (rad/s)
    pitch_rate = x_hat["pitch_rate"]
    yaw_rate = x_hat["yaw_rate"]

    # orientation errors
    pitch_error = targets["pitch"] - pitch
    yaw_error = targets["yaw"] - yaw

    # target angular acceleration calculation
    pitch_alpha, pitch_integral = pitch_pid.update(
        pitch_error, pitch_rate, dt
    )

    yaw_alpha, yaw_integral = yaw_pid.update(
        yaw_error, yaw_rate, dt
    )

    # < If there is insufficient thrust, do not command gimbal movement >
    if thrust < T_MIN:
        return np.array([0.0, 0.0])

    # torque = inertia * angular acceleration
    pitch_torque = inertia["pitch"] * pitch_alpha
    yaw_torque = inertia["yaw"] * yaw_alpha

    # approx torque of gimbaled thrust = thrust * lever arm * gimbal angle
    pitch_gimbal = pitch_torque / (thrust * lever_arm)
    yaw_gimbal = yaw_torque / (thrust * lever_arm)

    # gimbal angle limits
    pitch_gimbal = np.clip(
        pitch_gimbal, -MAX_GIMBAL, MAX_GIMBAL
    )

    yaw_gimbal = np.clip(
        yaw_gimbal, -MAX_GIMBAL, MAX_GIMBAL
    )

    # updating integral
    if abs(pitch_gimbal) < MAX_GIMBAL:
        pitch_pid.integral_error = pitch_integral

    if abs(yaw_gimbal) < MAX_GIMBAL:
        yaw_pid.integral_error = yaw_integral

    return np.array([pitch_gimbal, yaw_gimbal])
