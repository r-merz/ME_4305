"""Saturation-aware discrete PI wheel-velocity controller."""


class ClosedLoop:
    def __init__(self, kp=0.0, ki_s=0.0, v_min=-9.0, v_max=9.0):
        self.kp = kp
        self.ki_s = ki_s      # Integral gain per 5 ms sample
        self.v_min = v_min
        self.v_max = v_max
        self.integral = 0.0

    def reset(self):
        """Clear the integral state whenever a motor run begins."""
        self.integral = 0.0

    def update(self, setpoint_rad_s, measurement_rad_s):
        error = setpoint_rad_s - measurement_rad_s

        # Current integral state determines the requested voltage.
        voltage_unlimited = self.kp * error + self.integral
        voltage_limited = max(self.v_min, min(self.v_max, voltage_unlimited))

        # Conditional integration prevents windup during saturation.
        can_integrate = (
            self.v_min <= voltage_unlimited <= self.v_max
            or (voltage_unlimited > self.v_max and error < 0.0)
            or (voltage_unlimited < self.v_min and error > 0.0)
        )

        if can_integrate:
            self.integral += self.ki_s * error

        return voltage_unlimited, voltage_limited