"""
Minimal PID controller.
Only state stored: integral accumulator and previous error (required for D term).
This is explicitly allowed by the assignment ("no memory EXCEPT PID").
"""


class PID:
    """Discrete-time PID with anti-windup clamping."""

    def __init__(self, kp: float, ki: float, kd: float,
                 output_min: float = -float('inf'),
                 output_max: float =  float('inf'),
                 integral_max: float = 10.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.integral_max = integral_max

        self._integral = 0.0
        self._prev_error = 0.0
        self._first = True

    # ------------------------------------------------------------------
    def compute(self, error: float, dt: float) -> float:
        """
        Compute PID output given current error and time step dt (seconds).
        Returns clamped output.
        """
        if dt <= 0.0:
            dt = 1e-3

        # Integral with anti-windup
        self._integral += error * dt
        self._integral = max(-self.integral_max,
                             min(self.integral_max, self._integral))

        # Derivative (suppress on first call)
        if self._first:
            derivative = 0.0
            self._first = False
        else:
            derivative = (error - self._prev_error) / dt

        self._prev_error = error

        output = self.kp * error + self.ki * self._integral + self.kd * derivative
        return max(self.output_min, min(self.output_max, output))

    # ------------------------------------------------------------------
    def reset(self):
        """Reset integrator and derivative history."""
        self._integral = 0.0
        self._prev_error = 0.0
        self._first = True
