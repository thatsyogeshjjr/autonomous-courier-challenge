"""
Discrete PID controller with output limits and clamping anti-windup.

The control law is

    e[k] = r[k] - y[k]
    u[k] = Kp e[k] + Ki sum(e[j] dt) + Kd (e[k] - e[k-1]) / dt

clipped to [out_min, out_max]. Anti-windup is conditional integration: the
integral does not accumulate while the output is saturated and the error would
push it further into saturation. It can be disabled (anti_windup=False) to
measure the windup it prevents.
"""


class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, out_min=float('-inf'), out_max=float('inf'),
                 anti_windup=True):
        if out_min > out_max:
            raise ValueError('out_min must not exceed out_max')
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.anti_windup = anti_windup
        self.integral = 0.0
        self.prev_error = None

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def update(self, reference, measurement, dt):
        if dt <= 0.0:
            raise ValueError('dt must be positive')
        error = reference - measurement

        derivative = 0.0
        if self.prev_error is not None and self.kd != 0.0:
            derivative = (error - self.prev_error) / dt
        self.prev_error = error

        p_term = self.kp * error
        d_term = self.kd * derivative
        unclamped = p_term + self.ki * self.integral + d_term
        output = min(max(unclamped, self.out_min), self.out_max)

        # Conditional integration: keep integrating unless the output is saturated
        # and the error pushes it further into saturation.
        saturated_high = unclamped > self.out_max and error > 0.0
        saturated_low = unclamped < self.out_min and error < 0.0
        if not self.anti_windup or not (saturated_high or saturated_low):
            self.integral += error * dt
            raw = p_term + self.ki * self.integral + d_term
            output = min(max(raw, self.out_min), self.out_max)

        return output
