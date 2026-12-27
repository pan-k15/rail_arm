"""How fast the speed scaling may change without any joint exceeding its acceleration limit."""


def ramp(scale, target, dt, velocity, acceleration, limit, max_rate, min_rate):
    """Next scale. velocity and acceleration are those of the unscaled trajectory at this moment."""
    sign = 1.0 if target > scale else -1.0
    rate = max_rate
    for v, a, a_max in zip(velocity, acceleration, limit):
        if abs(v) > 1e-3:
            # joint acceleration = scale^2 * a + rate * v
            towards = a if v > 0 else -a
            rate = min(rate, (a_max - sign * scale * scale * towards) / abs(v))
    step = sign * max(rate, min_rate) * dt
    return target if abs(target - scale) <= abs(step) else scale + step
