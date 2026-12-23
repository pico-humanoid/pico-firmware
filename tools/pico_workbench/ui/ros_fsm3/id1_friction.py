"""Single ID 1 bench cycle. Pure setpoint calculation, no transport or enabling."""
import math

LEG_S = 3.8
STEP_MRAD = 15
MAX_FF_MNM = 120


class FrictionTrial:
    """One forward/return pair with independent settling and limited feedforward."""

    def __init__(self, origin_rad):
        if not math.isfinite(origin_rad):
            raise ValueError("invalid origin")
        self.origin = round(1000 * origin_rad)
        self.leg = None
        self.last_t = -1.
        self.settled = False

    def sample(self, t, position, velocity):
        """Return absolute target (rad) and signed feedforward (Nm) for fresh data."""
        if not all(map(math.isfinite, (t, position, velocity))) or not 0 <= t <= 2*LEG_S or t < self.last_t:
            raise ValueError("invalid feedback or trial time")
        self.last_t = t
        reverse = t >= LEG_S
        if reverse != self.leg:
            self.settled = False
            self.leg = reverse
        direction = -1 if reverse else 1
        elapsed = t - (LEG_S if reverse else 0.)
        travel = round(STEP_MRAD * (1-math.cos(math.pi*min(elapsed/.75, 1.)))/2)
        target = self.origin + (STEP_MRAD - travel if reverse else travel)
        error = direction * (target - round(position * 1000))
        # No assistance during the cosine ramp or final unassisted measurement.
        envelope = min(1., (elapsed-.95)/.95, (3.30-elapsed)/.20)
        if envelope <= 0:
            return target/1000, 0.
        # Stop at 2 mrad; don't chatter with 1 mrad feedback quantisation.
        if error <= 2:
            self.settled = True
        elif error >= 5:
            self.settled = False
        if self.settled or direction * velocity >= .055:
            return target/1000, 0.
        # Reduce assistance near the goal. Never drive through the endpoint.
        taper = min(1., (error-2)/4)
        return target/1000, direction * round(MAX_FF_MNM * envelope * taper)/1000
