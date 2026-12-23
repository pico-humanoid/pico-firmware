"""ID 1 bench trial only. Does not open a link or issue commands."""


def return_feedforward(t, offset, velocity):
    """Seconds from trajectory start, signed position above origin (rad), rad/s."""
    if not 3.65 < t < 6.15 or offset <= .002 or velocity < -.055:
        return 0.0
    ramp = min(1., (t - 3.65) / .95, (6.15 - t) / .15)
    taper = min(1., (offset - .002) / .005)
    return -round(.12 * ramp * taper, 3)
