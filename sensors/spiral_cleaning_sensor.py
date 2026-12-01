"""Proximity fan with a perpendicular ray for the slow-drift cleaner."""

from sensors.bumper_sensor import BumperSensor


class SpiralCleaningSensor(BumperSensor):
    """Return forward, two forward diagonals, and right-side distances."""

    # The final ray points to the right-hand wall in Swarmy's heading convention.
    ray_angles = (0, -35, 35, -90)
    # The forward fan sits between the wheels; the last ray is mounted on the right flank.
    ray_mounts = ((1, 0), (1, 0), (1, 0), (0, -1))
