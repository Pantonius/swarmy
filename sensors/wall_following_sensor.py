"""Forward and right-side range rays for the wall-following behavior."""

from sensors.bumper_sensor import BumperSensor


class WallFollowingSensor(BumperSensor):
    """Report forward, forward-right, and right-side distances in that order."""

    # BumperSensor's angles are relative to the robot's heading. Negative
    # offsets point to the robot's right in Swarmy's coordinate convention.
    ray_angles = (0, -45, -90)
    # Both forward rays sit between the wheels; the side ray is on the right flank.
    ray_mounts = ((1, 0), (1, 0), (0, -1))
