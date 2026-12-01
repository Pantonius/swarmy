"""Front-mounted proximity rays for walls and rectangular obstacles."""

import math

from swarmy.perception import Perception


class BumperSensor(Perception):
    """Return front, front-right, and front-left range readings."""

    ray_angles = (0, -35, 35)
    # Per-ray mount locations as (forward fraction, left fraction).
    ray_mounts = ((1, 0), (1, 0), (1, 0))

    def __init__(self, agent, environment, config):
        super().__init__(agent, environment)
        self.range = float(config.get('sensor_range', 65))
        self.mount_forward = float(config.get('sensor_mount_forward', 10))
        self.mount_side = float(config.get('sensor_mount_side', 8))

    @staticmethod
    def _ray_rectangle_distance(x, y, dx, dy, rectangle, max_distance):
        """Return ray distance to an axis-aligned rectangle, capped at range."""
        t_enter, t_exit = 0.0, max_distance
        for origin, direction, low, high in (
            (x, dx, rectangle.left, rectangle.right),
            (y, dy, rectangle.top, rectangle.bottom),
        ):
            if abs(direction) < 1e-12:
                if not low <= origin <= high:
                    return max_distance
                continue
            first, second = (low - origin) / direction, (high - origin) / direction
            if first > second:
                first, second = second, first
            t_enter, t_exit = max(t_enter, first), min(t_exit, second)
            if t_enter > t_exit:
                return max_distance
        return min(max_distance, max(0.0, t_enter))

    def sensor(self):
        x, y, heading = self.agent.get_position()
        rectangles = [item[1] for item in self.environment.get_static_rectangle_list()]
        heading_radians = math.radians(heading)
        forward_x, forward_y = math.sin(heading_radians), math.cos(heading_radians)
        left_x, left_y = math.cos(heading_radians), -math.sin(heading_radians)
        distances = []

        mounts = self.ray_mounts
        if mounts is None:
            mounts = ((1, 0),) * len(self.ray_angles)

        for angle_offset, (forward_fraction, left_fraction) in zip(self.ray_angles, mounts):
            origin_x = x + forward_x * self.mount_forward * forward_fraction + left_x * self.mount_side * left_fraction
            origin_y = y + forward_y * self.mount_forward * forward_fraction + left_y * self.mount_side * left_fraction
            ray_angle = math.radians(heading + angle_offset)
            dx, dy = math.sin(ray_angle), math.cos(ray_angle)
            distance = min(
                (self._ray_rectangle_distance(origin_x, origin_y, dx, dy, rect, self.range)
                 for rect in rectangles),
                default=self.range,
            )
            distance = min(self.range, distance)
            end = (origin_x + dx * distance, origin_y + dy * distance)
            self.environment.add_dynamic_line_object(
                ((220, 60, 60), (origin_x, origin_y), end)
            )
            distances.append(distance)

        return distances
