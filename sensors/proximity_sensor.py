from swarmy.perception import Perception
import pygame
import math


class ProximitySensor(Perception):
    """
    Two forward-facing proximity sensors (left and right).

    Each sensor is a ray that starts at the robot's body edge and points forward,
    rotated by +/- `angle` degrees from the heading. sensor() returns a tuple
    (left, right) with values normalised to [0, 1]:
        0.0 -> nothing within `depth` pixels
        1.0 -> obstacle touching the body edge
    in between the value falls off linearly with distance.

    config.yaml (optional):
        proximity_sensor_depth: max sensing distance in px (default 80)
        proximity_sensor_angle: ray angle from heading in degrees (default 30)
    """

    BODY_RADIUS = 15  # agents are 30x30 px, rays start at the body edge

    def __init__(self, agent, environment, config):
        super().__init__(agent, environment)
        self.config = config
        self.depth = config.get('proximity_sensor_depth', 80)
        self.angle = config.get('proximity_sensor_angle', 30)

    def sensor(self):
        x, y, heading = self.agent.get_position()

        # all objects in arena: other robots + walls
        objects = [rect for idx, rect in enumerate(self.environment.get_agent_object())
                   if idx != self.agent.unique_id]  # skip the robot itself
        objects += [wall[1] for wall in self.environment.get_static_rectangle_list()]

        left = self._measure(x, y, heading + self.angle, objects)
        right = self._measure(x, y, heading - self.angle, objects)
        return left, right

    def _measure(self, x, y, direction, objects):
        """Cast one ray and return the normalised proximity value in [0, 1]."""
        dx = math.sin(math.radians(direction))
        dy = math.cos(math.radians(direction))
        start = pygame.Vector2(x + dx * self.BODY_RADIUS, y + dy * self.BODY_RADIUS)
        end = pygame.Vector2(x + dx * (self.BODY_RADIUS + self.depth),
                             y + dy * (self.BODY_RADIUS + self.depth))

        # distance from the ray start to the nearest intersection
        nearest = self.depth
        for rect in objects:
            clipped = rect.clipline(start, end)
            if clipped:
                for point in clipped:
                    nearest = min(nearest, start.distance_to(point))

        value = 1.0 - nearest / self.depth

        # visualisation: ray in grey, red part up to the detected obstacle
        hit = start + (end - start) * (nearest / self.depth)
        self.environment.add_dynamic_line_object([(180, 180, 180), start, end])
        if value > 0:
            self.environment.add_dynamic_line_object([(255, 0, 0), start, hit])
            self.environment.add_dynamic_circle_object([(255, 0, 0), hit, 3, 0])

        return value
