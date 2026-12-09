"""Stop moving while another robot is within the detection radius."""

import math

from swarmy.actuation import Actuation


class RobotStopController(Actuation):
    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.linear_velocity = float(config.get('default_velocity', 2.5))
        self.detection_distance = float(config.get('robot_detection_distance', 38.0))

    def controller(self):
        x, y, _ = self.agent.get_position()
        nearest_robot = self._nearest_robot(x, y)

        self._show_detection(x, y, nearest_robot)

        if nearest_robot is not None:
            return  # Stop in place while a robot is nearby.

        self._move_or_reflect(x, y)

    def _nearest_robot(self, x, y):
        nearest_robot = None
        nearest_distance_squared = self.detection_distance ** 2

        for other in getattr(self.agent.environment, 'agent_list', ()):
            if other is self.agent:
                continue

            other_x, other_y, _ = other.get_position()
            distance_squared = (other_x - x) ** 2 + (other_y - y) ** 2
            if distance_squared <= nearest_distance_squared:
                nearest_distance_squared = distance_squared
                nearest_robot = other
        return nearest_robot

    def _count_nearby_robots(self, x, y):
        """Count other robot centers inside the configured detection radius."""
        radius_squared = self.detection_distance ** 2
        count = 0
        for other in getattr(self.agent.environment, 'agent_list', ()):
            if other is self.agent:
                continue
            other_x, other_y, _ = other.get_position()
            if (other_x - x) ** 2 + (other_y - y) ** 2 <= radius_squared:
                count += 1
        return count

    def _show_detection(self, x, y, nearest_robot):
        detected = nearest_robot is not None
        if self.config.get('show_robot_detection', True):
            color = (225, 65, 65) if detected else (50, 145, 210)
            self.agent.environment.add_dynamic_circle_object(
                (color, (round(x), round(y)), round(self.detection_distance), 1)
            )
            if detected:
                other_x, other_y, _ = nearest_robot.get_position()
                self.agent.environment.add_dynamic_line_object(
                    ((225, 65, 65), (round(x), round(y)), (round(other_x), round(other_y)))
                )

    def _move_or_reflect(self, x, y):
        if self._would_cross_border(x, y):
            return None  # The heading was reflected; this was not a robot blockage.

        return self.step_forward(self.linear_velocity)

    def _would_cross_border(self, x, y):
        """Reflect the heading before a forward step would cross the arena edge."""
        heading = self.agent.get_position()[2]
        velocity = self.linear_velocity
        heading_radians = math.radians(heading)
        next_x = x + velocity * math.sin(heading_radians)
        next_y = y + velocity * math.cos(heading_radians)
        margin = float(self.config.get('robot_border_margin', 35.0))
        width = float(self.config['world_width'])
        height = float(self.config['world_height'])

        hit_vertical_border = next_x < margin or next_x > width - margin
        hit_horizontal_border = next_y < margin or next_y > height - margin
        if not (hit_vertical_border or hit_horizontal_border):
            return False

        if hit_vertical_border:
            heading = (-heading) % 360
        if hit_horizontal_border:
            heading = (180 - heading) % 360
        self.agent.set_position(x, y, heading)
        return True

    def torus(self):
        """Keep the rectangular arena bounded; do not wrap at its edges."""
        return None
