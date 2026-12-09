"""Move forward while clear and turn away from nearby robots."""

import math

from swarmy.actuation import Actuation


class RobotAvoidanceController(Actuation):
    """Avoid other agents using their positions in the shared environment."""

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.linear_velocity = float(config.get('default_velocity', 2.5))
        self.turn_rate = float(config.get('robot_avoidance_turn_rate', 8.0))
        self.trigger_distance = float(config.get('robot_avoidance_distance', 38.0))

    def _nearest_robot_bearing(self):
        """Return the bearing to the nearest other robot, or None if isolated."""
        x, y, heading = self.agent.get_position()
        nearest = None

        for other in getattr(self.agent.environment, 'agent_list', ()):
            if other is self.agent:
                continue

            other_x, other_y, _ = other.get_position()
            dx = other_x - x
            dy = other_y - y
            distance_squared = dx * dx + dy * dy
            if nearest is None or distance_squared < nearest[0]:
                # Headings are measured clockwise from north in this simulator.
                bearing = (math.degrees(math.atan2(dx, dy)) - heading + 180) % 360 - 180
                nearest = (distance_squared, bearing)

        if nearest is None:
            return None, None

        return math.sqrt(nearest[0]), nearest[1]

    def controller(self):
        distance, bearing = self._nearest_robot_bearing()
        if distance is not None and distance <= self.trigger_distance:
            # Turn away from the neighbor. A centered neighbor gets a stable
            # right turn so the robot does not stall while facing it.
            if bearing > 0:
                self.turn_right(self.turn_rate)
            else:
                self.turn_left(self.turn_rate)
            return

        self.step_forward(self.linear_velocity)

    def torus(self):
        """Keep the world bounded at its rectangular edges."""
        return None
