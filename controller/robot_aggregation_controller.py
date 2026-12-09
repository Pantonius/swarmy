"""Aggregate toward the nearest robot while retaining timed stop behavior."""

import math

from controller.robot_timed_stop_controller import RobotTimedStopController


class RobotAggregationController(RobotTimedStopController):
    """Steer toward the nearest neighbor whenever the robot is moving."""

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.aggregation_turn_rate = float(config.get('aggregation_turn_rate', 8.0))

    def _move_or_reflect(self, x, y):
        departing = self.movement_steps_remaining > 0

        if not departing:
            nearest = None
            nearest_distance_squared = float('inf')
            for other in getattr(self.agent.environment, 'agent_list', ()):
                if other is self.agent:
                    continue
                other_x, other_y, _ = other.get_position()
                dx, dy = other_x - x, other_y - y
                distance_squared = dx * dx + dy * dy
                if distance_squared < nearest_distance_squared:
                    nearest_distance_squared = distance_squared
                    nearest = (dx, dy)

            if nearest is not None and nearest_distance_squared > 1e-12:
                dx, dy = nearest
                target_heading = math.degrees(math.atan2(dx, dy)) % 360
                current_heading = self.agent.get_position()[2]
                difference = (target_heading - current_heading + 180) % 360 - 180
                turn = max(-self.aggregation_turn_rate, min(self.aggregation_turn_rate, difference))
                self.agent.set_position(x, y, (current_heading + turn) % 360)

        # Use the shared border reflection and collision-protected movement.
        return super()._move_or_reflect(x, y)
