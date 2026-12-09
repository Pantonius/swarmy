"""Wait after detection, then make one randomized departure attempt."""

import random

from controller.robot_stop_controller import RobotStopController


class RobotTimedStopController(RobotStopController):
    """Apply configured waits and a single-step randomized departure."""

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.wait_duration_steps = max(1, int(config.get('robot_wait_time_steps', 180)))
        self.minimum_movement_steps = max(
            1, int(config.get('robot_minimum_movement_steps', 60))
        )
        self.waiting_steps_remaining = 0
        self.movement_steps_remaining = 0

    def controller(self):
        x, y, _ = self.agent.get_position()
        nearest_robot = self._nearest_robot(x, y)
        self._show_detection(x, y, nearest_robot)

        if self.waiting_steps_remaining > 0:
            self.waiting_steps_remaining -= 1
            if self.waiting_steps_remaining == 0:
                self._start_departure()
            return

        if self.movement_steps_remaining > 0:
            move_result = self._move_or_reflect(x, y)
            if move_result is True:
                self.movement_steps_remaining -= 1
            elif move_result is False:
                # Another robot blocked this departure. Wait again, then make
                # one new random turn before trying to leave once more.
                self.movement_steps_remaining = 0
                self._start_wait(x, y)
            return

        if nearest_robot is not None:
            # The detection timestep is the first timestep of the wait period.
            self._start_wait(x, y)
            return

        self._move_or_reflect(x, y)

    def _start_departure(self):
        """Choose one random heading and start the minimum movement interval."""
        self.movement_steps_remaining = self.minimum_movement_steps
        if self.config.get('random_departure_direction', True):
            x, y, heading = self.agent.get_position()
            self.agent.set_position(x, y, (heading + random.uniform(-180.0, 180.0)) % 360)

    def _start_wait(self, x, y):
        """Scale the base wait by the number of nearby robots."""
        nearby_count = self._count_nearby_robots(x, y)
        multiplier = max(1, nearby_count)
        wait_steps = self.wait_duration_steps * multiplier
        # The detection or blocked-move timestep counts as the first wait step.
        self.waiting_steps_remaining = wait_steps - 1
        if self.waiting_steps_remaining == 0:
            self._start_departure()
