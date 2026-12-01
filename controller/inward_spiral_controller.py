"""Slow-drift spiral: acquire a corner, follow its wall, and curve inward."""

import math

from swarmy.actuation import Actuation


class InwardSpiralController(Actuation):
    """
    Follow a right-hand wall with a tiny continuous turn away from it.

    Uses the two forward-facing proximity sensors (sensors/proximity_sensor.py,
    values in [0, 1], 1 = touching, 0 = nothing in range); the left ray points
    forward-left, the right ray forward-right.

    Phases:
        find_corner  - drive to the nearest corner (odometry), turning on the spot
                       away from the closer side if a reading exceeds
                       `spiral_front_threshold`
        follow_wall  - keep the wall on the right and turn left by
                       `spiral_drift_degrees_per_step` every step, so the path slowly
                       curves into the arena. Turn left on the spot when the left ray
                       sees an obstacle ahead (`spiral_front_threshold`, wall corners)
                       or the right ray gets too close (`spiral_side_threshold`).
    """

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.config = config
        self.speed = float(config.get('default_velocity', 1.5))
        self.robot_radius = float(config.get('robot_radius', 15))
        self.wall_thickness = 8
        self.wall_clearance = float(config.get('wall_target_distance', 28))
        self.front_threshold = float(config.get('spiral_front_threshold', 0.6))
        self.side_threshold = float(config.get('spiral_side_threshold', 0.5))
        self.navigation_turn_rate = float(config.get('spiral_navigation_turn_rate', 8))
        self.corner_turn_rate = float(config.get('spiral_corner_turn_rate', 8))
        self.drift_degrees_per_step = float(config.get('spiral_drift_degrees_per_step', 0.01))

        self.phase = 'find_corner'
        self.corner = None
        self.corner_heading = None
        self.drift_steps = 0
        self.corner_turns = 0
        self.corner_arrivals = 0
        self.corner_restarts = 0
        self.route_initialized = False

        self.sensor_index = None        # position of the proximity reading in get_perception()

    def read_proximity(self):
        """Return (left, right) from the proximity sensor, wherever it sits in the sensor list."""
        perception = self.agent.get_perception()
        if self.sensor_index is None:
            self.sensor_index = next(i for i, value in enumerate(perception)
                                     if isinstance(value, tuple))
        return perception[self.sensor_index]

    @staticmethod
    def _angle_error(target, current):
        return (target - current + 180) % 360 - 180

    def _initialize_route(self):
        if self.route_initialized:
            self.corner_restarts += 1
        self.route_initialized = True
        width, height = self.config['world_width'], self.config['world_height']
        # Stand far enough inside each boundary to keep the robot at the
        # intended right-side clearance from the wall.
        margin = self.robot_radius + self.wall_thickness + self.wall_clearance
        corners = (
            ((margin, margin), 0),                    # top-left, travel down
            ((margin, height - margin), 90),           # bottom-left, travel right
            ((width - margin, height - margin), 180),  # bottom-right, travel up
            ((width - margin, margin), 270),            # top-right, travel left
        )
        x, y, _ = self.agent.get_position()
        self.corner, self.corner_heading = min(
            corners, key=lambda item: math.hypot(item[0][0] - x, item[0][1] - y)
        )

    def _move_to_corner(self, left, right):
        if max(left, right) > self.front_threshold:
            # turn away from the closer side
            if left <= right:
                self.turn_left(self.corner_turn_rate)
            else:
                self.turn_right(self.corner_turn_rate)
            return

        x, y, heading = self.agent.get_position()
        dx, dy = self.corner[0] - x, self.corner[1] - y
        if math.hypot(dx, dy) <= 12:
            self.agent.set_position(x, y, self.corner_heading)
            self.phase = 'follow_wall'
            self.corner_arrivals += 1
            return

        target_heading = math.degrees(math.atan2(dx, dy))
        error = self._angle_error(target_heading, heading)
        turn = max(-self.navigation_turn_rate, min(self.navigation_turn_rate, error))
        if turn > 0:
            self.turn_left(turn)
        elif turn < 0:
            self.turn_right(-turn)

        if abs(error) <= self.navigation_turn_rate:
            self.step_forward(self.speed)

    def _follow_wall(self, left, right):
        if left > self.front_threshold:
            # The next boundary becomes the right-hand wall after this turn.
            self.corner_turns += 1
            self.turn_left(self.corner_turn_rate)
            return

        if right > self.side_threshold:
            # The forward-right ray usually sees the next wall first, so this also
            # handles wall corners while still moving; it also keeps a safe gap
            # if the robot gets too close to the right-hand wall.
            self.corner_turns += 1
            self.turn_left(self.corner_turn_rate)
        else:
            # A fixed 0.01-degree bias per timestep makes a very wide arc away
            # from the right-hand wall instead of snapping to a smaller circle.
            self.turn_left(self.drift_degrees_per_step)
            self.drift_steps += 1
        self.step_forward(self.speed)

    def controller(self):
        if self.corner is None:
            self._initialize_route()

        left, right = self.read_proximity()
        if self.phase == 'find_corner':
            self._move_to_corner(left, right)
        else:
            self._follow_wall(left, right)

    def torus(self):
        """The arena is bounded; positions do not wrap around."""
        return None
