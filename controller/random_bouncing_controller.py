"""Random-bouncing motion for the vacuum-cleaning strategy."""

import random

from swarmy.actuation import Actuation


class RandomBouncingController(Actuation):
    """
    Move straight until an obstacle is sensed, then bounce by a random angle.

    Uses the two forward-facing proximity sensors (sensors/proximity_sensor.py,
    values in [0, 1], 1 = touching, 0 = nothing in range). As soon as either
    reading exceeds `random_bounce_threshold`, the robot picks a random angle in
    [random_bounce_min_turn, random_bounce_max_turn] and a random direction, then
    turns on the spot at `random_bounce_turn_rate` deg/step until that angle is
    done. If the way is still blocked afterwards, it keeps turning in the same
    direction until it is clear, then drives straight again.
    """

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.linear_velocity = float(config.get('default_velocity', 2.5))
        self.trigger_threshold = float(config.get('random_bounce_threshold', 0.5))
        self.minimum_turn = float(config.get('random_bounce_min_turn', 45.0))
        self.maximum_turn = float(config.get('random_bounce_max_turn', 135.0))
        self.turn_rate = float(config.get('random_bounce_turn_rate', 8.0))
        self.bounces = 0

        self.turn_direction = None      # 'left' / 'right' while a bounce is in progress
        self.remaining_turn = 0.0       # degrees left of the current bounce

        self.sensor_index = None        # position of the proximity reading in get_perception()

    def read_proximity(self):
        """Return (left, right) from the proximity sensor, wherever it sits in the sensor list."""
        perception = self.agent.get_perception()
        if self.sensor_index is None:
            self.sensor_index = next(i for i, value in enumerate(perception)
                                     if isinstance(value, tuple))
        return perception[self.sensor_index]

    def controller(self):
        left, right = self.read_proximity()
        blocked = max(left, right) > self.trigger_threshold

        if self.turn_direction is None:
            if not blocked:
                self.step_forward(self.linear_velocity)
                return
            # start a new bounce: random angle and direction, chosen once
            self.bounces += 1
            self.remaining_turn = random.uniform(self.minimum_turn, self.maximum_turn)
            self.turn_direction = random.choice(('left', 'right'))

        if self.remaining_turn <= 0 and not blocked:
            # bounce finished and the way is clear
            self.turn_direction = None
            self.step_forward(self.linear_velocity)
            return

        # keep turning in the chosen direction (past the bounce angle while still blocked)
        step = min(self.turn_rate, self.remaining_turn) if self.remaining_turn > 0 else self.turn_rate
        self.remaining_turn -= step
        if self.turn_direction == 'left':
            self.turn_left(step)
        else:
            self.turn_right(step)

    def torus(self):
        """Keep the arena bounded; bouncing turns are the boundary response."""
        return None
