"""Random-bouncing motion for the vacuum-cleaning strategy."""

import random

from swarmy.actuation import Actuation


class RandomBouncingController(Actuation):
    """Move straight until the forward sensor detects an obstacle, then bounce."""

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.linear_velocity = float(config.get('default_velocity', 2.5))
        self.trigger_distance = float(config.get('avoidance_distance', 38.0))
        self.minimum_turn = float(config.get('random_bounce_min_turn', 45.0))
        self.maximum_turn = float(config.get('random_bounce_max_turn', 135.0))

    def controller(self):
        front_distance = self.agent.get_perception()[1][0]
        if front_distance <= self.trigger_distance:
            turn_angle = random.uniform(self.minimum_turn, self.maximum_turn)
            if random.random() < 0.5:
                self.turn_left(turn_angle)
            else:
                self.turn_right(turn_angle)
        else:
            self.step_forward(self.linear_velocity)

    def torus(self):
        """Keep the arena bounded; bouncing turns are the boundary response."""
        return None
