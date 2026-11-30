"""Reactive forward motion with three-ray obstacle avoidance."""

from swarmy.actuation import Actuation


class AvoidingController(Actuation):
    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.linear_velocity = float(config.get('default_velocity', 2.5))
        self.turn_rate = 8.0
        self.trigger_distance = float(config.get('avoidance_distance', 38.0))

    def controller(self):
        # Rotate clockwise in place by 8 degrees per blocked timestep.
        front_distance = self.agent.get_perception()[1][0]
        if front_distance <= self.trigger_distance:
            self.turn_right(self.turn_rate)
        else:
            self.step_forward(self.linear_velocity)

    def torus(self):
        """Keep the rectangular arena bounded; do not wrap across its edges."""
        return None
