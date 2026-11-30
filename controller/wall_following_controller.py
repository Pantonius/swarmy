"""Right-wall follower with forward collision avoidance."""

from swarmy.actuation import Actuation


class WallFollowingController(Actuation):
    """Follow a wall on the robot's right while maintaining a clearance gap."""

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.linear_velocity = float(config.get('default_velocity', 2.5))
        self.target_distance = float(config.get('wall_target_distance', 28.0))
        self.distance_tolerance = float(config.get('wall_distance_tolerance', 5.0))
        self.front_clearance = float(config.get('wall_front_clearance', 30.0))
        self.steering_rate = float(config.get('wall_steering_rate', 2.0))
        self.corner_turn_rate = float(config.get('wall_corner_turn_rate', 8.0))

    def controller(self):
        # Sensor order: forward, forward-right, right side.
        front_distance, _, right_distance = self.agent.get_perception()[1]

        if front_distance <= self.front_clearance:
            # Turn left in place until the path ahead clears; the wall ahead
            # then becomes the wall on the robot's right after the corner.
            self.turn_left(self.corner_turn_rate)
            return

        if right_distance > self.target_distance + self.distance_tolerance:
            # Too far from (or not yet alongside) the right-hand wall.
            self.turn_right(self.steering_rate)
        elif right_distance < self.target_distance - self.distance_tolerance:
            # Too close: steer left to restore the clearance gap.
            self.turn_left(self.steering_rate)

        self.step_forward(self.linear_velocity)

    def torus(self):
        """Keep the arena bounded; wall following uses physical boundaries."""
        return None
