from swarmy.actuation import Actuation


class WallFollowingController(Actuation):
    """
    Right-hand wall follower using the two forward-facing proximity sensors
    (sensors/proximity_sensor.py, values in [0, 1], 1 = touching, 0 = nothing in range).

    States:
        SEARCH  - nothing sensed: drive straight until a sensor picks up a wall
        FOLLOW  - keep the wall on the right:
                  * front-left sensor above `front_threshold` -> obstacle ahead (concave corner,
                    other robot): stop and turn left until it is clear
                  * otherwise P-control on the right sensor: steer so that it reads `target`
                    (too close -> turn left, too far / lost -> turn right, which also takes
                    the robot around convex corners)
    If nothing is sensed for `lost_wall_steps` steps while following, go back to SEARCH.

    Because the right ray points forward-right, its reading depends on both the distance to
    the wall and the angle towards it, so it already "looks ahead" and damps oscillations.

    config keys (all optional, defaults in brackets). Distances are in px along a ray, measured
    from the body edge, and are converted to readings with proximity_sensor_depth:
        wall_target_distance   distance the right ray should read (set-point)            [40]
        wall_front_clearance   left-ray distance below which the robot turns on the spot  [32]
        wall_minimum_distance  right-ray distance below which the robot turns on the spot [20]
        wall_steering_gain     P gain [deg/step per unit reading error]                  [15]
        wall_steering_rate     max steering rate while following [deg/step]               [5]
        wall_corner_turn_rate  in-place turn rate when blocked [deg/step]                 [6]
        wall_search_turn_rate  right arc rate when the wall is lost [deg/step]            [2]
        wall_lost_steps        steps without a reading before going back to SEARCH      [200]
    """

    SEARCH = 0
    FOLLOW = 1

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.linear_velocity = config['default_velocity']   # forward speed [px/step]

        depth = float(config.get('proximity_sensor_depth', 80))

        def reading(distance):
            """Proximity reading for an obstacle `distance` px along a ray from the body edge."""
            return max(0.0, 1 - float(distance) / depth)

        self.target = reading(config.get('wall_target_distance', 40))           # desired right-sensor reading
        self.gain = float(config.get('wall_steering_gain', 15))                 # P gain [deg/step per unit error]
        self.max_turn = float(config.get('wall_steering_rate', 5))              # max steering rate while following [deg/step]
        self.front_threshold = reading(config.get('wall_front_clearance', 32))  # left reading above this = obstacle ahead
        self.too_close = reading(config.get('wall_minimum_distance', 20))       # right reading above this = stop and turn
        self.avoid_turn = float(config.get('wall_corner_turn_rate', 6))         # in-place turn rate when blocked [deg/step]
        self.search_turn = float(config.get('wall_search_turn_rate', 2))        # right arc when the wall is lost [deg/step]
                                        # (arc must be wider than the sensor range, or it circles forever)

        self.lost_wall_steps = int(config.get('wall_lost_steps', 200))
        self.state = self.SEARCH
        self.steps_without_wall = 0

        self.sensor_index = None        # position of the proximity reading in get_perception()

    def read_proximity(self):
        """Return (left, right) from the proximity sensor, wherever it sits in the sensor list."""
        perception = self.agent.get_perception()
        if self.sensor_index is None:
            self.sensor_index = next(i for i, value in enumerate(perception)
                                     if isinstance(value, tuple))
        return perception[self.sensor_index]

    def controller(self):
        """
        This function overwrites the abstract method of the robot controller.
        These functions might help:
        - self.step_forward(velocity)
        - self.step_backward(velocity)
        - self.turn_right(angular_velocity)
        - self.turn_left(angular_velocity)
        - x, y, heading = self.agent.get_position() # returns the current position and heading of the robot
        - self.agent.set_position(new_x, new_y, heading) # set the new position of the robot
        - self.agent.get_perception() # returns the ID of the robot followed by the values of each sensor's sensor()
        """
        left, right = self.read_proximity()

        if left > 0 or right > 0:
            self.state = self.FOLLOW
            self.steps_without_wall = 0
        elif self.state == self.FOLLOW:
            self.steps_without_wall += 1
            if self.steps_without_wall > self.lost_wall_steps:
                self.state = self.SEARCH

        if self.state == self.SEARCH:
            self.step_forward(self.linear_velocity)
            return

        # obstacle ahead or much too close to the wall: turn away on the spot
        if left > self.front_threshold or right > self.too_close:
            self.turn_left(self.avoid_turn)
            return

        if right == 0:
            if left > 0:
                # wall only on the left: swing left so it ends up on the right side
                self.turn_left(self.max_turn)
            else:
                # wall lost (e.g. convex corner): gentle right arc to find it again
                self.turn_right(self.search_turn)
            self.step_forward(self.linear_velocity)
            return

        # P-control on the right sensor
        error = right - self.target          # > 0: too close, < 0: too far
        turn = max(-self.max_turn, min(self.max_turn, self.gain * error))
        if turn > 0:
            self.turn_left(turn)
        else:
            self.turn_right(-turn)
        self.step_forward(self.linear_velocity)

    def torus(self):
        """
        Implement torus world by manipulating the robot position. Again self.agent.get_position and self.agent.set_position might be useful
        """
        x, y, heading = self.agent.get_position()

        """ Implement torus world by manipulating the robot position, here."""

        self.agent.set_position(x, y, heading)
