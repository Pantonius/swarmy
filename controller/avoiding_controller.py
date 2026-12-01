"""Reactive forward motion with two-ray proximity-based obstacle avoidance."""

import random

from swarmy.actuation import Actuation


class AvoidingController(Actuation):
    """
    Obstacle avoidance with the two forward-facing proximity sensors
    (sensors/proximity_sensor.py, values in [0, 1], 1 = touching, 0 = nothing in range).

    - Free space: drive straight at full speed.
    - Something sensed: steer away from the side with the higher reading
      (turn rate ~ left - right) and slow down the closer the obstacle is.
    - Blocked (any reading above `stop_threshold`): stop and turn on the spot.
      The turn direction is chosen once (away from the closer side, random on a tie)
      and kept until the way is clear, so the robot does not dither left/right in
      front of a wall it approached head-on.

    config keys (all optional, defaults in brackets):
        avoidance_distance          (px) obstacle distance along a ray, measured from the body
                                    edge, below which the robot turns on the spot         [32]
        avoidance_turn_rate         (deg/step) in-place turn rate when blocked             [8]
        avoidance_steering_gain     (deg/step per unit of left - right reading)           [20]
        avoidance_max_steering      (deg/step) max steering rate while driving             [8]
        avoidance_min_speed_factor  slowest driving speed as a fraction of default_velocity [0.3]
    The distance is converted to a reading threshold with proximity_sensor_depth.
    """

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.linear_velocity = config['default_velocity']   # max forward speed [px/step]

        depth = float(config.get('proximity_sensor_depth', 80))
        avoidance_distance = float(config.get('avoidance_distance', 32))

        self.turn_gain = float(config.get('avoidance_steering_gain', 20))      # [deg/step] per unit of (left - right)
        self.max_turn = float(config.get('avoidance_max_steering', 8))         # max steering rate while driving [deg/step]
        self.stop_threshold = max(0.0, 1 - avoidance_distance / depth)       # any reading above this -> turn on the spot
        self.avoid_turn = float(config.get('avoidance_turn_rate', 8))          # in-place turn rate when blocked [deg/step]
        self.min_speed_factor = float(config.get('avoidance_min_speed_factor', 0.3))  # slowest speed / linear_velocity

        self.blocked_direction = None   # 'left' / 'right' while turning on the spot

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
        closest = max(left, right)

        # blocked: turn on the spot, keeping the direction until the way is clear
        if closest > self.stop_threshold:
            if self.blocked_direction is None:
                if left > right:
                    self.blocked_direction = 'right'
                elif right > left:
                    self.blocked_direction = 'left'
                else:
                    self.blocked_direction = random.choice(['left', 'right'])
            if self.blocked_direction == 'left':
                self.turn_left(self.avoid_turn)
            else:
                self.turn_right(self.avoid_turn)
            return
        self.blocked_direction = None

        # steer away from the closer side (left obstacle -> turn right and vice versa)
        turn = max(-self.max_turn, min(self.max_turn, self.turn_gain * (left - right)))
        if turn > 0:
            self.turn_right(turn)
        elif turn < 0:
            self.turn_left(-turn)

        # slow down near obstacles
        speed_factor = max(self.min_speed_factor, 1 - closest)
        self.step_forward(self.linear_velocity * speed_factor)

    def torus(self):
        """Keep the rectangular arena bounded; do not wrap across its edges."""
        return None
