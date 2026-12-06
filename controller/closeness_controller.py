import math
import random

from swarmy.actuation import Actuation
from sensors.proximity_sensor import ProximitySensor
from sensors.sonic_sensor import SonicSensor


class ClosenessController(Actuation):
    """
    Random walk that stops as soon as another robot is heard.

    Needs SonicSensor (sensors/sonic_sensor.py) and ProximitySensor
    (sensors/proximity_sensor.py) in the sensor list of workspace.py.

    Every step:
      1. Stop: if the loudest tone heard is above `closeness_stop_intensity`,
         do nothing. The check runs again every step, so the robot moves on
         once the other robot is out of earshot.
      2. Avoid obstacles: if a proximity reading exceeds `closeness_wall_threshold`,
         turn on the spot away from the closer side until the way is clear.

    The proximity sensor sees robots as well as walls. So that a robot ahead
    makes this robot stop instead of turning away, avoidance must only kick in
    at a distance where every robot is already heard:
        proximity_sensor_depth * (1 - closeness_wall_threshold) + PROXIMITY_MARGIN
            <= sonic_sensor_range
    Then anything that sets off the proximity sensor while nothing is heard is
    a wall or obstacle. The controller checks this on its first step and raises
    a ValueError if the configuration breaks it.
      3. Random walk: drive straight; with probability `closeness_turn_probability`
         per step, start a turn by a random angle up to `closeness_max_turn`
         degrees, either way, done at `closeness_turn_rate` deg/step.

    config.yaml (all optional):
        closeness_stop_intensity:   stop above this sound intensity, 0 = any sound (default 0.0)
        closeness_wall_threshold:   proximity value that counts as blocked (default 0.5)
        closeness_turn_probability: chance per step to start a random turn (default 0.02)
        closeness_max_turn:         largest random turn in degrees (default 180)
        closeness_turn_rate:        turning speed in deg/step (default 8)
    """

    # The proximity sensor treats robots as 30x30 squares, the sonic sensor as circles
    # of radius 15: a square's surface can be up to 15 * (sqrt(2) - 1) px closer.
    PROXIMITY_MARGIN = SonicSensor.BODY_RADIUS * (math.sqrt(2) - 1)

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.linear_velocity = float(config.get('default_velocity', 2.5))
        self.stop_intensity = float(config.get('closeness_stop_intensity', 0.0))
        self.wall_threshold = float(config.get('closeness_wall_threshold', 0.5))
        self.turn_probability = float(config.get('closeness_turn_probability', 0.02))
        self.max_turn = float(config.get('closeness_max_turn', 180.0))
        self.turn_rate = float(config.get('closeness_turn_rate', 8.0))

        self.remaining_turn = 0.0     # signed degrees left of the current random turn, + = left
        self.avoid_direction = None   # +1 left / -1 right while turning away from a wall
        self.stopped = False          # True while another robot is heard (for analysis/plots)

        # Sensors are created after the controller, so they are looked up on first use.
        self.sonic = None
        self.proximity = None

    def find_sensor(self, sensor_type):
        sensor = next((s for s in self.agent.perception if isinstance(s, sensor_type)), None)
        if sensor is None:
            raise RuntimeError(f'ClosenessController needs {sensor_type.__name__} in the sensor list')
        return sensor

    def check_sensor_ranges(self):
        """Make sure a robot is always heard before it can trigger obstacle avoidance."""
        trigger_distance = self.proximity.depth * (1.0 - self.wall_threshold)
        if trigger_distance + self.PROXIMITY_MARGIN > self.sonic.range:
            raise ValueError(
                f'ClosenessController: obstacle avoidance triggers at {trigger_distance:.1f} px '
                f'(proximity_sensor_depth * (1 - closeness_wall_threshold)), so robots further away than '
                f'sonic_sensor_range = {self.sonic.range:.1f} px would be avoided instead of stopped at. '
                f'Need proximity_sensor_depth * (1 - closeness_wall_threshold) <= '
                f'{self.sonic.range - self.PROXIMITY_MARGIN:.1f} px: lower proximity_sensor_depth, raise '
                f'closeness_wall_threshold or raise sonic_sensor_range.'
            )

    def controller(self):
        if self.sonic is None:
            self.sonic = self.find_sensor(SonicSensor)
            self.proximity = self.find_sensor(ProximitySensor)
            self.check_sensor_ranges()

        # 1. stop while another robot is heard
        sources = self.sonic.sensor()
        self.stopped = bool(sources) and sources[0].intensity > self.stop_intensity
        if self.stopped:
            self.remaining_turn = 0.0
            return

        self.walk()

    def walk(self):
        """Steps 2 and 3: obstacle avoidance, else random walk."""
        # 2. turn away from obstacles (any robot this close was heard in step 1, see check_sensor_ranges)
        left, right = self.proximity.sensor()
        if max(left, right) > self.wall_threshold:
            if self.avoid_direction is None:
                # turn away from the closer side, keep that direction until clear (no corner dithering)
                self.avoid_direction = -1 if left > right else 1
            self.turn(self.avoid_direction * self.turn_rate)
            return
        self.avoid_direction = None

        # 3. random walk
        if self.remaining_turn == 0.0 and random.random() < self.turn_probability:
            self.remaining_turn = random.uniform(-self.max_turn, self.max_turn)

        if self.remaining_turn != 0.0:
            step = max(-self.turn_rate, min(self.turn_rate, self.remaining_turn))
            self.remaining_turn -= step
            self.turn(step)
        else:
            self.step_forward(self.linear_velocity)

    def turn(self, angle):
        """Turn on the spot by `angle` degrees, positive = left."""
        if angle >= 0:
            self.turn_left(angle)
        else:
            self.turn_right(-angle)

    def torus(self):
        """The arena is walled; wall avoidance keeps the robot inside."""
        return None
