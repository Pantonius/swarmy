from dataclasses import dataclass
import math
import random

from swarmy.perception import Perception


@dataclass
class SoundSource:
    """One robot heard by the sonic sensor."""
    frequency: float    # Hz, the same for every robot
    intensity: float    # in (0, 1], 1 = bodies touching, falls off with distance
    bearing: float      # degrees relative to own heading, in (-180, 180], positive = left
    distance: float     # surface-to-surface gap in px (ground truth, for analysis only)


class SonicSensor(Perception):
    """
    Omnidirectional microphone that hears the tone every other robot emits.

    Every robot continuously emits a tone at the same frequency
    (`sonic_frequency`), so robots cannot tell each other apart. The sensor picks
    up every tone whose source is within `sonic_sensor_range` px (body edge to
    body edge).

    Loudness follows an inverse-square law on the gap between the two bodies:
        intensity = 1 / (1 + (gap / sonic_sensor_falloff)^2)
    which is 1.0 when the bodies touch and 0.5 at a gap of `sonic_sensor_falloff`.
    Optional Gaussian noise (std `sonic_sensor_noise`) is added to the intensity.
    Sound passes through walls (no occlusion).

    sensor() returns a list of SoundSource, loudest first; an empty list means
    silence. It deliberately returns a list (not a tuple) so controllers that
    look for the proximity sensor's (left, right) tuple are not confused.

    config.yaml (all optional):
        sonic_sensor_range:    max hearing distance in px (default 100)
        sonic_sensor_falloff:  gap in px at which intensity halves (default 40)
        sonic_sensor_noise:    std of Gaussian intensity noise (default 0.0)
        sonic_frequency:       frequency every robot emits in Hz (default 1000)
    """

    BODY_RADIUS = 15  # agents are 30x30 px

    def __init__(self, agent, environment, config):
        super().__init__(agent, environment)
        self.range = float(config.get('sonic_sensor_range', 100))
        self.falloff = float(config.get('sonic_sensor_falloff', 40))
        self.noise = float(config.get('sonic_sensor_noise', 0.0))
        self.frequency = float(config.get('sonic_frequency', 1000))

    def sensor(self):
        x, y, heading = self.agent.get_position()
        heard = []

        for other in getattr(self.environment, 'agent_list', []):
            if other is self.agent:
                continue
            ox, oy, _ = other.get_position()
            dx, dy = ox - x, oy - y
            gap = max(0.0, math.hypot(dx, dy) - 2 * self.BODY_RADIUS)
            if gap > self.range:
                continue

            intensity = 1.0 / (1.0 + (gap / self.falloff) ** 2)
            if self.noise > 0:
                intensity = min(1.0, max(0.0, intensity + random.gauss(0.0, self.noise)))
            if intensity <= 0:
                continue

            # same convention as the other sensors: direction vector = (sin h, cos h)
            absolute_bearing = math.degrees(math.atan2(dx, dy))
            bearing = (absolute_bearing - heading + 180.0) % 360.0 - 180.0
            heard.append(SoundSource(self.frequency, intensity, bearing, gap))

            # visualisation: line to every robot heard, darker = louder
            shade = int(200 * (1.0 - intensity))
            self.environment.add_dynamic_line_object([(shade, shade, 255), (x, y), (ox, oy)])

        # visualisation: hearing range around the robot
        self.environment.add_dynamic_circle_object(
            [(170, 170, 255) if heard else (220, 220, 220), (x, y), self.BODY_RADIUS + self.range, 1])

        heard.sort(key=lambda source: source.intensity, reverse=True)
        return heard
