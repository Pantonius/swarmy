import math
import random

import numpy as np

from swarmy.actuation import Actuation

class ReynoldsController(Actuation):
    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.rs = float(config.get('reynolds_rs', 40.0))
        self.ra = float(config.get('reynolds_ra', 100.0))
        self.rc = float(config.get('reynolds_rc', 100.0))
        self.ws = float(config.get('reynolds_ws', 50.0))
        self.wa = float(config.get('reynolds_wa', 1.0))
        self.wc = float(config.get('reynolds_wc', 0.02))
        self.v0 = float(config.get('reynolds_v0', config.get('default_velocity', 2.0)))
        self.max_turn = float(config.get('reynolds_max_turn', 10.0))
        self.noise = float(config.get('reynolds_noise', 0.0))

    def velocity(self, agent=None):
        """Velocity vector of `agent` (default: own robot): v0 in the heading direction."""
        _, _, heading = (agent or self.agent).get_position()
        return self.v0 * np.array([math.sin(math.radians(heading)), math.cos(math.radians(heading))])

    def controller(self):
        environment = self.agent.environment
        vel_i = self.velocity()

        sep = np.zeros(2)
        ali = np.zeros(2)
        coh = np.zeros(2)
        n_align = 0
        n_coh = 0

        for other, dx, dy, dist in environment.neighbours(self.agent, max(self.rs, self.ra, self.rc)):
            # ignore if id
            if dist == 0:
                continue
            
            d = np.array([dx, dy])

            # seperation
            if dist < self.rs:
                sep -= d / dist ** 2
            # alignment
            if dist < self.ra:
                ali += self.velocity(other)
                n_align += 1
            # cohesion
            if dist < self.rc:
                coh += d                    # relative position: mean(p_j) - p_i = mean(p_j - p_i), also across edges
                n_coh += 1

        # mean alignment force
        if n_align > 0:
            ali = ali / n_align - vel_i
        # mean cohesion force
        if n_coh > 0:
            coh = coh / n_coh

        v_des = self.ws * sep + self.wa * ali + self.wc * coh
        if np.linalg.norm(v_des) < 1e-6:
            v_des = vel_i

        # heading convention: direction vector = (sin h, cos h)
        desired = math.degrees(math.atan2(v_des[0], v_des[1]))

        # Task 4.2 b): heading noise
        if self.noise > 0:
            desired += math.degrees(random.uniform(-self.noise / 2, self.noise / 2))

        # turn towards desired heading
        _, _, heading = self.agent.get_position()
        turn = (desired - heading + 180.0) % 360.0 - 180.0
        turn = max(-self.max_turn, min(self.max_turn, turn))

        if turn >= 0:
            self.turn_left(turn)
        else:
            self.turn_right(-turn)
        
        self.step_forward(self.v0)

    def torus(self):
        """Wrapping is done by ToroidalEnvironment.update()."""
        return None
