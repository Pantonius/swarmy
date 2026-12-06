import math
import random

import numpy as np

from swarmy.actuation import Actuation


class ReynoldsController(Actuation):
    """
    Reynolds-style flocking (separation, alignment, cohesion), following the
    FlockingController skeleton from the task sheet (controller/flocking_controller.py).

    Needs an environment with toroidal geometry (environment/toroidal_environment.py):
    neighbours are found with environment.neighbours(), so robots near opposite
    edges see each other.

    Every robot moves at constant speed v0 in the direction of its heading, so its
    velocity is v = v0 * (sin h, cos h). Every step, with d = shortest vector to a
    neighbour j and dist = |d| (centre to centre):
        separation  f_sep = -sum_{dist < r_s} d / dist^2        push away from close neighbours
        alignment   f_ali = mean_{dist < r_a} v_j - v_i         match the neighbours' velocity
        cohesion    f_coh = mean_{dist < r_c} p_j - p_i         move towards the local centre
        v* = w_s f_sep + w_a f_ali + w_c f_coh,   normalised to speed v0
    If v* is (almost) zero, e.g. no neighbours, the robot keeps its velocity.

    The new heading is the direction of v*, plus optional heading noise uniform in
    [-eta/2, eta/2] (added after the flocking forces, task 4.2 b). The robot then
    turns to it, at most `reynolds_max_turn` degrees per step, and steps forward by v0.
    The turn limit matters: turning instantly makes the separation kicks flip the
    heading back and forth, and no aligned flock forms.

    Robots are updated one after another (swarmy's loop), not synchronously.

    config.yaml (all optional):
        reynolds_rs, reynolds_ra, reynolds_rc:  interaction radii in px (default 40, 100, 100)
        reynolds_ws, reynolds_wa, reynolds_wc:  weights (default 50, 1, 0.02; the three forces have very
                                                different magnitudes in px, see the notebook)
        reynolds_v0:        speed in px/step (default: default_velocity)
        reynolds_max_turn:  largest turn per step in degrees, 180 = turn instantly (default 10)
        reynolds_noise:     heading noise intensity eta in radians (default 0)
    """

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
            if dist == 0:
                continue
            d = np.array([dx, dy])
            if dist < self.rs:
                sep -= d / dist ** 2
            if dist < self.ra:
                ali += self.velocity(other)
                n_align += 1
            if dist < self.rc:
                coh += d                    # relative position: mean(p_j) - p_i = mean(p_j - p_i), also across edges
                n_coh += 1

        if n_align > 0:
            ali = ali / n_align - vel_i
        if n_coh > 0:
            coh = coh / n_coh

        v_des = self.ws * sep + self.wa * ali + self.wc * coh
        if np.linalg.norm(v_des) < 1e-6:
            v_des = vel_i

        # heading convention: direction vector = (sin h, cos h)
        desired = math.degrees(math.atan2(v_des[0], v_des[1]))
        if self.noise > 0:
            desired += math.degrees(random.uniform(-self.noise / 2, self.noise / 2))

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
