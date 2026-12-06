import math

from swarmy.environment import Environment


class ToroidalEnvironment(Environment):
    """
    Arena without walls or obstacles whose edges wrap around (a torus): a robot
    that leaves on the right comes back on the left, one that leaves at the
    bottom comes back at the top.

    Wrapping is done here, in update(), after all agents have moved, so it works
    with any controller and controllers do not need to implement torus().
    Subclasses that override update() must call super().update(timestep).

    Distances on a torus: the shortest way between two points may cross an edge.
    offset(), distance() and neighbours() use this "minimum image" convention,
    so robots near opposite edges count as close to each other.
    """

    def __init__(self, config):
        self.config = config
        super().__init__(config)

    # =============================================================================
    # Wrapping
    # =============================================================================
    def update(self, timestep):
        for agent in self.agent_list:
            self.wrap_agent(agent)

    def wrap_agent(self, agent):
        x, y, heading = agent.get_position()
        agent.set_position(x % self.width, y % self.height, heading)

    # =============================================================================
    # Toroidal geometry
    # =============================================================================
    def offset(self, from_xy, to_xy):
        """Shortest vector (dx, dy) from from_xy to to_xy, possibly across an edge."""
        dx = (to_xy[0] - from_xy[0] + self.width / 2) % self.width - self.width / 2
        dy = (to_xy[1] - from_xy[1] + self.height / 2) % self.height - self.height / 2
        return dx, dy

    def distance(self, from_xy, to_xy):
        """Shortest centre-to-centre distance on the torus."""
        return math.hypot(*self.offset(from_xy, to_xy))

    def neighbours(self, agent, radius):
        """
        Other agents whose centres are within `radius` px of `agent` on the torus.
        Returns a list of (other_agent, dx, dy, distance), with (dx, dy) the
        shortest vector from `agent` to `other_agent`.
        """
        x, y, _ = agent.get_position()
        found = []
        for other in self.agent_list:
            if other is agent:
                continue
            ox, oy, _ = other.get_position()
            dx, dy = self.offset((x, y), (ox, oy))
            dist = math.hypot(dx, dy)
            if dist <= radius:
                found.append((other, dx, dy, dist))
        return found

    # =============================================================================
    # Static objects and rendering
    # =============================================================================
    def add_static_rectangle_object(self):
        """No walls or obstacles: the edges wrap around."""
        pass

    def add_static_circle_object(self):
        pass

    def set_background_color(self):
        self.display_surface.fill(self.background_color)
