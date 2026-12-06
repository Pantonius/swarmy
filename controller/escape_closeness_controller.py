from controller.closeness_controller import ClosenessController


class EscapeClosenessController(ClosenessController):
    """
    ClosenessController with a ballistic escape: after waiting stopped for a while,
    the robot random-walks with stopping switched off, then goes back to stopping.

    States:
      walk:   normal ClosenessController behaviour (stop / avoid obstacles / random walk).
      wait:   stopped because another robot is heard. Counts the steps it has been
              stopped without a break; after `closeness_wait_time` steps it escapes.
      escape: ballistic, so sound is ignored: for `closeness_escape_time` steps the
              robot does the same obstacle avoidance and random walk as in `walk`,
              but never stops. The proximity sensor also sees robots, so the robot
              turns away from neighbours in its way instead of stopping at them.
              Afterwards it walks again and stops at the next robot it hears,
              which may be the same group if it has not got far enough away.

    The wait counter resets whenever the robot hears nothing, and after every escape.

    config.yaml (all optional, in addition to the ClosenessController keys):
        closeness_wait_time:   steps stopped before escaping (default 100)
        closeness_escape_time: steps of the escape random walk (default 40)
    """

    def __init__(self, agent, config):
        super().__init__(agent, config)
        self.wait_time = int(config.get('closeness_wait_time', 100))
        self.escape_time = int(config.get('closeness_escape_time', 40))

        self.waited = 0               # steps stopped in a row
        self.escaping = False         # True during an escape (for analysis/plots)
        self.escape_steps = 0         # steps left in the current escape

    def controller(self):
        if self.escaping:
            self.escape()
            return

        super().controller()

        if not self.stopped:
            self.waited = 0
            return

        self.waited += 1
        if self.waited >= self.wait_time:
            self.start_escape()

    def start_escape(self):
        self.escape_steps = self.escape_time
        self.escaping = True
        self.stopped = False
        self.waited = 0

    def escape(self):
        """Obstacle avoidance and random walk, without stopping."""
        self.walk()
        self.escape_steps -= 1
        if self.escape_steps <= 0:
            self.escaping = False
