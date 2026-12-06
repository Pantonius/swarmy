from swarmy.agent import Agent
import random
import pygame


class MyAgent(Agent):
    def __init__(self, environment, controller, sensors, config):
        super().__init__(environment, controller, sensors, config)

        self.trajectory = []

    def random_free_pose(self):
        """Choose a random pose that does not overlap walls, obstacles, or peers."""
        half_size = 15
        border_margin = int(self.config.get('robot_border_margin', half_size))
        world_width = self.config['world_width']
        world_height = self.config['world_height']
        static_rectangles = [item[1] for item in self.environment.get_static_rectangle_list()]
        placed_agents = getattr(self.environment, 'agent_list', [])

        for _ in range(10000):
            x = random.randint(border_margin, world_width - border_margin)
            y = random.randint(border_margin, world_height - border_margin)
            candidate = pygame.Rect(x - half_size, y - half_size, 2 * half_size, 2 * half_size)

            overlaps_obstacle = any(candidate.colliderect(rect) for rect in static_rectangles)
            overlaps_agent = any(
                agent is not self and candidate.colliderect(
                    pygame.Rect(
                        int(agent.actuation.position[0] - half_size),
                        int(agent.actuation.position[1] - half_size),
                        2 * half_size,
                        2 * half_size,
                    )
                )
                for agent in placed_agents
            )

            if not overlaps_obstacle and not overlaps_agent:
                return x, y, random.randint(0, 359)

        raise RuntimeError(
            'Could not find a free position after 10000 attempts. '
            'Reduce the number of agents or obstacles, or increase the arena size.'
        )

    def initial_position(self):
        self.set_position(*self.random_free_pose())
        self.trajectory = [self.get_position()]

    def save_information(self, save_image):
        """Draw the completed trajectory when a visible simulation is used."""
        if save_image and self.config.get('rendering') != -1 and len(self.trajectory) > 1:
            points = [(round(x), round(y)) for x, y, _ in self.trajectory]
            pygame.draw.lines(self.environment.display_surface, (30, 110, 220), False, points, 2)
            pygame.display.flip()
