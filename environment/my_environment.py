from swarmy.environment import Environment
import pygame
import numpy as np


class MyEnvironment(Environment):
    def __init__(self, config):
        self.config = config
        super().__init__(config)

        self.light_distribution = self.define_light()

    def add_static_rectangle_object(self):
        """Build a rectangular arena with solid boundary walls and two obstacles."""
        width, height = self.config['world_width'], self.config['world_height']
        wall = 8
        color = (45, 45, 45)

        self.static_rectangle_list.extend([
            [color, pygame.Rect(0, 0, width, wall), 0],
            [color, pygame.Rect(0, height - wall, width, wall), 0],
            [color, pygame.Rect(0, 0, wall, height), 0],
            [color, pygame.Rect(width - wall, 0, wall, height), 0],
        ])

        if self.config.get('include_obstacles', True):
            obstacle_color = (125, 125, 125)
            self.static_rectangle_list.extend([
                [obstacle_color, pygame.Rect(int(width * 0.30), int(height * 0.30), 55, 18), 0],
                [obstacle_color, pygame.Rect(int(width * 0.66), int(height * 0.58), 18, 65), 0],
            ])

    def add_static_circle_object(self):
        """
        Add static circle objects to the environment such as sources or sinks.
        Example:
            self.static_circle_list.append([color, position, radius, border_width])
        """
        pass

    def set_background_color(self):
        """
        Set the background color of the environment.
        Example:
            self.display_surface.fill(self.background_color)
        Hint: It is possible to use the light distribution to set the background color.
        For displaying a light distribution you might find pygame.surfarray.make_surface and self.display_surface.blit useful
        """
        self.display_surface.fill(self.background_color)

    ###  LIGHT DISTRIBUTION ###

    def define_light(self):
        """
        Define the light distribution of the environment.
        Returns: 3 dimensional light distribution tuple (x, y, light_intensity)
        """
        """ your implementation here """
        pass
