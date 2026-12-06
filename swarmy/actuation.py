# =============================================================================
# created by:   Samer Al-Magazachi
# created on:   15/02/2021 -- 13/04/2022
# version:      0.9
# status:       prototype
# =============================================================================
"""
Description:
The module represents the motion capabilities of an agent.
"""

# =============================================================================
# Imports
# =============================================================================
import math
import pygame
from abc import ABC, abstractmethod


# =============================================================================
# Class
# =============================================================================
class Actuation(ABC):
    """
    The actuation object represents the physical movement and physical actions.

    Available capabilities:
        move forward, move backward,
        turn left, turn right

    Args:
        agent (agent.py): instance of the agent
        config (dict): simulation configuration from config.yaml
    """
    def __init__(self, agent, config):
        """
        Initialize actuation object.
        """
        self.agent = agent              # parent python module
        self.position = [0, 0]
        self.heading = 0
        self.config = config

    @abstractmethod
    def torus(self):
        print('Torus not implemented')

    @abstractmethod
    def controller(self):
        print('Controller not implemented')

    def step_forward(self, velocity):
        """
        One step forward.
        """
        # calculate the position from the direction and speed and update body position
        x, y, heading = self.agent.get_position()

        direction_x = math.sin(math.radians(heading))
        direction_y = math.cos(math.radians(heading))

        new_x = float(x + direction_x * velocity)
        new_y = float(y + direction_y * velocity)

        if not self._path_is_clear(x, y, new_x, new_y):
            return False

        self.agent.set_position(new_x, new_y, heading)
        return True

    def step_backward(self, velocity):
        """
        One step backward.
        """
        x, y, heading = self.agent.get_position()

        direction_x = math.sin(math.radians(heading))
        direction_y = math.cos(math.radians(heading))

        new_x = x - direction_x * velocity
        new_y = y - direction_y * velocity

        if not self._path_is_clear(x, y, new_x, new_y):
            return False

        self.agent.set_position(new_x, new_y, heading)
        return True

    def _path_is_clear(self, start_x, start_y, end_x, end_y):
        """Reject a translation whose swept path would overlap another robot."""
        if not self.config.get('prevent_robot_overlap', True):
            return True

        minimum_distance = float(self.config.get('robot_collision_distance', 30.0))
        minimum_distance_squared = minimum_distance * minimum_distance
        path_x = end_x - start_x
        path_y = end_y - start_y
        path_length_squared = path_x * path_x + path_y * path_y

        for other in getattr(self.agent.environment, 'agent_list', ()):
            if other is self.agent:
                continue

            other_x, other_y, _ = other.get_position()
            start_dx = other_x - start_x
            start_dy = other_y - start_y
            start_distance_squared = start_dx * start_dx + start_dy * start_dy

            end_dx = other_x - end_x
            end_dy = other_y - end_y
            end_distance_squared = end_dx * end_dx + end_dy * end_dy

            # If robots already overlap, permit motion that separates them.
            if start_distance_squared < minimum_distance_squared:
                if end_distance_squared < start_distance_squared:
                    return False
                continue

            if path_length_squared == 0:
                continue

            projection = (start_dx * path_x + start_dy * path_y) / path_length_squared
            projection = max(0.0, min(1.0, projection))
            closest_x = start_x + projection * path_x
            closest_y = start_y + projection * path_y
            closest_dx = other_x - closest_x
            closest_dy = other_y - closest_y
            if closest_dx * closest_dx + closest_dy * closest_dy < minimum_distance_squared:
                return False

        return True

    def turn_right(self, angular_velocity):
        x, y, heading = self.agent.get_position()
        new_heading = (heading - angular_velocity) % 360
        self.agent.set_position(x, y, new_heading)

    def turn_left(self, angular_velocity):
        x, y, heading = self.agent.get_position()
        new_heading = (heading + angular_velocity) % 360
        self.agent.set_position(x, y, new_heading)

    # =============================================================================
    # Helper functions
    # =============================================================================
    def process_user_input(self, pressed_keys):
        """
        Process user keyboard input.

        Args:
            pressed_keys (Pygame Keyboard Codes)
        """
        if pressed_keys[pygame.K_UP]:
            self.step_forward(self.config['default_velocity'])

        if pressed_keys[pygame.K_DOWN]:
            self.step_backward(self.config['default_velocity'])

        if pressed_keys[pygame.K_LEFT]:
            self.turn_left(self.config['default_angular_velocity'])

        if pressed_keys[pygame.K_RIGHT]:
            self.turn_right(self.config['default_angular_velocity'])
