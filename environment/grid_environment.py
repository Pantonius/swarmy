import csv
import math
import os

import numpy as np
import pygame

from swarmy.environment import Environment


class GridEnvironment(Environment):
    """
    Environment divided into square grid cells. Every cell starts out "dirty";
    once a robot passes through it, it becomes "clean" and stays clean.

    All grid arrays are indexed [column, row], i.e. [x, y], matching pygame's surfarray layout.

    config.yaml keys (all optional):
        grid_cell_size     (int)   edge length of a cell in px                         (default 25)
        grid_clean_radius  (float) cleaning radius around the robot centre in px;
                                   0 = only the cell containing the centre is cleaned  (default 0)
        grid_show_lines    (bool)  draw the grid lines                                 (default True)
        grid_save_results  (bool)  write coverage results to grid_results_dir at the end (default True)
        grid_results_dir   (str)   output directory                                     (default 'measurements')
    """

    DIRTY_COLOR = (205, 185, 150)
    CLEAN_COLOR = (255, 255, 255)
    BLOCKED_COLOR = (120, 120, 120)
    LINE_COLOR = (225, 225, 225)

    def __init__(self, config):
        self.config = config
        super().__init__(config)   # adds the static objects, needed for the cleanable mask

        self.cell_size = int(config.get('grid_cell_size', 25))
        self.clean_radius = float(config.get('grid_clean_radius', 0))
        self.show_lines = bool(config.get('grid_show_lines', True))
        self.save_results_enabled = bool(config.get('grid_save_results', True))
        self.results_dir = config.get('grid_results_dir', 'measurements')

        self.cols = math.ceil(self.width / self.cell_size)
        self.rows = math.ceil(self.height / self.cell_size)

        # cells whose centre lies inside a static obstacle can never be reached and don't count
        self.cleanable = self._compute_cleanable_mask()

        self.reset_grid()
        self.light_distribution = self.define_light()

    # =============================================================================
    # Grid state
    # =============================================================================
    def reset_grid(self):
        """Mark every cell as dirty and clear all tracking data."""
        self.first_cleaned = np.full((self.cols, self.rows), -1, dtype=int)   # timestep a cell was first cleaned, -1 = dirty
        self.visit_count = np.zeros((self.cols, self.rows), dtype=int)       # number of times robots entered a cell
        self.coverage_history = []                                          # [(timestep, number of clean cells), ...]
        self.timestep = 0
        self._last_positions = {}   # agent id -> (x, y) of the previous timestep
        self._last_cells = {}       # agent id -> set of cells covered in the previous timestep
        self._surface_outdated = True

    def update(self, timestep):
        """Called once per timestep by the experiment: mark the cells the robots passed through."""
        self.timestep = timestep
        for agent in self.agent_list:
            x, y, _ = agent.get_position()
            cells = self._cells_along_path(self._last_positions.get(agent.unique_id), (x, y))

            # a "visit" is counted when a robot enters a cell it did not cover in the previous step
            for cell in cells - self._last_cells.get(agent.unique_id, set()):
                self.visit_count[cell] += 1
            for cell in cells:
                if self.first_cleaned[cell] < 0:
                    self.first_cleaned[cell] = timestep
                    self._surface_outdated = True

            self._last_positions[agent.unique_id] = (x, y)
            self._last_cells[agent.unique_id] = cells

        self.coverage_history.append((timestep, self.num_clean_cells()))

    def on_experiment_end(self, timestep):
        print(f'Grid coverage: {self.num_clean_cells()}/{self.num_cleanable_cells()} cells clean '
              f'({self.coverage() * 100:.1f}%) after {timestep} timesteps')
        if self.save_results_enabled:
            self.save_results(self.results_dir)

    # =============================================================================
    # Utilities: cells and coordinates
    # =============================================================================
    def cell_of(self, x, y):
        """Grid cell (col, row) containing world position (x, y), or None if outside the world."""
        if not (0 <= x < self.width and 0 <= y < self.height):
            return None
        return int(x // self.cell_size), int(y // self.cell_size)

    def cell_rect(self, col, row):
        """pygame.Rect of a cell in world coordinates."""
        return pygame.Rect(col * self.cell_size, row * self.cell_size, self.cell_size, self.cell_size)

    def cell_center(self, col, row):
        return (col + 0.5) * self.cell_size, (row + 0.5) * self.cell_size

    # =============================================================================
    # Utilities: clean / dirty queries
    # =============================================================================
    @property
    def clean_mask(self):
        """Boolean array [col, row], True for clean cells."""
        return self.first_cleaned >= 0

    @property
    def dirty_mask(self):
        """Boolean array [col, row], True for dirty cells that can still be cleaned."""
        return ~self.clean_mask & self.cleanable

    def is_clean_cell(self, col, row):
        return bool(self.first_cleaned[col, row] >= 0)

    def is_clean(self, x, y):
        """True if the cell at world position (x, y) is clean."""
        cell = self.cell_of(x, y)
        return cell is not None and self.is_clean_cell(*cell)

    def clean_cells(self):
        return [tuple(c) for c in np.argwhere(self.clean_mask)]

    def dirty_cells(self):
        return [tuple(c) for c in np.argwhere(self.dirty_mask)]

    def num_clean_cells(self):
        return int(np.count_nonzero(self.clean_mask & self.cleanable))

    def num_cleanable_cells(self):
        return int(np.count_nonzero(self.cleanable))

    def coverage(self):
        """Fraction of cleanable cells that are clean (0..1)."""
        total = self.num_cleanable_cells()
        return self.num_clean_cells() / total if total else 0.0

    # =============================================================================
    # Utilities: tracking over time
    # =============================================================================
    def coverage_over_time(self):
        """Returns (timesteps, coverage fractions) as numpy arrays."""
        if not self.coverage_history:
            return np.array([], dtype=int), np.array([])
        history = np.array(self.coverage_history)
        return history[:, 0], history[:, 1] / max(self.num_cleanable_cells(), 1)

    def coverage_at(self, timestep):
        """Coverage fraction at the end of the given timestep."""
        cleaned = (self.first_cleaned >= 0) & (self.first_cleaned <= timestep) & self.cleanable
        return np.count_nonzero(cleaned) / max(self.num_cleanable_cells(), 1)

    def time_to_coverage(self, fraction):
        """First timestep at which at least `fraction` (0..1) of the cells were clean, or None if never reached."""
        timesteps, coverage = self.coverage_over_time()
        reached = np.nonzero(coverage >= fraction)[0]
        return int(timesteps[reached[0]]) if reached.size else None

    def newly_cleaned(self, timestep):
        """Cells that were cleaned for the first time in the given timestep."""
        return [tuple(c) for c in np.argwhere(self.first_cleaned == timestep)]

    def save_results(self, directory='measurements'):
        """
        Save coverage results:
            grid_coverage.csv     timestep, clean cells, coverage fraction
            grid_first_cleaned.csv / grid_visits.csv   per-cell data (rows = grid rows)
            grid_coverage.png     image of the grid (dirty = brown, clean = white)
        """
        os.makedirs(directory, exist_ok=True)
        total = max(self.num_cleanable_cells(), 1)

        with open(os.path.join(directory, 'grid_coverage.csv'), 'w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['timestep', 'clean_cells', 'coverage'])
            for timestep, clean in self.coverage_history:
                writer.writerow([timestep, clean, clean / total])

        # transpose so the files read like the world (rows = y)
        np.savetxt(os.path.join(directory, 'grid_first_cleaned.csv'), self.first_cleaned.T, fmt='%d', delimiter=',')
        np.savetxt(os.path.join(directory, 'grid_visits.csv'), self.visit_count.T, fmt='%d', delimiter=',')
        pygame.image.save(self._grid_surface(), os.path.join(directory, 'grid_coverage.png'))

        for fraction in (0.5, 0.9, 1.0):
            t = self.time_to_coverage(fraction)
            print(f'  {fraction * 100:.0f}% coverage: ' + (f'timestep {t}' if t is not None else 'not reached'))
        print(f'Grid results saved to {directory}/')

    # =============================================================================
    # Internal helpers
    # =============================================================================
    def _compute_cleanable_mask(self):
        mask = np.ones((self.cols, self.rows), dtype=bool)
        for col in range(self.cols):
            for row in range(self.rows):
                center = self.cell_center(col, row)
                if any(rect.collidepoint(center) for _, rect, _ in self.static_rectangle_list):
                    mask[col, row] = False
        return mask

    def _cells_along_path(self, start, end):
        """Cells covered when moving from start to end (interpolated so fast robots don't skip cells)."""
        points = [end]
        if start is not None:
            dx, dy = end[0] - start[0], end[1] - start[1]
            distance = math.hypot(dx, dy)
            # a large jump means a teleport / torus wrap -> don't clean along the straight line
            if distance < min(self.width, self.height) / 2:
                steps = int(distance / (self.cell_size / 2))
                points = [(start[0] + dx * i / (steps + 1), start[1] + dy * i / (steps + 1)) for i in range(1, steps + 1)] + [end]

        cells = set()
        for x, y in points:
            cells.update(self._cells_in_disc(x, y))
        return cells

    def _cells_in_disc(self, x, y):
        """Cells overlapping a disc with radius clean_radius around (x, y)."""
        r = self.clean_radius
        if r <= 0:
            cell = self.cell_of(x, y)
            return {cell} if cell is not None else set()

        cells = set()
        col_min, col_max = max(int((x - r) // self.cell_size), 0), min(int((x + r) // self.cell_size), self.cols - 1)
        row_min, row_max = max(int((y - r) // self.cell_size), 0), min(int((y + r) // self.cell_size), self.rows - 1)
        for col in range(col_min, col_max + 1):
            for row in range(row_min, row_max + 1):
                # closest point of the cell to the disc centre
                nearest_x = min(max(x, col * self.cell_size), (col + 1) * self.cell_size)
                nearest_y = min(max(y, row * self.cell_size), (row + 1) * self.cell_size)
                if (nearest_x - x) ** 2 + (nearest_y - y) ** 2 <= r ** 2:
                    cells.add((col, row))
        return cells

    def _grid_surface(self):
        """World-sized surface showing clean / dirty / blocked cells."""
        colors = np.empty((self.cols, self.rows, 3), dtype=np.uint8)
        colors[:] = self.DIRTY_COLOR
        colors[self.clean_mask] = self.CLEAN_COLOR
        colors[~self.cleanable] = self.BLOCKED_COLOR
        small = pygame.surfarray.make_surface(colors)
        surface = pygame.transform.scale(small, (self.cols * self.cell_size, self.rows * self.cell_size))

        if self.show_lines:
            for col in range(1, self.cols):
                pygame.draw.line(surface, self.LINE_COLOR, (col * self.cell_size, 0), (col * self.cell_size, self.height))
            for row in range(1, self.rows):
                pygame.draw.line(surface, self.LINE_COLOR, (0, row * self.cell_size), (self.width, row * self.cell_size))
        return surface

    # =============================================================================
    # Environment interface
    # =============================================================================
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

        # A mostly empty arena with a pair of simple objects to avoid.
        obstacle_color = (125, 125, 125)
        self.static_rectangle_list.extend([
            [obstacle_color, pygame.Rect(int(width * 0.30), int(height * 0.30), 55, 18), 0],
            [obstacle_color, pygame.Rect(int(width * 0.66), int(height * 0.58), 18, 65), 0],
        ])

    def add_static_circle_object(self):
        pass

    def set_background_color(self):
        """Draw the grid as background; the surface is only rebuilt when cells changed."""
        if self._surface_outdated or not hasattr(self, '_background'):
            self._background = self._grid_surface()
            self._surface_outdated = False
        self.display_surface.fill(self.background_color)
        self.display_surface.blit(self._background, (0, 0))
        pygame.display.set_caption(f'Coverage: {self.coverage() * 100:.1f}%  (t = {self.timestep})')

    def define_light(self):
        pass
