"""This module tracks the state odf scene and scen elements like pedestrians, groups and obstacles"""
from typing import List

import numpy as np

from pysocialforce.utils import stateutils


class PedState:
    """Tracks the state of pedstrains and social groups"""

    def __init__(self, state, groups, config):
        self.default_tau = config("tau", 0.5)
        self.step_width = config("step_width", 0.4)
        # Adapted from PySocialForce: read the pedestrian radius from the scene configuration.
        self.agent_radius = config("agent_radius", 0.35)
        self.goal_tolerance = 0.2
        self.max_speed_multiplier = config("max_speed_multiplier", 1.3)

        self.max_speeds = None
        self.initial_speeds = None

        self.ped_states = []
        self.group_states = []

        self.update(state, groups)

    def update(self, state, groups):
        self.state = state
        self.groups = groups

    @property
    def state(self):
        return self._state

    @state.setter
    def state(self, state):
        tau = self.default_tau * np.ones(state.shape[0])
        if state.shape[1] < 7:
            self._state = np.concatenate((state, np.expand_dims(tau, -1)), axis=-1)
        else:
            self._state = state
        if self.initial_speeds is None:
            self.initial_speeds = self.speeds()
        self.max_speeds = self.max_speed_multiplier * self.initial_speeds
        self.ped_states.append(self._state.copy())

    def get_states(self):
        return np.stack(self.ped_states), self.group_states

    def size(self) -> int:
        return self.state.shape[0]

    def pos(self) -> np.ndarray:
        return self.state[:, 0:2]

    def vel(self) -> np.ndarray:
        return self.state[:, 2:4]

    def goal(self) -> np.ndarray:
        return self.state[:, 4:6]

    def tau(self):
        return self.state[:, 6:7]

    def speeds(self):
        """Return the speeds corresponding to a given state."""
        return stateutils.speeds(self.state)

    def step(self, force, groups=None, active_mask=None):
        """Move peds according to forces"""
        # desired velocity
        desired_velocity = self.vel() + self.step_width * force
        desired_velocity = self.capped_velocity(desired_velocity, self.max_speeds)
        if active_mask is not None:
            desired_velocity[~active_mask] = 0.0
        # stop when arrived
        distance_to_goal = np.linalg.norm(self.goal() - self.pos(), axis=1)
        desired_velocity[distance_to_goal < self.goal_tolerance] = 0.0

        # update state
        next_state = self.state
        next_state[:, 0:2] += desired_velocity * self.step_width
        next_state[:, 2:4] = desired_velocity
        next_groups = self.groups
        if groups is not None:
            next_groups = groups
        self.update(next_state, next_groups)

    def desired_directions(self):
        return stateutils.desired_directions(self.state)[0]

    @staticmethod
    def capped_velocity(desired_velocity, max_velocity):
        """Scale down a desired velocity to its capped speed."""
        desired_speeds = np.linalg.norm(desired_velocity, axis=-1)
        ratio = np.divide(
            max_velocity, desired_speeds,
            out=np.zeros_like(desired_speeds), where=desired_speeds != 0,
        )
        factor = np.minimum(1.0, ratio)
        return desired_velocity * np.expand_dims(factor, -1)

    @property
    def groups(self) -> List[List]:
        return self._groups

    @groups.setter
    def groups(self, groups: List[List]):
        if groups is None:
            self._groups = []
        else:
            self._groups = groups
        self.group_states.append(self._groups.copy())

    def has_group(self):
        return self.groups is not None

    def which_group(self, index: int) -> int:
        """find group index from ped index"""
        for i, group in enumerate(self.groups):
            if index in group:
                return i
        return -1


class EnvState:
    """State of the environment obstacles"""

    def __init__(self, obstacles, resolution=10):
        self.resolution = resolution
        self.obstacles = obstacles

    @property
    def obstacles(self) -> List[np.ndarray]:
        """obstacles is a list of np.ndarray"""
        return self._obstacles

    @obstacles.setter
    def obstacles(self, obstacles):
        """Input an list of (startx, endx, starty, endy) as start and end of a line"""
        # Added in this project: retain exact wall endpoints for line-of-sight checks.
        self.segments = [] if obstacles is None else [tuple(wall) for wall in obstacles]
        if obstacles is None:
            self._obstacles = []
        else:
            self._obstacles = []
            for startx, endx, starty, endy in self.segments:
                samples = int(np.linalg.norm((startx - endx, starty - endy)) * self.resolution)
                line = np.array(
                    list(
                        zip(np.linspace(startx, endx, samples), np.linspace(starty, endy, samples))
                    )
                )
                self._obstacles.append(line)


    # Added in this project: test the sightline against the original wall segments.
    def is_line_blocked(self, a, b):
        """Return whether sight segment AB touches or crosses any wall in XY."""
        eps = 1e-9

        def cross(p, q, point):
            return ((q[0] - p[0]) * (point[1] - p[1])
                    - (q[1] - p[1]) * (point[0] - p[0]))

        def on_segment(p, q, point):
            return (min(p[0], q[0]) - eps <= point[0] <= max(p[0], q[0]) + eps
                    and min(p[1], q[1]) - eps <= point[1] <= max(p[1], q[1]) + eps)

        for startx, endx, starty, endy in self.segments:
            c, d = (startx, starty), (endx, endy)
            # Reject disjoint bounding boxes before the intersection calculation.
            if (max(a[0], b[0]) < min(startx, endx) - eps
                    or min(a[0], b[0]) > max(startx, endx) + eps
                    or max(a[1], b[1]) < min(starty, endy) - eps
                    or min(a[1], b[1]) > max(starty, endy) + eps):
                continue
            o1, o2 = cross(a, b, c), cross(a, b, d)
            o3, o4 = cross(c, d, a), cross(c, d, b)
            crosses_ab = ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps))
            crosses_cd = ((o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps))
            if crosses_ab and crosses_cd:
                return True
            if ((abs(o1) <= eps and on_segment(a, b, c))
                    or (abs(o2) <= eps and on_segment(a, b, d))
                    or (abs(o3) <= eps and on_segment(c, d, a))
                    or (abs(o4) <= eps and on_segment(c, d, b))):
                return True
        return False

    def line_of_sight_mask(self, positions):
        """Build a symmetric matrix of unobstructed pedestrian pairs."""
        count = len(positions)
        visible = np.ones((count, count), dtype=bool)
        np.fill_diagonal(visible, False)
        for i in range(count):
            for j in range(i + 1, count):
                visible[i, j] = visible[j, i] = not self.is_line_blocked(
                    positions[i], positions[j]
                )
        return visible
