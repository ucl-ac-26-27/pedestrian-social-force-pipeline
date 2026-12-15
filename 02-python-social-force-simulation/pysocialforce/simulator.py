# coding=utf-8

"""Synthetic pedestrian behavior with social groups simulation according to the Extended Social Force model.

See Helbing and Molnár 1998 and Moussaïd et al. 2010
"""
import numpy as np

from pysocialforce.utils import DefaultConfig
from pysocialforce.scene import PedState, EnvState
from pysocialforce import forces


class Simulator:
    """Simulate social force model.

    ...

    Attributes
    ----------
    state : np.ndarray [n, 6] or [n, 7]
       Each entry represents a pedestrian state, (x, y, v_x, v_y, d_x, d_y, [tau])
    obstacles : np.ndarray
        Environmental obstacles
    groups : List of Lists
        Group members are denoted by their indices in the state
    config : Dict
        Loaded from a toml config file
    max_speeds : np.ndarray
        Maximum speed of pedestrians
    forces : List
        Forces to factor in during navigation

    Methods
    ---------
    capped_velocity(desired_velcity)
        Scale down a desired velocity to its capped speed
    step()
        Make one step
    """

    def __init__(
        self,
        state,
        groups=None,
        obstacles=None,
        config_file=None,
        attraction_pairs=None,
        start_times=None,
        waypoints=None,
    ):
        self.attraction_pairs = attraction_pairs or []
        state = np.asarray(state, dtype=float).copy()
        self.initial_velocities = state[:, 2:4].copy()
        self.final_goals = state[:, 4:6].copy()
        self.config = DefaultConfig()
        if config_file:
            self.config.load_config(config_file)
        # TODO: load obstacles from config
        self.scene_config = self.config.sub_config("scene")
        step_width = self.scene_config("step_width", 0.4)

        # Added in this project: schedule departures and default missing times to zero.
        self.start_times = np.zeros(state.shape[0], dtype=float)
        if start_times is not None:
            # Unspecified trailing entries and explicit None entries start at time zero.
            provided = np.asarray(start_times, dtype=object)
            if provided.ndim != 1 or provided.size > state.shape[0]:
                raise ValueError("start_times must be a list with at most one time per pedestrian")
            times = np.asarray([0 if value is None else value for value in provided], dtype=float)
            if not np.all(np.isfinite(times)) or np.any(times < 0):
                raise ValueError("start_times must be finite and non-negative")
            self.start_times[:times.size] = times
        # Round up so an agent never starts before its requested time.
        self.start_steps = np.ceil(self.start_times / step_width).astype(int)
        self.current_step = 0
        self.arrival_steps = np.full(state.shape[0], -1, dtype=int)

        # 每个行人的路线由若干中间点组成，最终目标会在内部自动追加。
        if waypoints is None:
            waypoints = [[] for _ in range(state.shape[0])]
        if len(waypoints) != state.shape[0]:
            raise ValueError("waypoints must contain one route per pedestrian")
        self.waypoints = []
        for route in waypoints:
            points = []
            for point in route:
                point = np.asarray(point, dtype=float)
                if point.shape != (2,):
                    raise ValueError("each waypoint must contain an x and y coordinate")
                points.append(point)
            self.waypoints.append(points)
        self.waypoint_indices = np.zeros(state.shape[0], dtype=int)
        # 中转点的切换距离。
        self.waypoint_tolerance = 0.2
        for i, route in enumerate(self.waypoints):
            if route:
                state[i, 4:6] = route[0]

        # initiate obstacles
        self.env = EnvState(obstacles, self.config("resolution", 10.0))

        # initiate agents
        self.peds = PedState(state, groups, self.scene_config)
        waiting = self.start_steps > 0
        self.peds.state[waiting, 2:4] = 0.0
        self.peds.ped_states[0][waiting, 2:4] = 0.0

        self._mark_arrivals()

        # construct forces
        self.forces = self.make_forces(self.config)

    def make_forces(self, force_configs):
        """Construct forces"""
        force_list = [
            forces.DesiredForce(),
            forces.SocialForce(),
            forces.FriendAttractionForce(), #new frieds attraction
            forces.ObstacleForce(),
        ]
        # Upstream (PySocialForce): reuse the three group interaction terms.
        group_forces = [
            forces.GroupCoherenceForceAlt(),
            forces.GroupRepulsiveForce(),
            forces.GroupGazeForceAlt(),
        ]
        if self.scene_config("enable_group"):
            force_list += group_forces

        # initiate forces
        for force in force_list:
            force.init(self, force_configs)

        return force_list

    def compute_forces(self):
        """compute forces"""
        present = self.present_mask
        if not np.any(present):
            return np.zeros((self.peds.size(), 2))
        total = sum(force.get_force() for force in self.forces)
        total[~present] = 0.0
        return total

    def get_states(self):
        """Expose whole state"""
        return self.peds.get_states()

    def get_length(self):
        """Get simulation length"""
        return len(self.get_states()[0])

    def get_obstacles(self):
        return self.env.obstacles

    @property
    def present_mask(self):
        """标记仍在场的行人，保持原有行人编号。"""
        return self.arrival_steps < 0

    def get_presence_history(self):
        """返回每一帧中哪些行人仍在场。"""
        frames = np.arange(len(self.peds.ped_states))[:, None]
        return self.present_mask | (frames < self.arrival_steps)

    # Added in this project: record exit arrivals while retaining pedestrian IDs and history.
    def _mark_arrivals(self):
        """只有走完中转点并到达最终目标的行人才离场。"""
        route_lengths = np.array([len(route) for route in self.waypoints], dtype=int)
        distances = np.linalg.norm(self.peds.pos() - self.final_goals, axis=1)
        arrived = (
            self.present_mask
            & (self.start_steps <= self.current_step)
            & (self.waypoint_indices >= route_lengths)
            & (distances <= 0.35)
        )
        self.arrival_steps[arrived] = self.current_step
        self.peds.state[arrived, 2:4] = 0.0
        self.peds.ped_states[-1][arrived, 2:4] = 0.0

    # Added in this project: switch from the current waypoint to the next target.
    def advance_waypoints(self):
        """行人到达中间点后，将临时目标切换到下一个点。"""
        positions = self.peds.pos()
        present = self.present_mask
        for i, route in enumerate(self.waypoints):
            if not present[i] or self.start_steps[i] > self.current_step:
                continue
            waypoint_index = self.waypoint_indices[i]
            if waypoint_index < len(route):
                distance = np.linalg.norm(positions[i] - route[waypoint_index])
                if distance <= self.waypoint_tolerance:
                    waypoint_index += 1
                    self.waypoint_indices[i] = waypoint_index
                    if waypoint_index < len(route):
                        self.peds.state[i, 4:6] = route[waypoint_index]
                    else:
                        self.peds.state[i, 4:6] = self.final_goals[i]

    def step_once(self):
        """step once"""
        self.advance_waypoints()
        self._mark_arrivals()
        starting = (self.start_steps == self.current_step) & self.present_mask
        self.peds.state[starting, 2:4] = self.initial_velocities[starting]
        active = (self.start_steps <= self.current_step) & self.present_mask
        self.peds.step(self.compute_forces(), active_mask=active)
        self.current_step += 1
        self._mark_arrivals()

    def step(self, n=1):
        """Step n time"""
        for _ in range(n):
            self.step_once()
        return self
