"""Calculate forces for individuals and groups"""
import re
from abc import ABC, abstractmethod

import numpy as np

from pysocialforce.potentials import PedPedPotential, PedSpacePotential
from pysocialforce.fieldofview import FieldOfView
from pysocialforce.utils import Config, stateutils, logger


def camel_to_snake(camel_case_string):
    """Convert CamelCase to snake_case"""

    return re.sub(r"(?<!^)(?=[A-Z])", "_", camel_case_string).lower()


class Force(ABC):
    """Force base class"""

    def __init__(self):
        super().__init__()
        self.scene = None
        self.peds = None
        self.factor = 1.0
        self.config = Config()

    def init(self, scene, config):
        """Load config and scene"""
        # load the sub field corresponding to the force name from global confgi file
        self.config = config.sub_config(camel_to_snake(type(self).__name__))
        if self.config:
            self.factor = self.config("factor", 1.0)

        self.scene = scene
        self.peds = self.scene.peds

    # Added in this project: exclude departed members from upstream group interactions.
    def interaction_groups(self):
        present = self.scene.present_mask
        for group in self.peds.groups:
            members = [ped for ped in group if present[ped]]
            if len(members) > 1:
                yield members

    @abstractmethod
    def _get_force(self) -> np.ndarray:
        """Abstract class to get social forces
            return: an array of force vectors for each pedestrians
        """
        raise NotImplementedError

    def get_force(self, debug=False):
        force = self._get_force()
        if debug:
            logger.debug(f"{camel_to_snake(type(self).__name__)}:\n {repr(force)}")
        return force


class GoalAttractiveForce(Force):
    """accelerate to desired velocity"""

    def _get_force(self):
        F0 = (
            1.0
            / self.peds.tau()
            * (
                np.expand_dims(self.peds.initial_speeds, -1) * self.peds.desired_directions()
                - self.peds.vel()
            )
        )
        return F0 * self.factor


class PedRepulsiveForce(Force):
    """Ped to ped repulsive force"""

    def _get_force(self):
        potential_func = PedPedPotential(
            self.peds.step_width, v0=self.config("v0"), sigma=self.config("sigma"),
        )
        f_ab = -1.0 * potential_func.grad_r_ab(self.peds.state)

        fov = FieldOfView(phi=self.config("fov_phi"), out_of_view_factor=self.config("fov_factor"),)
        w = np.expand_dims(fov(self.peds.desired_directions(), -f_ab), -1)
        F_ab = w * f_ab
        present = self.scene.present_mask
        F_ab[~(present[:, None] & present[None, :])] = 0.0
        return np.sum(F_ab, axis=1) * self.factor


class SpaceRepulsiveForce(Force):
    """obstacles to ped repulsive force"""

    def _get_force(self):
        if self.scene.get_obstacles() is None:
            F_aB = np.zeros((self.peds.size(), 0, 2))
        else:
            potential_func = PedSpacePotential(
                self.scene.get_obstacles(), u0=self.config("u0"), r=self.config("r")
            )
            F_aB = -1.0 * potential_func.grad_r_aB(self.peds.state)
        return np.sum(F_aB, axis=1) * self.factor


class GroupCoherenceForce(Force):
    """Group coherence force, paper version"""

    def _get_force(self):
        forces = np.zeros((self.peds.size(), 2))
        for group in self.interaction_groups():
            threshold = (len(group) - 1) / 2
            member_pos = self.peds.pos()[group, :]
            com = stateutils.center_of_mass(member_pos)
            force_vec = com - member_pos
            vectors, norms = stateutils.normalize(force_vec)
            vectors[norms < threshold] = [0, 0]
            forces[group, :] += vectors
        return forces * self.factor


class GroupCoherenceForceAlt(Force):
    """ Alternative group coherence force as specified in pedsim_ros"""

    def _get_force(self):
        forces = np.zeros((self.peds.size(), 2))
        for group in self.interaction_groups():
            threshold = (len(group) - 1) / 2
            member_pos = self.peds.pos()[group, :]
            com = stateutils.center_of_mass(member_pos)
            force_vec = com - member_pos
            norms = stateutils.speeds(force_vec)
            softened_factor = (np.tanh(norms - threshold) + 1) / 2
            forces[group, :] += (force_vec.T * softened_factor).T
        return forces * self.factor


class GroupRepulsiveForce(Force):
    """Group repulsive force"""

    def _get_force(self):
        threshold = self.config("threshold", 0.5)
        forces = np.zeros((self.peds.size(), 2))
        for group in self.interaction_groups():
            size = len(group)
            member_pos = self.peds.pos()[group, :]
            diff = stateutils.each_diff(member_pos)  # others - self
            _, norms = stateutils.normalize(diff)
            diff[norms > threshold, :] = 0
            # forces[group, :] += np.sum(diff, axis=0)
            forces[group, :] += np.sum(diff.reshape((size, -1, 2)), axis=1)

        return forces * self.factor


class GroupGazeForce(Force):
    """Group gaze force"""

    def _get_force(self):
        forces = np.zeros((self.peds.size(), 2))
        vision_angle = self.config("fov_phi", 100.0)
        directions, _ = stateutils.desired_directions(self.peds.state)
        for group in self.interaction_groups():
            group_size = len(group)
            member_pos = self.peds.pos()[group, :]
            member_directions = directions[group, :]
            # use center of mass without the current agent
            relative_com = np.array(
                [
                    stateutils.center_of_mass(member_pos[np.arange(group_size) != i, :2])
                    - member_pos[i, :]
                    for i in range(group_size)
                ]
            )

            com_directions, _ = stateutils.normalize(relative_com)
            # angle between walking direction and center of mass
            element_prod = np.array(
                [np.dot(d, c) for d, c in zip(member_directions, com_directions)]
            )
            com_angles = np.degrees(np.arccos(element_prod))
            rotation = np.radians(
                [a - vision_angle if a > vision_angle else 0.0 for a in com_angles]
            )
            force = -rotation.reshape(-1, 1) * member_directions
            forces[group, :] += force

        return forces * self.factor


class GroupGazeForceAlt(Force):
    """Group gaze force"""

    def _get_force(self):
        forces = np.zeros((self.peds.size(), 2))
        directions, dist = stateutils.desired_directions(self.peds.state)
        for group in self.interaction_groups():
            group_size = len(group)
            member_pos = self.peds.pos()[group, :]
            member_directions = directions[group, :]
            member_dist = dist[group]
            # use center of mass without the current agent
            relative_com = np.array(
                [
                    stateutils.center_of_mass(member_pos[np.arange(group_size) != i, :2])
                    - member_pos[i, :]
                    for i in range(group_size)
                ]
            )

            com_directions, com_dist = stateutils.normalize(relative_com)
            # angle between walking direction and center of mass
            element_prod = np.array(
                [np.dot(d, c) for d, c in zip(member_directions, com_directions)]
            )
            force = (
                com_dist.reshape(-1, 1)
                * element_prod.reshape(-1, 1)
                / member_dist.reshape(-1, 1)
                * member_directions
            )
            forces[group, :] += force

        return forces * self.factor


# Upstream (PySocialForce): steer each pedestrian towards the current target.
class DesiredForce(Force):
    """Calculates the force between this agent and the next assigned waypoint.
    If the waypoint has been reached, the next waypoint in the list will be
    selected.
    :return: the calculated force
    """

    def _get_force(self):
        relexation_time = self.config("relaxation_time", 0.5)
        goal_threshold = self.config("goal_threshold", 0.1)
        pos = self.peds.pos()
        vel = self.peds.vel()
        goal = self.peds.goal()
        direction, dist = stateutils.normalize(goal - pos)
        force = np.zeros((self.peds.size(), 2))
        force[dist > goal_threshold] = (
            direction * self.peds.max_speeds.reshape((-1, 1)) - vel.reshape((-1, 2))
        )[dist > goal_threshold, :]
        force[dist <= goal_threshold] = -1.0 * vel[dist <= goal_threshold]
        force /= relexation_time
        return force * self.factor


class SocialForce(Force):

    def _get_force(self):
        lambda_importance = self.config("lambda_importance", 2.0)
        gamma = self.config("gamma", 0.35)
        n = self.config("n", 2)
        n_prime = self.config("n_prime", 3)

        present = self.scene.present_mask
        count = np.count_nonzero(present)
        result = np.zeros((self.peds.size(), 2))
        if count < 2:
            return result

        positions = self.peds.pos()[present]
        velocities = self.peds.vel()[present]
        pos_diff = stateutils.each_diff(positions)  # n*(n-1)x2 other - self
        diff_direction, diff_length = stateutils.normalize(pos_diff)
        vel_diff = -1.0 * stateutils.each_diff(velocities)  # n*(n-1)x2 self - other

        # compute interaction direction t_ij
        interaction_vec = lambda_importance * vel_diff + diff_direction
        interaction_direction, interaction_length = stateutils.normalize(interaction_vec)

        # compute angle theta (between interaction and position difference vector)
        theta = stateutils.vector_angles(interaction_direction) - stateutils.vector_angles(
            diff_direction
        )
        # compute model parameter B = gamma * ||D||
        B = gamma * interaction_length

        force_velocity_amount = np.exp(-1.0 * diff_length / B - np.square(n_prime * B * theta))
        force_angle_amount = -np.sign(theta) * np.exp(
            -1.0 * diff_length / B - np.square(n * B * theta)
        )
        force_velocity = force_velocity_amount.reshape(-1, 1) * interaction_direction
        force_angle = force_angle_amount.reshape(-1, 1) * stateutils.left_normal(
            interaction_direction
        )

        force = force_velocity + force_angle  # n*(n-1) x 2

        # Adapted from PySocialForce: weight the pair force by the observer's field of view.
        # Use desired heading and the direction from observer to target.
        pair_vectors = positions[None, :, :] - positions[:, None, :]
        fov = FieldOfView(
            phi=self.config.config.get("fov_phi", 100.0),
            out_of_view_factor=self.config.config.get("out_of_view_factor", 0.5),
        )
        view_weights = fov(self.peds.desired_directions()[present], pair_vectors)
        # Match each_diff's row order, excluding self-interactions.
        pair_mask = ~np.eye(count, dtype=bool)
        force *= view_weights[pair_mask].reshape(-1, 1)
        # Added in this project: suppress repulsion for pairs separated by walls.
        visible = self.scene.env.line_of_sight_mask(positions)
        force[~visible[pair_mask]] = 0.0
        result[present] = np.sum(force.reshape((count, -1, 2)), axis=1)
        return result * self.factor

# Added in this project: model distance-dependent attraction between familiar pedestrians.
class FriendAttractionForce(Force):
    """Attraction between familiar pedestrian pairs."""

    def _get_force(self):
        result = np.zeros((self.peds.size(), 2))
        positions = self.peds.pos()
        directions = self.peds.desired_directions()

        sigma = self.config("sigma", 2.0)
        fov = FieldOfView(
            phi=self.config("fov_phi", 100.0),
            out_of_view_factor=self.config("out_of_view_factor", 0.5),
        )

        # pair_vectors[i, j] points from pedestrian i to pedestrian j
        pair_vectors = positions[None, :, :] - positions[:, None, :]
        view_weights = fov(directions, pair_vectors)

        present = self.scene.present_mask
        for i, j, familiarity in self.scene.attraction_pairs:
            if not present[i] or not present[j]:
                continue
            # Skip this pair entirely when their direct sightline meets a wall.
            if self.scene.env.is_line_blocked(positions[i], positions[j]):
                continue
            for observer, target in ((i, j), (j, i)):
                delta = positions[target] - positions[observer]
                distance = np.linalg.norm(delta)

                if distance == 0:
                    continue

                direction = delta / distance
                strength = familiarity * np.exp(-distance / sigma)
                result[observer] += (
                    view_weights[observer, target] * strength * direction
                )

        return result * self.factor

# Upstream (PySocialForce): calculate repulsion from sampled obstacle points.
class ObstacleForce(Force):
    """Calculates the force between this agent and the nearest obstacle in this
    scene.
    :return:  the calculated force
    """

    def _get_force(self):
        sigma = self.config("sigma", 0.2)
        threshold = self.config("threshold", 0.2) + self.peds.agent_radius
        force = np.zeros((self.peds.size(), 2))
        if len(self.scene.get_obstacles()) == 0:
            return force
        obstacles = np.vstack(self.scene.get_obstacles())
        pos = self.peds.pos()

        for i, p in enumerate(pos):
            diff = p - obstacles
            directions, dist = stateutils.normalize(diff)
            dist = dist - self.peds.agent_radius
            if np.all(dist >= threshold):
                continue
            dist_mask = dist < threshold
            directions[dist_mask] *= np.exp(-dist[dist_mask].reshape(-1, 1) / sigma)
            force[i] = np.sum(directions[dist_mask], axis=0)

        return force * self.factor
