"""Regression tests for the project's extensions to PySocialForce."""

import numpy as np
import pytest

from pysocialforce import Simulator, forces


@pytest.fixture
def config(tmp_path):
    """Use a small time step and a distinct weight for pedestrians behind us."""
    path = tmp_path / "scene.toml"
    path.write_text(
        """
        [scene]
        step_width = 0.1
        enable_group = true

        [social_force]
        out_of_view_factor = 0.25

        [friend_attraction_force]
        out_of_view_factor = 0.25
        sigma = 2.0
        factor = 1.5
        """,
        encoding="utf-8",
    )
    return path


def force_on_agents(scene, kind):
    """Inspect one interaction without mixing in goal or wall forces."""
    return next(f for f in scene.forces if isinstance(f, kind)).get_force()


def test_only_friends_attract_and_strength_decays_with_distance(config):
    # All three pedestrians can see their assigned friend, if any.
    scene = Simulator(
        [[0, 0, 0.5, 0, 5, 0], [1, 0, -0.5, 0, -5, 0], [0, 1, 0.5, 0, 5, 1]],
        attraction_pairs=[[0, 1, 2]],
        config_file=config,
    )
    for distance in (1.0, 3.0):
        scene.peds.pos()[1, 0] = distance
        strength = 1.5 * 2 * np.exp(-distance / 2.0)
        np.testing.assert_allclose(
            force_on_agents(scene, forces.FriendAttractionForce),
            [[strength, 0], [-strength, 0], [0, 0]],
        )


@pytest.mark.parametrize("kind", [forces.SocialForce, forces.FriendAttractionForce])
def test_only_the_observer_looking_away_gets_a_reduced_force(config, kind):
    scene = Simulator(
        [[0, 0, 0.5, 0, 5, 0], [1, 0, 0.5, 0, -5, 0]],
        attraction_pairs=[[0, 1, 1]],
        config_file=config,
    )
    facing = force_on_agents(scene, kind)
    assert np.all(np.linalg.norm(facing, axis=1) > 0)
    # Change only agent 1's desired heading, keeping both velocities fixed.
    scene.peds.goal()[1] = [5, 0]
    following = force_on_agents(scene, kind)
    np.testing.assert_allclose(following[0], facing[0])
    np.testing.assert_allclose(following[1], 0.25 * facing[1])


@pytest.mark.parametrize("kind", [forces.SocialForce, forces.FriendAttractionForce])
def test_wall_blocks_interaction_but_doorway_does_not(config, kind):
    def interaction(walls):
        scene = Simulator(
            [[0, 0, 0.5, 0, 5, 0], [1, 0, 0.5, 0, -5, 0]],
            obstacles=walls,
            attraction_pairs=[[0, 1, 1]] if kind is forces.FriendAttractionForce else [],
            config_file=config,
        )
        return force_on_agents(scene, kind)

    unobstructed = interaction([])
    assert np.all(np.linalg.norm(unobstructed, axis=1) > 0)
    doorway = [[0.5, 0.5, -2, -0.5], [0.5, 0.5, 0.5, 2]]
    np.testing.assert_allclose(interaction(doorway), unobstructed)
    np.testing.assert_array_equal(interaction([[0.5, 0.5, -2, 2]]), 0)


def test_missing_start_times_default_to_zero_and_delayed_agent_waits(config):
    scene = Simulator(
        [[0, 0, 0.5, 0, 5, 0], [0, 5, 0.5, 0, 5, 5], [0, 10, 0.5, 0, 5, 10]],
        start_times=[0.25, None],
        config_file=config,
    )
    # Round 0.25 s up to the next 0.1 s step. Both None and omitted times mean 0.
    scene.step()
    assert np.all(scene.peds.pos()[1:, 0] > 0)
    scene.step(2)
    states, _ = scene.get_states()
    np.testing.assert_array_equal(states[:, 0, :4], 0)
    scene.step()
    assert scene.peds.pos()[0, 0] > 0


def test_waypoints_switch_in_order_before_the_final_goal(config):
    scene = Simulator(
        [[0, 0, 0.5, 0, 3, 1]],
        waypoints=[[[1, 0], [1, 1]]],
        config_file=config,
    )
    # Approach the first waypoint from just outside and just inside 0.2 m.
    scene.peds.pos()[0] = [0.79, 0]
    scene.advance_waypoints()
    np.testing.assert_array_equal(scene.peds.goal()[0], [1, 0])
    scene.peds.pos()[0] = [0.81, 0]
    scene.advance_waypoints()
    np.testing.assert_array_equal(scene.peds.goal()[0], [1, 1])
    scene.peds.pos()[0] = [1, 0.9]
    scene.advance_waypoints()
    np.testing.assert_array_equal(scene.peds.goal()[0], [3, 1])
    assert scene.present_mask[0]


def test_nearby_exit_does_not_skip_an_outstanding_waypoint(config):
    scene = Simulator(
        [[0, 0, 0.5, 0, 0.1, 0]], waypoints=[[[1, 0]]], config_file=config
    )
    scene.step()
    assert scene.present_mask[0]
    assert scene.arrival_steps[0] == -1
    np.testing.assert_array_equal(scene.peds.goal()[0], [1, 0])


def test_arrival_stops_motion_and_preserves_the_first_arrival_frame(config):
    # Start 0.36 m from the exit. One step brings this agent within 0.35 m.
    scene = Simulator([[0, 0, 0.5, 0, 0.36, 0]], config_file=config)
    assert scene.present_mask[0]
    scene.step()
    assert not scene.present_mask[0]
    scene.step(3)
    states, _ = scene.get_states()
    assert scene.arrival_steps[0] == 1
    assert 0 < 0.36 - states[1, 0, 0] <= 0.35
    np.testing.assert_array_equal(scene.get_presence_history()[:, 0], [True] + [False] * 4)
    np.testing.assert_array_equal(states[1:, 0, 2:4], 0)
    assert np.all(states[1:, 0, :2] == states[1, 0, :2])


def test_departed_member_no_longer_affects_the_remaining_pedestrian(config):
    # Close enough for group repulsion, but agent 0 has already reached its exit.
    scene = Simulator(
        [[0, 0, 0.5, 0, 0.1, 0], [0.4, 0, 0.5, 0, 5, 0]],
        groups=[[0, 1]],
        attraction_pairs=[[0, 1, 1]],
        config_file=config,
    )
    np.testing.assert_array_equal(scene.present_mask, [False, True])
    for kind in (
        forces.SocialForce,
        forces.FriendAttractionForce,
        forces.GroupCoherenceForceAlt,
        forces.GroupRepulsiveForce,
        forces.GroupGazeForceAlt,
    ):
        np.testing.assert_array_equal(force_on_agents(scene, kind), 0, err_msg=kind.__name__)
    total = scene.compute_forces()
    np.testing.assert_array_equal(total[0], 0)
    assert total[1, 0] > 0


def test_agent_follows_two_waypoints_and_leaves_during_simulation(config):
    scene = Simulator(
        [[0, 0, 0.5, 0, 3, 1]],
        waypoints=[[[1, 0], [1, 1]]],
        config_file=config,
    )
    scene.step(150)
    states, _ = scene.get_states()
    arrival = scene.arrival_steps[0]
    assert 0 < arrival <= 150
    positions = states[:arrival + 1, 0, :2]
    first = np.flatnonzero(np.linalg.norm(positions - [1, 0], axis=1) <= 0.2)
    second = np.flatnonzero(np.linalg.norm(positions - [1, 1], axis=1) <= 0.2)
    assert first.size and second.size
    assert first[0] < second[0] < arrival
    assert np.linalg.norm(positions[-1] - [3, 1]) <= 0.35
    assert not scene.present_mask[0]
