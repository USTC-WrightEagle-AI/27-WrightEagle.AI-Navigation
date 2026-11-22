"""Explicit rotation should survive duplicate samples and a gear transition."""

from types import SimpleNamespace

import numpy as np

from neupan.blocks.initial_path import InitialPath


def test_duplicate_and_gear_boundary_preserve_rotation():
    robot = SimpleNamespace(
        kinematics="diff",
        max_speed=np.array([[1.0], [0.5]]),
        acce_bound=np.array([[0.1], [0.1]]),
        speed_lower_bound=np.array([[-1.0], [-0.5]]),
        L=0.5,
    )

    def waypoint(yaw, gear=1):
        return np.array([[0.0], [0.0], [yaw], [gear]])

    def pose(yaw):
        return np.array([[0.0], [0.0], [yaw]])

    path = InitialPath(10, 0.25, 0.5, robot)
    path.set_initial_path([
        waypoint(0.0),
        waypoint(0.4),
        waypoint(0.4),
        waypoint(0.8, -1),
        waypoint(1.2, -1),
    ])

    assert not path.check_arrive(pose(0.5))
    assert path.curve_index == 0
    assert path.point_index == 1
    assert not path.check_arrive(pose(0.8))
    assert path.curve_index == 1
    assert not path.check_arrive(pose(1.1))
    assert path.check_arrive(pose(1.18))


def test_implicit_turn_selects_heading_seed_before_translation():
    from test_neupan_avoidance import planner

    core = planner()
    core.set_initial_path([
        np.array([[0.0], [0.0], [0.0], [1.0]]),
        *[np.array([[0.0], [y], [np.pi / 2], [1.0]])
          for y in np.linspace(0.1, 1.5, 15)],
    ])
    action, info = core(np.zeros((3, 1)), None, measured_velocity=np.zeros((2, 1)))
    selected = [c for c in info['avoidance_candidates'] if c['selected']]
    assert len(selected) == 1 and selected[0]['seed_mode'] == 'heading'
    assert abs(action[0, 0]) < 1e-4
    assert action[1, 0] > 0.01


def test_distant_corner_does_not_trigger_implicit_turn():
    from test_neupan_avoidance import planner

    core = planner()
    core.set_initial_path([
        *[np.array([[x], [0.0], [0.0], [1.0]]) for x in np.linspace(0.0, 3.0, 31)],
        *[np.array([[3.0], [y], [np.pi / 2], [1.0]]) for y in np.linspace(0.1, 1.0, 10)],
    ])
    action, info = core(np.zeros((3, 1)), None, measured_velocity=np.zeros((2, 1)))
    assert all(c['seed_mode'] != 'heading' for c in info.get('avoidance_candidates', []))
    assert action[0, 0] > 0.01
