"""Synthetic closed-loop explicit turn around an extended arm."""
import numpy as np
from test_neupan_avoidance import planner


def test_blocked_turn_retreats_then_pivots_without_overlap():
    core = planner()
    core.set_dynamic_geometry([
        [[-.34, -.265], [.34, -.265], [.34, .265], [-.34, .265]],
        [[.49, -.085], [.71, -.085], [.71, .085], [.49, .085]],
    ])
    core.set_initial_path([
        np.array([[0.], [0.], [0.], [1.]]),
        np.array([[0.], [0.], [np.pi / 2], [1.]]),
        *[np.array([[0.], [y], [np.pi / 2], [1.]]) for y in np.linspace(.1, 1., 10)],
    ])
    obstacle = np.array([[.56], [.33]])
    state, measured = np.zeros((3, 1)), np.zeros((2, 1))
    modes, actions = [], []
    for _ in range(50):
        action, info = core(state, obstacle, measured_velocity=measured)
        assert not info["stop"]
        selected = [c for c in info["avoidance_candidates"] if c["selected"]]
        assert len(selected) == 1 and selected[0]["feasible"]
        modes.append(selected[0]["seed_mode"])
        actions.append(action.copy())
        dense = core._rollout_controls(state, action, subdivisions=3)
        assert core._candidate_distances(dense, obstacle, sample_dt=core.dt / 3).min() >= -1e-6
        state = core.ipath.motion_predict_model(state, action, core.robot.L, core.dt)
        measured = action
        if state[2, 0] >= np.pi / 2 - core.ipath.yaw_arrive_threshold:
            break
    assert state[2, 0] >= np.pi / 2 - core.ipath.yaw_arrive_threshold
    assert modes[0] == "explicit_escape" and "explicit_rotation" in modes
    pivot = modes.index("explicit_rotation")
    assert all(m == "explicit_escape" for m in modes[:pivot])
    assert all(a[0, 0] < 0 for a in actions[:pivot])
    assert max(-a[0, 0] for a in actions[:pivot]) >= .10
    assert all(m == "explicit_rotation" for m in modes[pivot:])
    assert np.linalg.norm(state[:2]) < .2
    action, info = core(state, obstacle, measured_velocity=measured)
    assert not info["stop"] and core.ipath.point_index >= 1
    assert action[0, 0] > .025
