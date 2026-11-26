"""Build a short NeuPAN reference from the live pose and the original goal."""
from __future__ import annotations

import math
import numpy as np

from neupan.util import WrapToPi


def goal_only(path):
    return path.shape[1] == 2 and np.array_equal(path[:3, 0], path[:3, 1])


def admissible_pose(ipath, state, goal):
    start, target = np.asarray(state[:3, 0]), np.asarray(goal[:3, 0])
    delta = target[:2] - start[:2]
    distance = float(np.linalg.norm(delta))
    if distance <= ipath.goal_xy_tolerance:
        return True
    yaw_error = abs(WrapToPi(target[2] - start[2]))
    bearing_error = abs(WrapToPi(math.atan2(delta[1], delta[0]) - start[2]))
    return (distance <= ipath.terminal_handover_distance
            and yaw_error <= ipath.terminal_heading_tolerance
            and bearing_error <= ipath.terminal_bearing_tolerance)


class TerminalProgress:
    """Track the best measured progress of this short approach."""
    def __init__(self, ipath, state, goal, now):
        self.distance, self.angle = self.errors(state, goal)
        self.last_progress = now
        self.outside = 0
        self.position_tolerance = ipath.goal_xy_tolerance
        self.distance_step = ipath.close_threshold * .5
        self.angle_step = ipath.yaw_arrive_threshold * .5
        self.range = ipath.terminal_handover_distance
        self.timeout = ipath.terminal_progress_timeout

    @staticmethod
    def errors(state, goal):
        distance = float(np.linalg.norm(state[:2] - goal[:2]))
        angle = abs(WrapToPi(float(goal[2, 0] - state[2, 0])))
        return distance, angle

    def exhausted(self, state, goal, now):
        distance, angle = self.errors(state, goal)
        self.outside = self.outside + 1 if distance > self.range else 0
        if distance < self.distance - self.distance_step:
            self.distance = distance
            self.last_progress = now
        if distance <= self.position_tolerance and angle < self.angle - self.angle_step:
            self.angle = angle
            self.last_progress = now
        return self.outside >= 2 or now - self.last_progress >= self.timeout


def terminal_reference(planner, state, goal, measured, *, measured_state=None):
    if not admissible_pose(planner.ipath, state if measured_state is None else measured_state, goal):
        return None
    start, goal = np.asarray(state[:3, 0]), np.asarray(goal[:3, 0])
    delta = goal[:2] - start[:2]
    distance = float(np.linalg.norm(delta))
    step = float(planner.robot.acce_bound[0, 0])
    speed = float(planner.robot.max_speed[0, 0])
    if step <= 0. or speed <= 0.:
        return None
    # A short translation must fit while accelerating and being able to stop.
    times = np.arange(1, planner.T + 1)
    v = float(measured[0, 0])
    reachable = np.minimum.reduce((np.full(planner.T, speed), abs(v) + times * step,
                                   (planner.T - times + 1) * step)).sum() * planner.dt
    braking = np.maximum(abs(v) - times * step, 0.).sum() * planner.dt
    if distance > reachable or (distance < braking and distance > planner.ipath.arrive_threshold):
        return None
    measured_position = state if measured_state is None else measured_state
    if np.linalg.norm(measured_position[:2] - goal[:2, None]) <= planner.ipath.goal_xy_tolerance:
        return np.array([[start[0], start[0]], [start[1], start[1]],
                         [start[2], goal[2]], [1., 1.]])
    yaw = math.atan2(delta[1], delta[0])
    gear = 1.
    # A compatible reverse already under way should not be reversed solely
    # to enter the final approach. From rest choose a forward-facing route.
    if v < -step and abs(WrapToPi(yaw + math.pi - start[2])) < abs(WrapToPi(yaw - start[2])):
        gear = -1.
        yaw = WrapToPi(yaw + math.pi)
    count = max(1, math.ceil(distance / planner.ipath.close_threshold))
    xy = np.linspace(start[:2], goal[:2], count + 1).T
    path = np.vstack((xy, np.full(count + 1, yaw), np.full(count + 1, gear)))
    if abs(WrapToPi(goal[2] - yaw)) > planner.ipath.yaw_arrive_threshold:
        path = np.column_stack((path, np.r_[goal, gear]))
    else:
        path[2, -1] = goal[2]
    return path


def observed_approach(state, goal, scan, measured_rays, lateral_extent, yaw_tolerance,
                      *, longitudinal_extent=0.):
    """Require measured low-plane rays spanning the approach, not mere sensor presence."""
    if not measured_rays.any():
        return False
    relative = scan[:, measured_rays] - state[:2]
    radii = np.linalg.norm(relative, axis=0)
    angles = np.arctan2(relative[1], relative[0])
    displacement = goal[:2, 0] - state[:2, 0]
    distance = float(np.linalg.norm(displacement))
    pivot_radius = math.hypot(lateral_extent, longitudinal_extent)
    surrounding = all(np.any((angles >= angle) & (angles < angle + math.pi / 2.)
                             & (radii >= pivot_radius))
                      for angle in (-math.pi, -math.pi/2., 0., math.pi/2.))
    if distance <= lateral_extent:
        return surrounding
    yaw = math.atan2(displacement[1], displacement[0])
    span = math.atan2(lateral_extent, distance)
    theta = np.arctan2(np.sin(angles - yaw), np.cos(angles - yaw))
    # Three contiguous sectors of the chassis-width corridor. The exact
    # trajectory, including any turns, still undergoes the collision sweep.
    cuts = np.linspace(-span, span, 4)
    observed = all(np.any((theta >= a) & (theta <= b)
                          & (radii >= distance + longitudinal_extent))
                   for a, b in zip(cuts, cuts[1:]))
    turns = (abs(WrapToPi(float(state[2, 0]) - yaw)) > yaw_tolerance or
             abs(WrapToPi(float(goal[2, 0]) - yaw)) > yaw_tolerance)
    return observed and (not turns or surrounding)


def admissible_result(planner, state, points, heights, scopes, measured, action, info):
    if info.get("stop"):
        return False
    if info.get("arrive"):
        return True
    controls = info["vel_tensor"].detach().cpu().numpy()
    limits = np.asarray(planner.robot.acce_bound).reshape(2, 1)
    if (np.any(np.abs(measured) > 1.e-4) and not np.any(np.abs(action) > 1.e-4)):
        return False  # no zero first command while an active route can continue
    if (not np.isfinite(controls).all() or
            np.any(np.abs(action - measured) > limits + 2e-5) or
            not np.any(np.abs(controls) > 1e-4)):
        return False
    # Every original point participates in the handover sweep. A planner
    # optimization subset is not sufficient to authorize this route change.
    return planner.validate_remaining_trajectory(
        state, controls, 0., points, point_heights=heights, point_scope=scopes) is not None
