"""Gazebo ENU target trajectories; yaw is measured from east toward north."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    yaw: float


def target_velocity(mode, pose, speed, center):
    """World ENU velocity from the configured motion and current Gazebo pose."""
    if mode == 'hover':
        return (0.0, 0.0, 0.0)
    if mode == 'line':
        return (speed * math.cos(pose.yaw), speed * math.sin(pose.yaw), 0.0)
    if mode == 'circle':
        angle = math.atan2(pose.y - center[1], pose.x - center[0])
        return (-speed * math.sin(angle), speed * math.cos(angle), 0.0)
    raise ValueError('mode must be hover, line, or circle')


def trajectory(mode, elapsed, start, center, speed=2.0, line_direction=(1.0, 0.0),
               line_length=40.0, circle_radius=2.0):
    """Return the desired pose after ``elapsed`` seconds of simulation time."""
    if mode not in ('hover', 'line', 'circle'):
        raise ValueError('mode must be hover, line, or circle')
    if not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError('elapsed must be finite and nonnegative')
    if mode == 'hover':
        return Pose(*start, 0.0)
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError('speed must be positive and finite')
    if mode == 'line':
        dx, dy = line_direction
        magnitude = math.hypot(dx, dy)
        if not math.isfinite(magnitude) or magnitude == 0:
            raise ValueError('line direction must be finite and nonzero')
        if not math.isfinite(line_length) or line_length <= 0:
            raise ValueError('line length must be positive and finite')
        dx, dy = dx / magnitude, dy / magnitude
        phase = (speed * elapsed) % (2 * line_length)
        forward = phase < line_length
        distance = phase if forward else 2 * line_length - phase
        heading = math.atan2(dy, dx) + (0 if forward else math.pi)
        return Pose(start[0] + dx * distance, start[1] + dy * distance,
                    start[2], math.atan2(math.sin(heading), math.cos(heading)))
    if not math.isfinite(circle_radius) or circle_radius <= 0:
        raise ValueError('circle radius must be positive and finite')
    angle = math.pi + speed * elapsed / circle_radius
    return Pose(center[0] + circle_radius * math.cos(angle),
                center[1] + circle_radius * math.sin(angle), start[2],
                math.atan2(math.cos(angle), -math.sin(angle)))
