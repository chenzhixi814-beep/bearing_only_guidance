"""Gazebo ENU target trajectories; yaw is measured from east toward north."""

import math
from functools import lru_cache
from bisect import bisect_right
from dataclasses import dataclass


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    yaw: float


@lru_cache(maxsize=32)
def arc_table(amplitude, wavelength):
    """One wavelength of arc length; keep resolution/inversion equal to C++."""
    step = wavelength / 4096
    k = 2 * math.pi / wavelength
    values = [0.]
    previous = math.hypot(1., amplitude*k)
    for i in range(1, 4097):
        current = math.hypot(1., amplitude*k*math.cos(k*i*step))
        values.append(values[-1] + (previous+current)*step/2)
        previous = current
    return values


def sine_progress(distance, amplitude, wavelength):
    values = arc_table(amplitude, wavelength)
    periods = math.floor(distance / values[-1])
    remainder = distance - periods * values[-1]
    i = min(4095, max(0, bisect_right(values, remainder)-1))
    return (periods*4096 + i + (remainder-values[i])/(values[i+1]-values[i]))*wavelength/4096


def sine_distance(progress, amplitude, wavelength):
    """Arc length to a given westward displacement, using the same table."""
    values = arc_table(amplitude, wavelength)
    periods = math.floor(progress / wavelength)
    index = (progress - periods*wavelength)*4096/wavelength
    i = min(4095, max(0, int(index)))
    return periods*values[-1] + values[i] + (index-i)*(values[i+1]-values[i])


def target_velocity(mode, pose, speed, center):
    """World ENU velocity from the configured motion and current Gazebo pose."""
    if mode == 'hover':
        return (0.0, 0.0, 0.0)
    if mode in ('line', 'straight', 'sine'):
        return (speed * math.cos(pose.yaw), speed * math.sin(pose.yaw), 0.0)
    if mode == 'circle':
        angle = math.atan2(pose.y - center[1], pose.x - center[0])
        return (-speed * math.sin(angle), speed * math.cos(angle), 0.0)
    raise ValueError('mode must be hover, line, circle, straight, or sine')


def trajectory(mode, elapsed, start, center, speed=2.0, line_direction=(1.0, 0.0),
               line_length=40.0, circle_radius=2.0, amplitude=50., wavelength=1000.):
    """Return the desired pose after ``elapsed`` seconds of simulation time."""
    if mode not in ('hover', 'line', 'circle', 'straight', 'sine'):
        raise ValueError('mode must be hover, line, circle, straight, or sine')
    if not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError('elapsed must be finite and nonnegative')
    if mode == 'hover':
        return Pose(*start, 0.0)
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError('speed must be positive and finite')
    if mode == 'straight':
        if not math.isfinite(start[0]) or start[0] <= 0:
            raise ValueError('straight start x must be positive and finite')
        # Reflect at both endpoints without accumulating integration error.
        span = 2 * start[0]
        phase = (speed * elapsed) % (2 * span)
        westbound = phase < span
        progress = phase if westbound else 2 * span - phase
        return Pose(start[0] - progress, start[1], start[2], math.pi if westbound else 0.)
    if mode == 'sine':
        if not math.isfinite(start[0]) or start[0] <= 0:
            raise ValueError('sine start x must be positive and finite')
        if not math.isfinite(amplitude) or amplitude < 0 or not math.isfinite(wavelength) or wavelength <= 0:
            raise ValueError('invalid sine parameters')
        span = sine_distance(2*start[0], amplitude, wavelength)
        phase = (speed*elapsed) % (2*span)
        westbound = phase < span
        distance = phase if westbound else 2*span-phase
        progress = sine_progress(distance, amplitude, wavelength)
        k = 2*math.pi/wavelength
        lateral = amplitude*math.sin(k*progress)
        slope = amplitude*k*math.cos(k*progress)
        return Pose(start[0]-progress, start[1]+lateral, start[2],
                    math.atan2(slope, -1.) if westbound else math.atan2(-slope, 1.))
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
