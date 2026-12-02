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
    """Arc length to a given centerline displacement, using the same table."""
    values = arc_table(amplitude, wavelength)
    periods = math.floor(progress / wavelength)
    index = (progress - periods*wavelength)*4096/wavelength
    i = min(4095, max(0, int(index)))
    return periods*values[-1] + values[i] + (index-i)*(values[i+1]-values[i])


def trajectory_settings(config):
    """Translate the active YAML preset to ENU inputs for spawn and Gazebo."""
    motion = config['motion']
    mode = motion['mode']
    preset = motion[mode]
    point = preset['position' if mode == 'hover' else 'start']
    settings = dict(mode=mode, start=tuple(point[axis] for axis in 'xyz'))
    if mode == 'hover':
        return settings
    heading = math.radians(preset['axis_heading_deg' if mode == 'sine' else 'heading_deg'])
    settings.update(direction=(math.sin(heading), math.cos(heading)),
                    length=preset['axis_distance_m' if mode == 'sine' else 'distance_m'],
                    speed=preset['speed_mps'])
    if mode == 'sine':
        settings.update(amplitude=preset['amplitude_m'], wavelength=preset['wavelength_m'])
    return settings


def target_velocity(mode, pose, speed):
    """World ENU velocity from speed and heading."""
    if mode == 'hover':
        return (0., 0., 0.)
    return (speed * math.cos(pose.yaw), speed * math.sin(pose.yaw), 0.)


def trajectory(mode, elapsed, start, direction=(0., 1.), length=None,
               speed=None, amplitude=0., wavelength=None):
    """Return the pose at the given elapsed simulation time."""
    if not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError('elapsed must be finite and nonnegative')
    if mode == 'hover':
        return Pose(*start, 0.)
    dx, dy = direction
    curved = mode == 'sine' and amplitude > 0
    span = sine_distance(length, amplitude, wavelength) if curved else length
    phase = (speed * elapsed) % (2 * span)
    forward = phase < span
    progress = phase if forward else 2 * span - phase
    lateral = slope = 0.
    if curved:
        progress = min(length, sine_progress(progress, amplitude, wavelength))
        angle = 2 * math.pi * progress / wavelength
        lateral = amplitude * math.sin(angle)
        slope = (2 * math.pi * amplitude / wavelength) * math.cos(angle)
    sign = 1 if forward else -1
    return Pose(start[0] + dx * progress + dy * lateral,
                start[1] + dy * progress - dx * lateral, start[2],
                math.atan2(sign * (dy - dx * slope), sign * (dx + dy * slope)))
