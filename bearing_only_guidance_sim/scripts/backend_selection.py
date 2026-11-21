"""Pure backend selection for the SITL launch.

Keeping the derivation here makes the requested/effective distinction testable:
`enable_guidance` is the total switch, `guidance_backend` selects the source,
and the ROS sensor/estimator coupling must stay unchanged in the ROS backend.
"""
from dataclasses import dataclass


ACTIVE_STATES = frozenset(('running', 'scheduled'))


@dataclass(frozen=True)
class Backends:
    onboard_active: bool
    ros_guidance: bool
    ros_estimator_required: bool
    ros_estimator: bool
    seeker_requested: bool
    enable_seeker: bool


def resolve_backends(*, guidance_backend, enable_guidance,
                     enable_los_estimator, enable_seeker, los_required):
    if guidance_backend not in ('ros', 'onboard'):
        raise ValueError("guidance_backend must be 'ros' or 'onboard'")
    if not all(type(v) is bool for v in
               (enable_guidance, enable_los_estimator, enable_seeker,
                los_required)):
        raise ValueError('backend inputs must be boolean')
    onboard_active = guidance_backend == 'onboard' and enable_guidance
    ros_guidance = enable_guidance and not onboard_active
    ros_estimator_required = enable_los_estimator or los_required
    ros_estimator = ros_estimator_required and not onboard_active
    seeker_requested = enable_seeker
    if onboard_active and not seeker_requested:
        raise ValueError('onboard backend requires the simulated sensor')
    resolved_seeker = seeker_requested or ros_estimator_required or onboard_active
    return Backends(onboard_active, ros_guidance, ros_estimator_required,
                    ros_estimator, seeker_requested, resolved_seeker)


def expected_component_states(backends):
    """Expected effective components; component names match the launch."""
    return {
        'guidance_node': backends.ros_guidance,
        'los_estimator': backends.ros_estimator,
        'sim_seeker': backends.enable_seeker,
        'onboard_backend': backends.onboard_active,
    }


def effective_mismatch(expected, component_states, component_exits=()):
    """Compare requested backend intent with session-status evidence."""
    exited = {row.get('component') for row in component_exits}
    issues = []
    for name, should_run in expected.items():
        active = component_states.get(name) in ACTIVE_STATES
        if should_run and not active:
            issues.append(f'{name}_not_started')
        elif not should_run and (active or name in exited):
            issues.append(f'{name}_unexpected')
    return issues
