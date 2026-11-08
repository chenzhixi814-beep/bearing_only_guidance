#!/usr/bin/env python3
"""Load vehicle control parameters or save QGC tuning into a complete vehicle configuration."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import os
import shutil
import tempfile
import yaml
from vehicle_identity import MODEL_NAME, AIRFRAME_ID

# The only tuning registry: (MAV_PARAM_TYPE, minimum, maximum), from local PX4 metadata.
TUNABLE_PARAMETERS = {
    **{f'MC_{axis}RATE_K': (9, .01, 5.) for axis in ('ROLL', 'PITCH', 'YAW')},
    **{f'MC_ACRO_{axis}_MAX': (9, 0., 1800.) for axis in ('R', 'P', 'Y')},
    'MC_ROLLRATE_P': (9, .01, .5),
    'MC_ROLLRATE_I': (9, 0., None),
    'MC_ROLLRATE_D': (9, 0., .01),
    'MC_PITCHRATE_P': (9, .01, .6),
    'MC_PITCHRATE_I': (9, 0., None),
    'MC_PITCHRATE_D': (9, 0., None),
    'MC_YAWRATE_P': (9, 0., .6),
    'MC_YAWRATE_I': (9, 0., None),
    'MC_YAWRATE_D': (9, 0., None),
}


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_parameters(parameters):
    if not isinstance(parameters, dict) or not parameters:
        raise ValueError('parameters must be a nonempty mapping')
    if parameters.keys() - TUNABLE_PARAMETERS.keys():
        raise ValueError('unregistered or project-managed parameter')
    for name, value in parameters.items():
        if (type(value) not in (int, float) or not math.isfinite(value)
                or abs(value) > 3.4028234663852886e38):
            raise ValueError(f'invalid parameter {name}: expected finite REAL32')
        _, minimum, maximum = TUNABLE_PARAMETERS[name]
        if value < minimum or (maximum is not None and value > maximum):
            raise ValueError(f'invalid parameter {name}: expected [{minimum}, {maximum}]')
    return parameters


def load_parameters(config, forced=()):
    parameters = validate_parameters(config.get('parameters'))
    if parameters.keys() & set(forced):
        raise ValueError('vehicle parameters overlap project forced parameters')
    return parameters


def snapshot_vehicle(config_path, directory):
    """Record a portable full configuration, without reading mutable source on save."""
    path = Path(config_path).resolve()
    config = yaml.safe_load(path.read_text())
    if config.get('airframe', {}).get('visual_mesh'):
        config['airframe']['visual_mesh'] = str((path.parent/config['airframe']['visual_mesh']).resolve())
    (Path(directory)/'vehicle_config.resolved.yaml').write_text(render_config(config))


def render_config(config):
    """Keep saved control settings grouped by Pitch, Roll, Yaw."""
    physical = {key: value for key, value in config.items() if key != 'parameters'}
    text = yaml.safe_dump(physical, sort_keys=False)+'\nparameters:\n'
    for axis, short, label in (('PITCH','P','Pitch / 俯仰'), ('ROLL','R','Roll / 滚转'), ('YAW','Y','Yaw / 偏航')):
        text += f'\n  # {label}; K multiplies P/I/D; Acro MAX in deg/s.\n'
        for name in [*(f'MC_{axis}RATE_{term}' for term in ('K','P','I','D')), f'MC_ACRO_{short}_MAX']:
            if name in config['parameters']:
                text += f"  {name}: {config['parameters'][name]}\n"
    return text


def qgc_parameters(path, selected, *, vehicle_id, component_id):
    selected = set(selected)
    if not selected or selected - TUNABLE_PARAMETERS.keys():
        raise ValueError('--param must select registered tunable parameters')
    found = {}
    for line_number, line in enumerate(Path(path).read_text().splitlines(), 1):
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        fields = line.split()
        if len(fields) != 5:
            raise ValueError(f'QGC line {line_number}: expected five columns')
        system, component, name, raw, kind = fields
        try:
            system, component, kind = int(system), int(component), int(kind)
        except ValueError as exc:
            raise ValueError(f'QGC line {line_number}: invalid IDs/type') from exc
        if name not in selected or (system, component) != (vehicle_id, component_id):
            continue
        if name in found or kind != TUNABLE_PARAMETERS[name][0]:
            raise ValueError(f'duplicate or wrong type: {name}')
        try:
            found[name] = float(raw)
        except ValueError as exc:
            raise ValueError(f'invalid value: {name}') from exc
    if found.keys() != selected:
        raise ValueError(f'missing target flight-controller parameters: {sorted(selected-found.keys())}')
    return validate_parameters(found)


def save(session, qgc_params, output, selected=None, *, yes=False):
    session = Path(session).resolve()
    status = json.loads((session/'session-status.json').read_text())
    if status.get('shutdown_complete') is not True:
        raise ValueError('session must have shutdown_complete=true')
    resolved = json.loads((session/'vehicle_parameters.resolved.json').read_text())
    if resolved.get('vehicle') != MODEL_NAME or resolved.get('airframe_id') != AIRFRAME_ID:
        raise ValueError('session vehicle/airframe mismatch')
    parameters = qgc_parameters(qgc_params, selected or TUNABLE_PARAMETERS,
                                vehicle_id=resolved['vehicle_id'], component_id=resolved['component_id'])
    output = Path(output).expanduser().resolve()
    installed = Path(__file__).resolve().parents[1]
    if ('install' in output.parts or (output.is_relative_to(installed/'config') and 'share' in installed.parts)):
        raise ValueError('cannot save into installed configuration; use the source config or data/')
    previous = resolved.get('parameters', {})
    print(json.dumps({name: {'old': previous.get(name), 'new': value} for name,value in parameters.items()}, indent=2))
    data = yaml.safe_load((session/'vehicle_config.resolved.yaml').read_text())
    # Update selected controls, retaining all other controls and physical settings.
    data['parameters'].update(parameters)
    load_parameters(data)
    if yes:
        output.parent.mkdir(parents=True, exist_ok=True)
        if output.exists():
            shutil.copy2(output, output.with_name(output.name+'.'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')+'.bak'))
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', dir=output.parent, delete=False) as stream:
                temporary = Path(stream.name)
                stream.write(render_config(data))
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, output)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    save_parser = commands.add_parser('save')
    for name in ('session', 'qgc-params', 'output'):
        save_parser.add_argument('--'+name, required=True, type=Path)
    save_parser.add_argument('--param', action='append')
    save_parser.add_argument('--yes', action='store_true')
    args = parser.parse_args()
    save(args.session, args.qgc_params, args.output, args.param, yes=args.yes)


def verify_startup(directory):
    """Validate immutable startup readback, including tunable initial values."""
    directory = Path(directory)
    sentinel = directory/'px4_parameters.initial.complete'
    if not sentinel.exists():
        return False
    requested = json.loads((directory/'px4_parameters.requested.json').read_text())
    actual = {}
    for line in (directory/'px4_parameters.actual.tsv').read_text().splitlines():
        name, value = line.split()
        if name in actual:
            raise ValueError(f'duplicate startup parameter {name}')
        actual[name] = float(value)
    if actual.keys() != requested.keys():
        raise ValueError('incomplete startup parameter readback')
    for name, expected in requested.items():
        value = actual[name]
        # Integral requests include all managed PX4 integer parameters.
        integer = float(expected).is_integer()
        if not math.isfinite(value) or abs(value-float(expected)) > (0 if integer else 1e-4):
            raise ValueError(f'initial parameter mismatch: {name}={value}, requested {expected}')
    (directory/'px4_parameters.initial.verified.json').write_text(json.dumps(actual, indent=2))
    return True


if __name__ == '__main__':
    main()
