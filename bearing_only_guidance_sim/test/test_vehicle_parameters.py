"""Tuning boundaries, standard QGC parsing, session provenance and atomic saves."""
import json
from pathlib import Path
import pytest
import yaml
from vehicle_parameters import load_parameters, snapshot_vehicle, save, qgc_parameters, TUNABLE_PARAMETERS, verify_startup
from vehicle_performance import load_performance

PACKAGE = Path(__file__).resolve().parents[1]


def vehicle_config(tmp_path, **updates):
    data = yaml.safe_load((PACKAGE/'config/custom_drone.yaml').read_text())
    data.update(updates)
    path = tmp_path/'vehicle.yaml'
    path.write_text(yaml.safe_dump(data))
    return path


@pytest.mark.parametrize('updates', [dict(schema_version=True), dict(vehicle='x500'), dict(airframe_id=4001),
    dict(parameters={'SYS_AUTOSTART': 22000}), dict(parameters={'MC_ROLLRATE_K': float('nan')}),
    dict(parameters={'MC_ROLLRATE_K': True}), dict(parameters={'MC_ROLLRATE_K': 0}), dict(parameters={'MC_ROLLRATE_K': 6})])
def test_invalid_vehicle_parameters(tmp_path, updates):
    with pytest.raises(ValueError):
        load_performance(vehicle_config(tmp_path, **updates))


def test_overlap_rejected(tmp_path):
    config = load_performance(PACKAGE/'config/custom_drone.yaml')
    with pytest.raises(ValueError, match='overlap'):
        load_parameters(config, ['MC_ROLLRATE_K'])


def export(path, values=(.31,.32,.33,120.,130.,140.)):
    values = (*values, .16, .21, .004, .16, .21, .004, .21, .11, .001)
    text = '# Vehicle-Id Component-Id Name Value Type\n'
    for name,value in zip(TUNABLE_PARAMETERS, values):
        text += f'1\t42\t{name}\t99\t9\n1\t1\t{name}\t{value}\t9\n'
    path.write_text(text+'1 1 SYS_AUTOSTART 4001 6\n')
    return path


@pytest.mark.parametrize('change', ['duplicate','missing','nan','type','csv'])
def test_qgc_rejects_invalid_export(tmp_path, change):
    path = export(tmp_path/'qgc.params')
    text = path.read_text()
    if change == 'duplicate': text += '1 1 MC_ROLLRATE_K .4 9\n'
    if change == 'missing': text = '\n'.join(line for line in text.splitlines() if 'MC_ROLLRATE_K' not in line)
    if change == 'nan': text = text.replace('0.31','nan')
    if change == 'type': text = text.replace('0.31\t9','0.31\t6')
    if change == 'csv': text = 'MC_ROLLRATE_K,0.31'
    path.write_text(text)
    with pytest.raises(ValueError):
        qgc_parameters(path, TUNABLE_PARAMETERS, vehicle_id=1, component_id=1)


def test_save_preview_backup_and_session_boundaries(tmp_path):
    session = tmp_path/'session'; session.mkdir()
    status = session/'session-status.json'
    status.write_text(json.dumps({'shutdown_complete': True, 'clean_shutdown': False}))
    snapshot_vehicle(PACKAGE/'config/custom_drone.yaml', session)
    original_config = yaml.safe_load((session/'vehicle_config.resolved.yaml').read_text())
    source = dict(vehicle='custom_drone', airframe_id=22000, parameters=original_config['parameters'],
                  vehicle_id=1, component_id=1, px4_head='test')
    resolved = session/'vehicle_parameters.resolved.json'
    resolved.write_text(json.dumps(source))
    params = export(tmp_path/'qgc.params')
    output = tmp_path/'data/custom_drone.yaml'
    data = save(session, params, output)
    assert not output.exists()
    assert data['parameters'] == dict(zip(TUNABLE_PARAMETERS, [.31,.32,.33,120.,130.,140.,.16,.21,.004,.16,.21,.004,.21,.11,.001]))
    assert data['airframe'] == original_config['airframe']
    save(session, params, output, yes=True)
    original = output.read_bytes()
    export(params, (.41,.42,.43,150.,160.,170.))
    save(session, params, output, yes=True)
    assert next(output.parent.glob('*.bak')).read_bytes() == original
    assert load_parameters(load_performance(output)) == dict(zip(TUNABLE_PARAMETERS, [.41,.42,.43,150.,160.,170.,.16,.21,.004,.16,.21,.004,.21,.11,.001]))
    assert '# Pitch / 俯仰' in output.read_text()
    assert Path(load_performance(output)['airframe']['visual_mesh']).is_file()
    # Explicit partial saves retain the other controller settings.
    partial = save(session, params, tmp_path/'partial.yaml', ['MC_ROLLRATE_K'], yes=True)
    assert partial['parameters']['MC_PITCHRATE_K'] == original_config['parameters']['MC_PITCHRATE_K']
    with pytest.raises(ValueError): save(session, params, tmp_path/'install/config/bad.yaml', yes=True)
    with pytest.raises(ValueError): save(session, params, output, ['CAL_ACC0_ID'], yes=True)
    status.write_text('{"shutdown_complete":false}')
    with pytest.raises(ValueError, match='shutdown_complete'): save(session, params, output, yes=True)
    status.write_text('{"shutdown_complete":true}')
    source['airframe_id'] = 4001; resolved.write_text(json.dumps(source))
    with pytest.raises(ValueError, match='mismatch'): save(session, params, output, yes=True)


def test_initial_readback_checks_tuning_and_exact_integers(tmp_path):
    assert verify_startup(tmp_path) is False
    (tmp_path/'px4_parameters.initial.complete').touch()
    (tmp_path/'px4_parameters.requested.json').write_text(json.dumps({'SYS_AUTOSTART':'22000','MC_ROLLRATE_K':'.28'}))
    actual = tmp_path/'px4_parameters.actual.tsv'
    actual.write_text('SYS_AUTOSTART\t22000\nMC_ROLLRATE_K\t.28001\n')
    assert verify_startup(tmp_path)
    request = tmp_path/'px4_parameters.requested.json'
    request.write_text(json.dumps({'SYS_AUTOSTART':'22000','MC_ROLLRATE_K':'.28','MPC_ACC_DECOUPLE':'1'}))
    actual.write_text('SYS_AUTOSTART\t22000\nMC_ROLLRATE_K\t.28\nMPC_ACC_DECOUPLE\t1\n')
    assert verify_startup(tmp_path)
    actual.write_text('SYS_AUTOSTART\t22000\nMC_ROLLRATE_K\t.28\nMPC_ACC_DECOUPLE\t0\n')
    with pytest.raises(ValueError, match='MPC_ACC_DECOUPLE'):
        verify_startup(tmp_path)
    request.write_text(json.dumps({'SYS_AUTOSTART':'22000','MC_ROLLRATE_K':'.28'}))
    actual.write_text('SYS_AUTOSTART\t22000.00001\nMC_ROLLRATE_K\t.28\n')
    with pytest.raises(ValueError, match='initial parameter mismatch'): verify_startup(tmp_path)
    actual.write_text('SYS_AUTOSTART\t22000\nMC_ROLLRATE_K\t.29\n')
    with pytest.raises(ValueError, match='initial parameter mismatch'): verify_startup(tmp_path)


@pytest.mark.parametrize('value,valid', [(0., True), (1800., True), (-1., False), (1801., False),
    (float('nan'), False), (True, False)])
def test_acro_rate_bounds(tmp_path, value, valid):
    path = vehicle_config(tmp_path, parameters={'MC_ACRO_R_MAX': value})
    if valid:
        assert load_parameters(load_performance(path))['MC_ACRO_R_MAX'] == value
    else:
        with pytest.raises(ValueError):
            load_performance(path)


@pytest.mark.parametrize('name,value,valid', [
    ('MC_ROLLRATE_P', .5, True), ('MC_ROLLRATE_P', .51, False),
    ('MC_PITCHRATE_P', .6, True), ('MC_PITCHRATE_P', .61, False),
    ('MC_ROLLRATE_D', .01, True), ('MC_ROLLRATE_D', .011, False),
    ('MC_YAWRATE_D', 0., True), ('MC_YAWRATE_D', -0.001, False),
    ('MC_PITCHRATE_I', float('inf'), False), ('MC_PITCHRATE_D', 1e100, False)])
def test_pid_metadata_bounds(tmp_path, name, value, valid):
    path = vehicle_config(tmp_path, parameters={name: value})
    if valid:
        assert load_parameters(load_performance(path))[name] == value
    else:
        with pytest.raises(ValueError):
            load_performance(path)
