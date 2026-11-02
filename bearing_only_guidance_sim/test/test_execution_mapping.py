"""Independent mapping, configuration, transport and rotation regression."""
import copy
import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
import numpy as np
import pytest
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from static_constraints import nominal
from algorithm_inputs import fixed_limits as load_limits
from thrust_calibration import calibrate_x500, G
from px4_mapping_monitor import read_parameters
from pn_math import geometry
from guidance_node import GuidanceNode
from algorithm_inputs import make_guidance as Guidance
from test_pn_guidance import feed


def model_fixture(tmp_path):
    models = tmp_path / 'Tools/simulation/gz/models'
    (models / 'x500').mkdir(parents=True)
    (models / 'x500_base').mkdir()
    (models/'x500/model.sdf').write_text('<sdf><model><include merge="true"><uri>model://x500_base</uri></include>' + ''.join(
        f'<plugin name="gz::sim::systems::MulticopterMotorModel"><motorNumber>{i}</motorNumber>'
        f'<motorType>velocity</motorType><linkName>rotor_{i}</linkName><jointName>rotor_{i}_joint</jointName>'
        '<motorConstant>0.00001709716</motorConstant><maxRotVelocity>1000</maxRotVelocity></plugin>'
        for i in range(4)) + '</model></sdf>')
    base = models/'x500_base/model.sdf'
    base.write_text('<sdf><model><link name="base_link"><inertial><mass>2</mass></inertial></link>' + ''.join(
        f'<link name="rotor_{i}"><inertial><mass>0.016076923076923075</mass></inertial></link>'
        f'<joint name="rotor_{i}_joint"><axis><xyz>0 0 1</xyz></axis></joint>' for i in range(4)) + '</model></sdf>')
    return base


def test_calibration_and_old_new_physics(tmp_path):
    model_fixture(tmp_path)
    c = calibrate_x500(tmp_path)
    assert c['hover_thrust'] == pytest.approx(.29601324183)
    capacity = 4*c['motor_constant']*c['max_rot_velocity']**2/c['mass_kg']
    # Old min=150, max=1000, linear motor-speed curve at 0.6.
    old_up = 4*c['motor_constant']*(150+850*.6)**2/c['mass_kg']-G
    assert old_up == pytest.approx(4.62429, abs=.001)
    assert capacity*c['hover_thrust']-G == pytest.approx(0., abs=1e-12)


@pytest.mark.parametrize('before,after', [('0 0 1','0 1 0'), ('<mass>2</mass>','<mass>nan</mass>'),
    ('name="rotor_3"','name="other"')])
def test_calibration_refuses_unsupported(tmp_path,before,after):
    base=model_fixture(tmp_path);base.write_text(base.read_text().replace(before,after))
    with pytest.raises(ValueError): calibrate_x500(tmp_path)


def test_per_method_config_and_validation(tmp_path):
    c=load_limits()
    assert c['default_method']=='pn'
    assert c['enable_fov_constraints'] is False
    assert all('constraint_mode' not in fields for fields in c['methods'].values())
    assert c['methods']['pn']['forward_accel_min'] <= c['methods']['pn']['forward_accel_max'] <= c['accel_max']
    for key in ('speed', 'velocity_gain'):
        broken=copy.deepcopy(c);broken['methods']['pursuit'][key]=math.nan
        path=tmp_path/'bad.yaml';path.write_text(yaml.safe_dump(broken))
        with pytest.raises(ValueError): load_limits(path)


@pytest.mark.parametrize('axis', np.eye(3).tolist()+(-np.eye(3)).tolist())
def test_independent_signs_and_rotations(axis):
    u=np.array(axis);other=np.roll(u,1);r=20*u
    own=4*u;target=2*other
    geo=geometry(r,target-own)
    expected=3*4*(target/20)+2*u
    assert nominal('pn',geo,own,target,1,1,100, dict(gain=3, closing_speed=6, closing_speed_gain=1, forward_accel_min=0, forward_accel_max=20, startup_speed=2))==pytest.approx(expected)
    assert nominal('pursuit',geo,own,target,1,1,100, dict(gain=3, closing_speed=6, closing_speed_gain=1, forward_accel_min=0, forward_accel_max=20, startup_speed=2))==pytest.approx(-3*u)
    zero=np.zeros(3)
    assert nominal('parallel_truth',geo,own,zero,1,1,100, dict(gain=3, closing_speed=6, closing_speed_gain=1, forward_accel_min=0, forward_accel_max=20, startup_speed=2))==pytest.approx(
        nominal('pursuit',geo,own,zero,1,1,100, dict(gain=3, closing_speed=6, closing_speed_gain=1, forward_accel_min=0, forward_accel_max=20, startup_speed=2)))


def test_explicit_pn_limit_and_publish_acknowledgement():
    limits=load_limits();limits['accel_max']=20
    limits['methods']['pn']['forward_accel_max']=12.
    g=Guidance(method='pn_truth',limits=limits)
    feed(g,10**9,True,r=(10.,0.,-10.))
    status,hb,sp,_=g.tick(10**9)
    assert math.hypot(*sp.acceleration)==pytest.approx(12)
    assert g.selector.previous is None and g.last_publish_time is None
    assert g.constraint_diagnostic['executed'] is None
    g.published(sp)
    assert g.last_publish_time==10**9 and g.selector.previous is not None
    assert math.isnan(sp.yawspeed)


def test_joystick_live_parameter_check(monkeypatch):
    import px4_mapping_monitor as monitor
    values={'MC_AIRMODE':2,'MAN_ARM_GESTURE':0}
    monkeypatch.setattr(monitor.subprocess,'run',lambda cmd,**kw: SimpleNamespace(stdout=str(values[cmd[-1]])))
    assert read_parameters('/px4-param',values)==values
    values['MC_AIRMODE']=1
    with pytest.raises(ValueError,match='MC_AIRMODE'): read_parameters('/px4-param',{'MC_AIRMODE':2})


@pytest.mark.parametrize('axis', ['ROLL', 'PITCH', 'YAW'])
def test_live_rate_tuning_preserves_mapping_checks(monkeypatch, axis):
    import px4_mapping_monitor as monitor
    gain = f'MC_{axis}RATE_K'
    values = {gain: .5, 'MPC_THR_HOVER': 1/6, 'CA_ROTOR0_CT': 6.5}
    monkeypatch.setattr(monitor.subprocess, 'run',
                        lambda cmd, **kw: SimpleNamespace(stdout=str(values[cmd[-1]])))
    requested = dict(values, **{gain: .28})
    assert read_parameters('/px4-param', requested) == values
    values['CA_ROTOR0_CT'] = 1.
    with pytest.raises(ValueError, match='CA_ROTOR0_CT'):
        read_parameters('/px4-param', requested)
    values['CA_ROTOR0_CT'] = 6.5
    values[gain] = float('nan')
    with pytest.raises(ValueError, match=gain):
        read_parameters('/px4-param', requested)


@pytest.mark.parametrize('flag,field', [('--speed','speed'),('--pn-gain','gain'),('--pn-forward-accel','forward_accel'),('--pn-accel-max','accel_max')])
def test_retired_cli_rejected(flag,field):
    script=Path(__file__).resolve().parents[1]/'scripts/guidance_node.py'
    result=subprocess.run([sys.executable,str(script),'--target-config','unused','--camera-config','unused',
                           '--guidance-config','unused',flag,'20'],capture_output=True,text=True)
    assert result.returncode==2 and 'retired' in result.stderr and field in result.stderr


def test_rotation_equivariance():
    from scipy.spatial.transform import Rotation
    rotation=Rotation.from_euler('xyz', [.6,-.4,1.2]).as_matrix()
    r=np.array([15.,-20.,-30.]);own=np.array([5.,2.,-1.]);target=np.array([-3.,4.,2.])
    for method in ('pn','pursuit','parallel_truth'):
        original=nominal(method,geometry(r,target-own),own,target,1.,1.,5., dict(gain=3, closing_speed=6, closing_speed_gain=1, forward_accel_min=0, forward_accel_max=5, startup_speed=2))
        rotated=nominal(method,geometry(rotation@r,rotation@(target-own)),rotation@own,rotation@target,1.,1.,5., dict(gain=3, closing_speed=6, closing_speed_gain=1, forward_accel_min=0, forward_accel_max=5, startup_speed=2))
        assert rotated==pytest.approx(rotation@original)


def test_failed_transport_does_not_record_execution():
    g=Guidance(method='pn_truth')
    feed(g,10**9,True,r=(10.,0.,-10.))
    class Output:
        def __init__(self,fail=False): self.fail=fail
        def publish(self,msg):
            if self.fail: raise RuntimeError('transport failed')
    node=SimpleNamespace(guidance=g,outputs=[Output(),Output(),Output(True),Output()],
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10**9)))
    with pytest.raises(RuntimeError,match='transport failed'): GuidanceNode.cycle(node)
    assert g.selector.previous is None and g.last_publish_time is None
    assert g.constraint_diagnostic['executed'] is None


@pytest.mark.parametrize('values,valid', [((0,0,0),True),((0,1,0),True),((0,0,-2),True),
    ((1,1,0),False),((math.nan,0,0),False),((0,3,0),False)])
def test_operator_step_validation(values,valid):
    from acceleration_interface_test import validate_step
    assert validate_step(values)==valid


def test_nominal_verification_deadline_holds(monkeypatch):
    import static_constraints as module
    from algorithm_inputs import fixed_camera as default_camera
    selector=module.StaticSelector(default_camera(),load_limits(),'static_filter')
    clock=[0.]
    monkeypatch.setattr(module.time,'perf_counter',lambda:clock[0])
    verify=selector.verify
    def late(*args):
        result=verify(*args)
        clock[0]=.02
        return result
    monkeypatch.setattr(selector,'verify',late)
    sight=np.array([1.,0.,-1.])/math.sqrt(2)
    result=selector.select((0,0,0,0),sight,(0,0,0))
    assert result.command is None and not result.feasible and result.reason=='solver deadline'


@pytest.mark.parametrize('value', [None, 'false', 0, 1, [], {}])
def test_global_fov_switch_requires_boolean(tmp_path,value):
    config=load_limits();config['enable_fov_constraints']=value
    path=tmp_path/'guidance.yaml';path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError,match='enable_fov_constraints must be boolean'):
        load_limits(path)


def test_removed_per_method_mode_and_preview_are_rejected(tmp_path):
    from static_constraints import StaticSelector
    from algorithm_inputs import fixed_camera as default_camera
    config=load_limits();config['methods']['pn']['constraint_mode']='static_filter'
    path=tmp_path/'guidance.yaml';path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError,match='methods.pn'):
        load_limits(path)
    with pytest.raises(ValueError,match='unknown constraint mode'):
        StaticSelector(default_camera(),load_limits(),'static_preview')


@pytest.mark.parametrize('method', ['pn_truth', 'pursuit_truth', 'parallel_truth'])
@pytest.mark.parametrize('state', ['tracking', 'holding'])
@pytest.mark.parametrize('mapping_ready', [True, False])
def test_armed_cycle_publishes_json_diagnostic_after_float32_transport(method, state, mapping_ready):
    import json
    limits = load_limits()
    limits['enable_fov_constraints'] = state == 'holding'
    g = Guidance(method=method, limits=limits)
    feed(g, 10**9, True, r=(0., 0., 10.) if state == 'holding' else (10., 0., -10.))

    class Output:
        def __init__(self): self.messages = []
        def publish(self, msg): self.messages.append(msg)

    warnings = []
    outputs = [Output() for _ in range(4)]
    node = SimpleNamespace(
        guidance=g, outputs=outputs, last_reason=None,
        require_mapping_ready=True, mapping_ready=mapping_ready, mapping_received=10**9,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**9)),
        get_logger=lambda: SimpleNamespace(warning=warnings.append, info=lambda _: None),
        preview_attitudes=[], feedback_publisher=Output(), command_publisher=Output(), command_body_publisher=Output(),
        constraint_output=Output(), rate_output=Output(), acceleration_output=Output(), acceleration_body_output=Output())
    GuidanceNode.cycle(node)
    assert g.state == state
    assert outputs[1].messages and outputs[2].messages
    assert not warnings
    assert len(node.constraint_output.messages) == 1
    diagnostic = json.loads(node.constraint_output.messages[0].data)
    if not mapping_ready:
        assert outputs[0].messages[-1].state == 'mapping_wait'
        assert outputs[0].messages[-1].setpoint_published
        assert list(outputs[2].messages[-1].acceleration) == [0., 0., 0.]
        assert g.last_publish_time == 10**9
        assert diagnostic['executed']['interface'] == 'mapping_wait'
        assert diagnostic['executed']['acceleration'] == [0., 0., 0.]
        assert diagnostic['executed']['neutral_handover'] is True
        assert diagnostic['state'] == 'mapping_wait'
        assert outputs[1].messages[-1].acceleration
        assert not outputs[1].messages[-1].position
        return
    field = 'acceleration' if state == 'tracking' else 'position'
    assert diagnostic['executed'][field] == pytest.approx(
        list(getattr(outputs[2].messages[0], field)))


def test_mapping_wait_keeps_publish_liveness_and_recovers():
    limits = load_limits()
    g = Guidance(method='pn_truth', limits=limits)
    feed(g, 10**9, True)

    class Output:
        def __init__(self): self.messages = []
        def publish(self, msg): self.messages.append(msg)

    now = [10**9]
    outputs = [Output() for _ in range(4)]
    node = SimpleNamespace(
        guidance=g, outputs=outputs, last_reason=None,
        require_mapping_ready=True, mapping_ready=False, mapping_received=10**9,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now[0])),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None, info=lambda _: None),
        preview_attitudes=[], feedback_publisher=Output(), command_publisher=Output(),
        command_body_publisher=Output(), constraint_output=Output(), rate_output=Output(),
        acceleration_output=Output(), acceleration_body_output=Output())
    GuidanceNode.cycle(node)
    assert g.last_publish_time == 10**9
    assert outputs[0].messages[-1].state == 'mapping_wait'
    assert not g.locked
    for t in range(10**9+20_000_000, 10**9+520_000_000, 20_000_000):
        now[0] = t
        feed(g, t, True)
        GuidanceNode.cycle(node)
        assert outputs[0].messages[-1].state == 'mapping_wait'
        assert outputs[1].messages[-1].acceleration
        assert not outputs[1].messages[-1].position
        assert g.last_publish_time == t
        assert g.tracking.pending is None
        assert g.tracking.consumed is None
        assert not g.locked
    now[0] += 20_000_000
    feed(g, now[0], True)
    node.mapping_ready = True
    node.mapping_received = now[0]
    GuidanceNode.cycle(node)
    assert outputs[0].messages[-1].state == 'tracking'
    recovery = outputs[2].messages[-1]
    assert recovery.acceleration == pytest.approx(g.constraint_diagnostic['nominal'])
    assert g.last_acceleration_time == now[0]
    assert g.selector.previous is not None


def test_open_loop_bypass_preserves_nominal_even_outside_mapping_domain():
    limits = load_limits()
    limits['acceleration_tracking']['enabled'] = False
    limits['enable_fov_constraints'] = False
    g = Guidance(method='pn_truth', limits=limits)
    # Target 45 degrees below the UAV: NED r_D is positive (down).
    feed(g, 10**9, True, r=(10., 0., 10.))
    _, _, setpoint, _ = g.tick(10**9)
    assert setpoint is not None
    assert setpoint.acceleration == pytest.approx(g.constraint_diagnostic['nominal'])
    assert setpoint.acceleration[2] > G
    assert math.hypot(*setpoint.acceleration) <= limits['accel_max'] + 1e-6


def test_mapping_wait_does_not_mask_latched_fault():
    g = Guidance(method='pn_truth', limits=load_limits())
    feed(g, 10**9, True)
    g.locked = True

    class Output:
        def __init__(self): self.messages = []
        def publish(self, msg): self.messages.append(msg)

    outputs = [Output() for _ in range(4)]
    node = SimpleNamespace(
        guidance=g, outputs=outputs, last_reason=None,
        require_mapping_ready=True, mapping_ready=False, mapping_received=10**9,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**9)),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None, info=lambda _: None),
        preview_attitudes=[], feedback_publisher=Output(), command_publisher=Output(),
        command_body_publisher=Output(), constraint_output=Output(), rate_output=Output(),
        acceleration_output=Output(), acceleration_body_output=Output())
    GuidanceNode.cycle(node)
    assert outputs[0].messages[-1].state == 'fault'
    assert not outputs[2].messages
    assert g.locked
