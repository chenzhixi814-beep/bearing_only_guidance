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
from algorithm_inputs import fixed_limits as load_limits
from thrust_calibration import calibrate_model, G
from pn_math import geometry
from guidance_node import GuidanceNode
from algorithm_inputs import make_guidance as Guidance
from test_pn_guidance import feed


def model_fixture(tmp_path):
    model = tmp_path/'custom_drone/model.sdf'
    model.parent.mkdir(parents=True)
    model.write_text('<sdf><model><link name="base_link"><inertial><mass>2</mass></inertial></link>' + ''.join(
        f'<link name="rotor_{i}"><inertial><mass>0.016076923076923075</mass></inertial></link>'
        f'<joint name="rotor_{i}_joint"><axis><xyz>0 0 1</xyz></axis></joint>'
        f'<plugin name="gz::sim::systems::MulticopterMotorModel"><motorNumber>{i}</motorNumber>'
        f'<motorType>velocity</motorType><linkName>rotor_{i}</linkName><jointName>rotor_{i}_joint</jointName>'
        '<motorConstant>0.00001709716</motorConstant><maxRotVelocity>1000</maxRotVelocity></plugin>'
        for i in range(4)) + '</model></sdf>')
    return model


def test_calibration_and_old_new_physics(tmp_path):
    model = model_fixture(tmp_path)
    c = calibrate_model(model)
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
    with pytest.raises(ValueError): calibrate_model(base)












@pytest.mark.parametrize('flag,field', [('--speed','speed'),('--pn-gain','gain'),('--pn-forward-accel','accel_max'),('--pn-accel-max','accel_max')])
def test_retired_cli_rejected(flag,field):
    script=Path(__file__).resolve().parents[1]/'scripts/guidance_node.py'
    result=subprocess.run([sys.executable,str(script),'--target-config','unused','--camera-config','unused',
                           '--guidance-config','unused',flag,'20'],capture_output=True,text=True)
    assert result.returncode==2 and 'unrecognized arguments' in result.stderr and flag in result.stderr
