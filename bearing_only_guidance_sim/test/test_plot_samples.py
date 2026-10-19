"""Acquisition timestamps and raw values must survive plotting conversion."""
import sys
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import pytest
from px4_msgs.msg import VehicleLocalPosition, VehicleAttitude, SensorCombined
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from plot_samples import local_samples, attitude_sample, imu_samples


def local():
    msg = VehicleLocalPosition()
    msg.timestamp_sample = 1_234_567
    msg.xy_valid = msg.z_valid = msg.v_xy_valid = msg.v_z_valid = True
    msg.x, msg.y, msg.z = 10., -20., 0.25
    msg.vx, msg.vy, msg.vz = -1., 2., 3.
    return msg


def test_local_values_and_microseconds():
    p, v = local_samples(local())
    assert (p.header.stamp.sec, p.header.stamp.nanosec) == (1, 234567000)
    assert (p.point.x, p.point.y, p.point.z) == (10., -20., .25)
    assert (v.vector.x, v.vector.y, v.vector.z) == (-1., 2., 3.)


@pytest.mark.parametrize('flag,index', [('xy_valid', 0), ('z_valid', 0), ('v_xy_valid', 1), ('v_z_valid', 1)])
def test_invalid_local(flag, index):
    msg = local(); setattr(msg, flag, False)
    assert local_samples(msg)[index] is None
    assert local_samples(msg)[1-index] is not None


def test_nan_and_zero_time():
    msg = local(); msg.x = float('nan')
    assert local_samples(msg)[0] is None
    msg.timestamp_sample = 0
    assert local_samples(msg) == (None, None)


def test_quaternion_reordering_only():
    msg = VehicleAttitude(); msg.timestamp_sample = 2_000_001
    msg.q = [2., -3., 4., -5.]
    out = attitude_sample(msg)
    assert (out.quaternion.w, out.quaternion.x, out.quaternion.y, out.quaternion.z) == tuple(msg.q)
    assert out.header.stamp.nanosec == 1000


@pytest.mark.parametrize('relative,expected', [(-250, (0, 999750000)), (250, (1, 250000)), (0, (1, 0)), (2147483647, None), (-1000001, None)])
def test_imu_relative(relative, expected):
    msg = SensorCombined(); msg.timestamp = 1_000_000
    msg.accelerometer_timestamp_relative = relative
    msg.gyro_rad = [1., -2., 3.]; msg.accelerometer_m_s2 = [-4., 5., -6.]
    gyro, acceleration = imu_samples(msg)
    assert (gyro.vector.x, gyro.vector.y, gyro.vector.z) == tuple(msg.gyro_rad)
    if expected is None:
        assert acceleration is None
    else:
        assert (acceleration.header.stamp.sec, acceleration.header.stamp.nanosec) == expected
        assert (acceleration.vector.x, acceleration.vector.y, acceleration.vector.z) == tuple(msg.accelerometer_m_s2)


def test_delayed_delivery_does_not_restamp():
    msg = local()
    before = local_samples(msg)
    time.sleep(.05)  # Delay delivery of the same acquisition.
    assert local_samples(msg) == before


def test_layout_uses_only_stamped_sources():
    root = ET.parse(Path(__file__).resolve().parents[2] / 'plotjuggler/IMU_Data.pj4.xml').getroot()
    for item in [*root.iter('curve'), *root.iter('input')]:
        assert not item.get('topic', '').startswith('/fmu/')
    assert len(list(root.iter('Tab'))) == 12
