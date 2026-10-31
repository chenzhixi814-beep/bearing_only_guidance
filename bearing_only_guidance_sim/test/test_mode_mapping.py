"""Mode switches preserve the flight mapping and wait for PX4's update interval."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from px4_mapping_monitor import decoupling_for_mode, coupled_mapping_ready
from px4_msgs.msg import VehicleStatus


def test_only_landing_and_return_are_decoupled():
    landing_modes = {VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
                     VehicleStatus.NAVIGATION_STATE_AUTO_RTL,
                     VehicleStatus.NAVIGATION_STATE_AUTO_PRECLAND}
    for mode in range(32):
        assert decoupling_for_mode(mode) == int(mode in landing_modes)


def test_readback_alone_does_not_release_guidance():
    assert not coupled_mapping_ready(0, None, 2_000_000_000)
    assert not coupled_mapping_ready(0, 1, 2_000_000_000)
    assert not coupled_mapping_ready(0, 0, 1_199_999_999)
    assert coupled_mapping_ready(0, 0, 1_200_000_000)
    assert not coupled_mapping_ready(1, 1, 2_000_000_000)
