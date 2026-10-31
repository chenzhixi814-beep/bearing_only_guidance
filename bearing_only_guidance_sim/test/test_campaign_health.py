"""Health probes must excite the measured axis and fail closed on bad fits."""
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from measure_performance_response import pitch_probe_acceleration, fit_quality


def test_pitch_probe_rotates_with_heading():
    assert pitch_probe_acceleration(1., math.pi/2) == pytest.approx([0., 1., 0.])
    assert pitch_probe_acceleration(1., 0.) == [1., 0., 0.]


@pytest.mark.parametrize('values,rms,success', [([.1, 0.], .01, True),
    ([.1, .02], .2, True), ([.1, .02], .01, False), ([float('nan'), .02], .01, True)])
def test_bad_fit_cannot_pass(values, rms, success):
    assert not fit_quality(values, ([.001, 0.], [2., 1.]), rms, success)[1]


def test_valid_fit_reports_boundary_distance():
    fractions, passed = fit_quality([.1, .02], ([.001, 0.], [2., 1.]), .01, True)
    assert passed and min(fractions) > .001
