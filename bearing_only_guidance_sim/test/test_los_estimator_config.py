from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))


def test_filter_config_is_independent_and_strict(tmp_path):
    from los_estimator_config import load_config
    p = tmp_path/'los.yaml'
    p.write_text('alpha: 0.85\nbeta: 0.05\n')
    assert load_config(p) == dict(alpha=.85, beta=.05)
    p.write_text('alpha: 0.85\nbeta: 0.05\ncenter_los_cutoff_hz: 4\n')
    assert load_config(p)['center_los_cutoff_hz'] == 4
    for text in ('alpha: 0\nbeta: .05\n', 'alpha: .85\nbeta: .05\nspeed: 1\n'):
        p.write_text(text)
        with pytest.raises(ValueError): load_config(p)
    for cutoff in ('0', '.inf', 'true'):
        p.write_text(f'alpha: .85\nbeta: .05\ncenter_los_cutoff_hz: {cutoff}\n')
        with pytest.raises(ValueError, match='center_los_cutoff_hz'):
            load_config(p)

