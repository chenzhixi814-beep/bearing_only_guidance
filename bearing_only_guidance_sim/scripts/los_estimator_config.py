"""Load the filter parameters for the C++ line-of-sight estimator."""
import math
from pathlib import Path

import yaml


def load_config(path):
    config = yaml.safe_load(Path(path).read_text())
    gains = {'alpha', 'beta'}
    cutoff_name = 'center_los_cutoff_hz'
    if (not isinstance(config, dict) or not gains <= config.keys()
            or config.keys() - gains - {cutoff_name}):
        raise ValueError('LOS estimator config requires alpha and beta and allows center_los_cutoff_hz')
    if not all(type(config[k]) in (int, float) and math.isfinite(config[k])
               and 0 < config[k] <= 1 for k in gains):
        raise ValueError('alpha and beta must be finite in (0, 1]')
    if cutoff_name in config:
        cutoff = config[cutoff_name]
        if type(cutoff) not in (int, float) or not math.isfinite(cutoff) or cutoff <= 0:
            raise ValueError('center_los_cutoff_hz must be finite and positive')
    return config

