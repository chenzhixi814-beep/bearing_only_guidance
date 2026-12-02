"""Load the filter parameters for the C++ line-of-sight estimator."""
import math
from pathlib import Path

import yaml


def load_config(path):
    config = yaml.safe_load(Path(path).read_text())
    if not isinstance(config, dict) or set(config) != {'alpha', 'beta'}:
        raise ValueError('LOS estimator config must contain only alpha and beta')
    if not all(type(v) in (int, float) and math.isfinite(v) and 0 < v <= 1
               for v in config.values()):
        raise ValueError('alpha and beta must be finite in (0, 1]')
    return config

