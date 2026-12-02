"""Export the already validated session result; no second set of algorithm defaults."""
import argparse
import json
import math
from pathlib import Path


def export_resolved_core(path, guidance, camera, estimator):
    resolved = dict(schema_version=1, guidance=guidance,
                    camera_tilt_rad=math.radians(camera['tilt_deg']),
                    los_estimator=estimator)
    if estimator is None:
        resolved.pop('los_estimator')
    Path(path).write_text(json.dumps(resolved, indent=2, sort_keys=True, allow_nan=False) + '\n')
    return resolved


def main():
    from guidance_core import load_limits
    from camera_up import load_camera_config
    from los_estimator_config import load_config
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--guidance-config', required=True)
    parser.add_argument('--camera-config', required=True)
    parser.add_argument('--los-config')
    parser.add_argument('--vehicle-config', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    from vehicle_performance import load_performance
    export_resolved_core(args.output, load_limits(args.guidance_config, vehicle=load_performance(args.vehicle_config)),
                         load_camera_config(args.camera_config), load_config(args.los_config) if args.los_config else None)


if __name__ == '__main__':
    main()
