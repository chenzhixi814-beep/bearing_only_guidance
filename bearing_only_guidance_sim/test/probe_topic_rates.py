#!/usr/bin/env python3
"""Read-only rate audit of published project/PX4 topics, using raw CDR callbacks."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import struct
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=30)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('topic_rate_probe')
    records = defaultdict(lambda: {'arrivals': [], 'stamps': []})
    subscriptions = []
    errors = {}
    warmup = time.monotonic()+3
    while time.monotonic() < warmup:
        rclpy.spin_once(node, timeout_sec=.1)
    for topic, types in node.get_topic_names_and_types():
        if not (topic == '/clock' or topic.startswith(('/sim/', '/seeker/', '/fmu/'))):
            continue
        if not node.count_publishers(topic):
            continue
        try:
            kind = get_message(types[0])
            fields = list(kind.get_fields_and_field_types())
            record = records[topic]
            record['type'] = types[0]
            record['publishers'] = node.count_publishers(topic)
            stamp_kind = ('ros' if fields[0] in ('header', 'clock') else
                          'px4' if fields[0] == 'timestamp' else None)
            sample_offset = 12 if len(fields)>1 and fields[1] == 'timestamp_sample' else 4
            def callback(raw, record=record, stamp_kind=stamp_kind, sample_offset=sample_offset):
                record['arrivals'].append(time.monotonic())
                if stamp_kind == 'ros':
                    sec, ns = struct.unpack_from('<iI', raw, 4)
                    record['stamps'].append(sec*10**9+ns)
                elif stamp_kind == 'px4':
                    record['stamps'].append(struct.unpack_from('<Q', raw, sample_offset)[0]*1000)
            subscriptions.append(node.create_subscription(kind, topic, callback,
                                                          qos_profile_sensor_data, raw=True))
        except Exception as exc:
            errors[topic] = str(exc)
    # Let discovery settle, then discard startup samples.
    deadline = time.monotonic()+2
    while time.monotonic()<deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    for record in records.values():
        record['arrivals'].clear()
        record['stamps'].clear()
    start = time.monotonic()
    while time.monotonic()-start < args.seconds:
        rclpy.spin_once(node, timeout_sec=.05)
    elapsed = time.monotonic()-start
    result = {'wall_seconds': elapsed, 'errors': errors, 'topics': {}}
    for topic, record in sorted(records.items()):
        arrivals, stamps = record.pop('arrivals'), record.pop('stamps')
        count = len(arrivals)
        record.update(count=count, wall_hz=count/elapsed)
        if len(stamps)>1:
            gaps = sorted(b-a for a,b in zip(stamps,stamps[1:]))
            span = (stamps[-1]-stamps[0])/1e9
            record.update(sim_hz=(len(stamps)-1)/span if span>0 else None,
                          median_dt_ms=gaps[len(gaps)//2]/1e6,
                          p95_dt_ms=gaps[min(len(gaps)-1, int(len(gaps)*.95))]/1e6,
                          max_dt_ms=max(gaps)/1e6,
                          non_increasing=sum(g<=0 for g in gaps))
        result['topics'][topic] = record
    text = json.dumps(result, indent=2)
    print(text)
    if args.output: args.output.write_text(text+'\n')
    node.destroy_node()
    rclpy.shutdown()
    return int(bool(errors))

if __name__ == '__main__':
    raise SystemExit(main())
