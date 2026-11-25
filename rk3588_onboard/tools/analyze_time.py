"""Analyze preserved ns receive stamps; no camera or absolute-clock truth implied."""
import json, math, statistics, sys, re
from collections import Counter
from pathlib import Path

def quantiles(xs):
    xs=sorted(xs)
    return {'count':len(xs),'median':statistics.median(xs) if xs else None,
            'p95':xs[math.ceil(.95*len(xs))-1] if xs else None,'max':max(xs) if xs else None,
            'min':min(xs) if xs else None}

def invalid_sync_segments(odometry, window_end):
    segments = []
    start = None
    for row in odometry:
        if row['sync_valid']:
            if start is not None:
                segments.append((start, row['received_ns']))
                start = None
        elif start is None:
            start = row['received_ns']
    if start is not None:
        segments.append((start, window_end))
    return segments

def analyze(path):
    lines=(path/'timing.jsonl').read_text().splitlines()
    records=[json.loads(l) for l in lines]
    odom=[r for r in records if r['type']=='odometry']
    sync=[r for r in records if r['type']=='sync']
    accepted=[r for r in sync if r['accepted']]
    intervals=[(b['received_ns']-a['received_ns'])/1e6 for a,b in zip(odom,odom[1:])]
    span=(odom[-1]['received_ns']-odom[0]['received_ns'])/1e9 if len(odom)>1 else 0
    regressions=sum(b['sample_us_px4']<a['sample_us_px4'] for a,b in zip(odom,odom[1:]))
    repeats=sum(b['sample_us_px4']==a['sample_us_px4'] for a,b in zip(odom,odom[1:]))
    candidates=[r for r in odom if r.get('mapped_candidate_ns') is not None]
    ages=[(r['received_ns']-r['mapped_candidate_ns'])/1e6 for r in candidates]
    events=(path/'events.log').read_text()
    begin=re.search(r'START monotonic_ms=(\d+)',events)
    finish=re.search(r'STOP monotonic_ms=(\d+)',events)
    steady={}
    if begin and finish:
        window_begin=int(begin[1])*1000000+20000000000;window_end=int(finish[1])*1000000
        selected=[r for r in odom if window_begin<=r['received_ns']<=window_end]
        if selected and window_end > window_begin:
            times=[window_begin]+[r['received_ns'] for r in selected]+[window_end]
            unique=sum(b['sample_us_px4']>a['sample_us_px4'] for a,b in zip(selected,selected[1:]))
            duration=(window_end-window_begin)/1e9
            invalid_segments = invalid_sync_segments(selected, window_end)
            passed = [r for r in selected if r['reason'] == 'ready' and r.get('sample_ns') is not None]
            steady={'window_start_s':20,'duration_s':duration,'records':len(selected),
                    'received_hz':len(selected)/duration,'new_samples_hz':unique/duration,
                    'max_interval_including_boundaries_ms':max(b-a for a,b in zip(times,times[1:]))/1e6,
                    'sync_valid_fraction':sum(r['sync_valid'] for r in selected)/len(selected),
                    'odometry_passed':len(passed),
                    'sample_age_ms':quantiles([(r['received_ns']-r['sample_ns'])/1e6 for r in passed]),
                    'sync_invalid_segments_ns':invalid_segments}
    return {'steady_after_20s':steady,'odometry_records':len(odom),'receive_span_s':span,
            'receive_hz':(len(odom)-1)/span if span else None,'interval_ms':quantiles(intervals),
            'sample_repeats':repeats,'sample_regressions':regressions,
            'odometry_reset_changes':sum(a['reset_counter']!=b['reset_counter'] for a,b in zip(odom,odom[1:])),
            'sample_time_source': 'ODOMETRY.time_usec' if 'sample_time_source=ODOMETRY.time_usec' in events else None,
            'sample_time_semantics_verified': (None if 'sample_time_source=ODOMETRY.time_usec' in events
                                              else 'sample_verified=1' in events),
            'sync_responses':len(sync),'sync_accepted':len(accepted),'sync_valid_responses':sum(r['sync_valid'] for r in sync),
            'accepted_rtt_ms':quantiles([r['rtt_ns']/1e6 for r in accepted]),
            'offset_remote_minus_local_ns':quantiles([r['offset_ns'] for r in accepted]),
            'sync_valid_odometry':sum(r['sync_valid'] for r in odom),
            'sync_valid_odometry_fraction':sum(r['sync_valid'] for r in odom)/len(odom) if odom else None,
            'diagnostic_candidate_age_ms':quantiles(ages),'reasons':dict(Counter(r['reason'] for r in odom)),
            'epochs':sorted(set(r['epoch'] for r in records)),
            'restore_required':'RESTORE_REQUIRED' in events,'has_stop':'STOP monotonic_ms=' in events,
            'absolute_sync_accuracy_verified':False,'flight_control_verified':False}

if __name__=='__main__':
    print(json.dumps(analyze(Path(sys.argv[1])),indent=2))
