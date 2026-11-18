"""Analyze probe CSV using only the standard library; sequence gaps are not RF loss."""
import csv
import hashlib
import io
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path


def fields(row):
    return dict(part.split('=', 1) for part in row['values'].split(';') if '=' in part)


def intervals(times):
    gaps = sorted(b-a for a, b in zip(times, times[1:]))
    return {'count': len(times), 'received_hz_first_to_last': (len(times)-1)*1000/(times[-1]-times[0]) if len(times)>1 and times[-1]>times[0] else None,
            'interval_ms_median': statistics.median(gaps) if gaps else None,
            'interval_ms_p95': gaps[math.ceil(.95*len(gaps))-1] if gaps else None,
            'interval_ms_max': max(gaps) if gaps else None}


def replay_raw(directory, rows):
    extras_path = directory/'crc-extra.json'
    if not extras_path.exists():
        return {'verified': False, 'reason': 'missing crc-extra.json from build manifest'}
    extras = {int(k): v for k,v in json.loads(extras_path.read_text()).items()}
    data = (directory/'rx.bin').read_bytes()
    offset = rejected = 0; decoded = []
    while offset < len(data):
        magic = data[offset]
        if magic not in (253,254):
            rejected += 1; offset += 1; continue
        head = 10 if magic == 253 else 6
        if len(data)-offset < head: break
        size = head+data[offset+1]+2
        if magic == 253 and data[offset+2]&1: size += 13
        if len(data)-offset < size: break
        f=data[offset:offset+size]
        mid=int.from_bytes(f[7:10], 'little') if head==10 else f[5]
        checksum_offset=head+f[1]
        c=65535
        for b in f[1:checksum_offset]+bytes([extras.get(mid,0)]):
            t=b^(c&255);t^=(t<<4)&255;c=((c>>8)^(t<<8)^(t<<3)^(t>>4))&65535
        if mid not in extras or c!=int.from_bytes(f[checksum_offset:checksum_offset+2], 'little'):
            rejected+=1;offset+=1;continue
        seq,sysid,compid=f[4:7] if head==10 else f[2:5]
        decoded.append((seq,sysid,compid,2 if head==10 else 1,mid));offset+=size
    expected=[tuple(int(r[k]) for k in ('seq','sysid','compid','mavlink_version','msgid')) for r in rows]
    return {'verified': decoded==expected, 'raw_crc_valid_frames':len(decoded), 'csv_frames':len(expected),
            'rejected_or_unframed_bytes':rejected, 'trailing_partial_bytes':len(data)-offset,
            'note':'CRC and ordered metadata comparison, not signature authentication'}

def profile_analysis(rows, events):
    import re
    def values(line):
        return dict(re.findall(r"([a-zA-Z_]+)=([^ ]+)",line))
    lines=events.splitlines()
    ready=next((int(values(l)['monotonic_ms']) for l in lines if l.startswith('PROFILE_READY ')),None)
    end=next((int(values(l)['at']) for l in lines if l.startswith('CLEANUP ')),None)
    managed=[{k:int(v) for k,v in values(l).items()} for l in lines if l.startswith('MANAGED ')]
    sync=[values(l) for l in lines if l.startswith('TIMESYNC ') and 'at_ms=' in l]
    accepted=[v for v in sync if v['accepted']=='1']
    result={'ready_ms':ready,'cleanup_ms':end,'managed':managed,
            'skipped_unknown_original':[v['id'] for v in managed if not v['known']],
            'timesync_responses':len(sync),'timesync_accepted':len(accepted),
            'timesync_valid_responses':sum(v['valid']=='1' for v in sync)}
    # A power-interrupted log may still contain a complete cadence window.
    # This never supplies a synthetic CLEANUP/STOP or claims restoration.
    observed_end=max((int(r['rx_monotonic_ms']) for r in rows),default=0)
    result['interrupted_before_cleanup']=end is None
    if not ready or (end or observed_end)<=ready:
        result['cadence_pass']=False;return result
    finish=min(ready+300000,end or observed_end);duration=(finish-ready)/1000
    result.update(window_start_ms=ready,window_end_ms=finish,window_duration_s=duration)
    observations={}
    for mid,minimum,p95 in ((31,90,20),(32,45,40)):
        received=[];unique=[];last=None;duplicates=regressions=0;ages=[];si=0;current=None
        for row in rows:
            if row['px4']!='1' or int(row['msgid'])!=mid:continue
            rx=int(row['rx_monotonic_ms'])
            if not ready<=rx<finish:continue
            received.append(rx)
            if not row['producer_time_ms']:
                continue
            stamp=int(row['producer_time_ms'])
            if last is None or stamp>last:unique.append(rx)
            elif stamp==last:duplicates+=1
            else:regressions+=1
            last=stamp
            while si<len(accepted) and int(accepted[si]['at_ms'])<=rx:
                current=accepted[si];si+=1
            if current and current['valid']=='1' and rx-int(current['at_ms'])<3000:
                ages.append(rx-stamp+int(current['offset_remote_minus_local_ns'])/1e6)
        data=intervals(received);data['new_sample_cadence']=intervals(unique)
        data.update(received_hz_over_window=len(received)/duration if duration else 0,
                    new_sample_hz_over_window=len(unique)/duration if duration else 0,
                    repeated_producer_timestamps=duplicates,producer_time_regressions=regressions,
                    age_with_valid_sync_count=len(ages),age_ms_p95=sorted(ages)[math.ceil(.95*len(ages))-1] if ages else None,
                    age_ms_max=max(ages) if ages else None)
        edges=[ready]+unique+[finish]
        data['max_new_sample_gap_including_edges_ms']=max(b-a for a,b in zip(edges,edges[1:]))
        data['sample_metadata_available']=bool(unique)
        data['pass']=bool(duration>=300 and data['received_hz_over_window']>=minimum and
                          data['new_sample_hz_over_window']>=minimum and
                          data['new_sample_cadence']['interval_ms_p95'] is not None and
                          data['new_sample_cadence']['interval_ms_p95']<=p95 and
                          data['max_new_sample_gap_including_edges_ms']<=100 and not regressions)
        if not data['sample_metadata_available']:
            data['pass'] = None
        observations[str(mid)]=data
    result['observations']=observations
    result['applicable']=all(v['sample_metadata_available'] for v in observations.values())
    result['cadence_pass']=all(v['pass'] for v in observations.values()) if result['applicable'] else None
    result['note']='Cadence only; time validity, reset metadata and independent restore readback remain separate requirements.'
    return result

def analyze(directory):
    directory = Path(directory)
    csv_bytes=(directory/'messages.csv').read_bytes()
    # Preserve the original files; use only the complete surviving prefix.
    prefix=csv_bytes.split(b'\0',1)[0]
    prefix=prefix[:prefix.rfind(b'\n')+1]
    rows=list(csv.DictReader(io.StringIO(prefix.decode())))
    events_bytes=(directory/'events.log').read_bytes()
    events_prefix=events_bytes.split(b'\0',1)[0]
    events=events_prefix.decode()
    log_damage={'csv_discarded_trailing_bytes':len(csv_bytes)-len(prefix),
                'events_discarded_trailing_bytes':len(events_bytes)-len(events_prefix),
                'note':'Original files unchanged. Prefix analysis cannot prove clean exit or restoration.'}
    start_line = events.splitlines()[0]
    start = int(start_line.split('monotonic_ms=')[1].split()[0])
    stop_lines = [l for l in events.splitlines() if l.startswith('STOP ')]
    stop = int(stop_lines[-1].split('monotonic_ms=')[1].split()[0]) if stop_lines else None
    sources = defaultdict(list)
    messages = defaultdict(list)
    attitude_decoded = position_decoded = 0
    bad_q = 0; norms = []; armed = 0; quaternions = []; bad_position = 0; state_counts = defaultdict(int)
    for row in rows:
        sources[f"{row['sysid']}/{row['compid']}"].append(row)
        if row['px4'] != '1':
            continue
        messages[row['msgid']].append(int(row['rx_monotonic_ms']))
        f = fields(row)
        if row['msgid'] == '0':
            armed += f.get('armed') == '1'
        if row['msgid'] == '32' and 'finite' in f:
            position_decoded += 1
            bad_position += f.get('finite') != '1'
        if row['msgid'] in ('0','245','1'):
            state_counts[row['msgid']+':'+row['values']] += 1
        if row['msgid'] == '31' and all(k in f for k in ('norm','finite','w','x','y','z')):
            attitude_decoded += 1
            norm = float(f['norm'])
            bad_q += f.get('finite') != '1' or not math.isfinite(norm) or abs(norm-1)>.02
            if math.isfinite(norm):
                norms.append(norm)
                if norm>0:
                    quaternions.append([float(f[k])/norm for k in ('w','x','y','z')])
    sequence = {}
    for source, records in sources.items():
        gaps = duplicates = backward = resets = 0
        previous_time = {}
        previous = None
        for r in records:
            seq = int(r['seq'])
            if previous is not None:
                delta = (seq-previous)%256
                if delta == 0: duplicates += 1
                elif delta < 128: gaps += delta-1
                else: backward += 1
            previous = seq
            if r['producer_time_ms']:
                mid = r['msgid']; stamp = int(r['producer_time_ms'])
                if mid in previous_time and stamp<previous_time[mid]: resets += 1
                previous_time[mid] = stamp
        sequence[source] = {'frames': len(records), 'forward_sequence_gap_units': gaps, 'duplicate_sequence': duplicates,
                            'backward_or_large_gap_events': backward, 'producer_time_regressions_restart_or_wrap_candidates': resets}
    stats = {}
    for mid, times in messages.items():
        stat = intervals(times)
        stat['last_age_at_stop_ms'] = stop-times[-1] if stop else None
        stat['startup_to_first_ms'] = times[0]-start
        stat['count_per_full_run_second'] = len(times)*1000/(stop-start) if stop and stop>start else None
        stable = [t for t in times if t>=start+20000 and (not stop or t<=start+300000)]
        stat['after_20s'] = intervals(stable)
        if mid == '0' and stop:
            stat['max_gap_with_run_edges_ms'] = max(b-a for a, b in zip([start]+times, times+[stop]))
        stats[mid] = stat
    hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in directory.iterdir() if p.is_file() and p.name not in ('analysis.json',)}
    return {'note': 'Receive cadence, not PX4 sampling or UI rate. Sequence gaps include forwarding, reordering and restarts; not physical loss. 20s window excludes passive/request warmup, not guaranteed settled.',
            'log_damage':log_damage, 'guidance_profile': profile_analysis(rows,events), 'start_monotonic_ms': start, 'stop_monotonic_ms': stop, 'duration_s_including_cleanup': (stop-start)/1000 if stop else None,
            'raw_csv_integrity': replay_raw(directory, rows), 'csv_rows': len(rows), 'sources': sequence, 'px4_messages': stats,
            'legacy_decoded_records': {'31': attitude_decoded, '32': position_decoded},
            'attitude_nonfinite_or_norm_outside_0_98_to_1_02': bad_q if attitude_decoded else None, 'norm_range': [min(norms),max(norms)] if norms else None,
            'quaternion_max_rotation_from_first_deg': max((math.degrees(2*math.acos(min(1,abs(sum(a*b for a,b in zip(quaternions[0],q)))))) for q in quaternions), default=None),
            'position_nonfinite': bad_position if position_decoded else None, 'state_counts':dict(state_counts), 'armed_px4_heartbeats': armed, 'local_position': 'received_diagnostic_only' if '32' in messages else '未收到/估计器可能未就绪',
            'restore_required': [l for l in events.splitlines() if l.startswith('RESTORE_REQUIRED')], 'complete_stop_record': bool(stop_lines), 'files_sha256': hashes}


if __name__ == '__main__':
    directory = Path(sys.argv[1])
    result = analyze(directory)
    (directory/'analysis.json').write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
    print(json.dumps(result, indent=2, ensure_ascii=False))
