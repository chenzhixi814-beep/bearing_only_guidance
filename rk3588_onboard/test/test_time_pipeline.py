"""Independent PTY end-to-end: dynamic sync, ODOMETRY mapping and restore readback."""
from test_telemetry import *
import json,sys
EXTRA[331]=91
parent=BASE/'../artifacts/logs'/(time.strftime('pty-time-%Y%m%dT%H%M%S') + f'-{os.getpid()}')
parent.mkdir(parents=True)

def run(name,late_ack=False,hz=20,live=False,strict=False,fault=None,already_target=False,no_logs=False):
 m,s=pty.openpty();before=termios.tcgetattr(s);directory=parent/name
 console=open(parent/(name+".console.log"),"wb")
 p=subprocess.Popen([str(EXE)]+["mavlink"]+[os.ttyname(s),'23','57600']+([] if no_logs else [str(directory)])+['--sample-verified']+(['--odometry-hz=100'] if hz==100 else [])+(['--strict-timesync-address'] if strict else []),stdout=console,stderr=subprocess.PIPE,cwd=parent)
 start=time.monotonic();next_rx=start+.1;buf=b'';current=1000000//hz if already_target else 100000;initial=True;gets=0;restore_seen=False
 checked_live=False;interrupted=False
 try:
  while p.poll() is None:
   now=time.monotonic()
   elapsed=now-start
   if live and elapsed>17 and not checked_live:
    text=(parent/(name+".console.log")).read_text()
    if 'MAVLINK status=OK ' in text:
     assert p.poll() is None
     checked_live=True
     if fault=='interrupt':
      p.send_signal(signal.SIGINT);interrupted=True
     if fault=='disconnect':
      os.close(m);m=None
   if m is None:
    assert elapsed<38
    time.sleep(.01)
    continue
   if now>=next_rx:
    os.write(m,heartbeat())
    payload=bytearray(233);struct.pack_into('<Q',payload,0,(time.monotonic_ns()+1000000000-10000000)//1000)
    struct.pack_into('<4f',payload,20,1,0,0,0);struct.pack_into('<3f',payload,36,2,0,0);payload[228:230]=bytes([1,1])
    if fault=='invalid_odometry' and elapsed>18:
     payload[228]=0
    if fault!='odometry_stale' or elapsed<18:
     os.write(m,frame(331,payload))
    next_rx=now+1/hz
   if select.select([m],[],[],.005)[0]:
    buf+=os.read(m,4096);messages,buf=packets(buf)
    for mid,payload in messages:
     assert mid in (0,76,111)
     if mid==111:
      tc,ts=struct.unpack_from('<qq',payload)
      if tc==0 and (fault!='timesync_invalid' or elapsed<18):
       os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts,1,191),sys=2))
       os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts-1,42,99)))
       os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts,42,99)))
       os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts,1,191)))
     if mid!=76:continue
     vals=struct.unpack('<7fHBBB',payload.ljust(33,b'\0'));cmd=int(vals[7]);ident=int(vals[0]);interval=int(vals[1]);assert ident==331
     if cmd==510:
      gets+=1;os.write(m,frame(77,struct.pack('<HBBiBB',cmd,0,0,0,1,191)));os.write(m,frame(244,struct.pack('<iH',current,331)))
     else:
      assert cmd==511 and not already_target
      if initial:
       initial=False;assert interval==1000000//hz;current=interval
       if late_ack:p.send_signal(signal.SIGTERM);continue
      else:
       restore_seen=True
       if not late_ack:current=interval
      # In late_ack case this is the delayed initial ACK; restoration was NOT applied.
      os.write(m,frame(77,struct.pack('<HBBiBB',cmd,0,0,0,1,191)))
   assert now-start<38
  _,err=p.communicate();assert p.returncode==(1 if late_ack or fault else 0),err
  if m is not None:
   if already_target:
    assert not restore_seen and gets==1
   else:
    assert restore_seen and gets>=2
   assert termios.tcgetattr(s)==before
  if no_logs:
   assert sorted(p.name for p in parent.iterdir()) == [name+".console.log"]
  else:
   events=(directory/'events.log').read_text();assert ('RESTORE_REQUIRED' in events)==(late_ack or fault=='disconnect')
   rows=[json.loads(l) for l in (directory/'timing.jsonl').read_text().splitlines()]
  if not no_logs and not late_ack and fault is None:
   lines=events.splitlines()
   addressed=[lines[i+1] for i,l in enumerate(lines[:-1]) if l.startswith('TIMESYNC_ADDRESS ')]
   assert addressed
   assert any('accepted=0' in l for l in addressed), 'wrong request must remain rejected'
   assert any('accepted=1' in l for l in addressed)==(not strict), 'address policy mismatch'
   ready=[r for r in rows if r.get('reason')=='ready'];assert len(ready)>40,len(ready)
   assert all(0<=r['received_ns']-r['sample_ns']<100000000 for r in ready)
   assert abs(ready[-1]['offset_ns']-1000000000)<3000000
   # Time mapping roundtrip must exactly preserve the frozen per-sample offset.
   assert all(r['sample_ns']==r['sample_us_px4']*1000-r['offset_ns'] for r in ready)
  if live:
   text=(parent/(name+".console.log")).read_text()
   assert 'MAVLINK status=WARMUP ' in text and 'MAVLINK status=RESTORING ' in text
   if no_logs:
    assert 'session=none' in text and 'target_hz=100' in text
   if not late_ack:
    assert checked_live, text
   final=text[text.index('MAVLINK_RESULT '):]
   assert all(f'  {label}' in text for label in ('LINK', 'TIMESYNC', 'ODOMETRY', 'INTERVAL', 'SERIAL'))
   if late_ack or fault=='disconnect':
    assert 'status=FAIL reason=interval_restore_unconfirmed' in final and 'restore=FAILED' in final
   elif already_target:
    assert 'status=PASS reason=none' in final and 'restore=NOT_NEEDED interval=ALREADY_TARGET' in final
    assert 'INTERVAL_UNCHANGED id=331 ' in events
   elif fault=='interrupt':
    assert interrupted and 'status=INCOMPLETE reason=interrupted' in final and 'restore=CONFIRMED' in final
   elif fault:
    reason='unsupported_frame' if fault=='invalid_odometry' else fault
    assert f'status=FAIL reason={reason}' in final and 'restore=CONFIRMED' in final
   else:
    assert 'status=PASS reason=none' in final and 'restore=CONFIRMED' in final
    assert 'odom_valid_hz=' in text and 'tx_written=' in final
  print('PASS',name,flush=True)
 finally:
  if p.poll() is None:p.kill();p.wait()
  console.close()
  if m is not None:
   os.close(m)
  os.close(s)
if '--live' in sys.argv:run('internal-live',live=True)
elif '--no-logs' in sys.argv:run('no-logs',live=True,no_logs=True,hz=100)
elif '--already-target' in sys.argv:run('already-target',live=True,already_target=True)
elif '--health-fault' in sys.argv:
 fault=sys.argv[-1]
 run(fault,live=True,fault=None if fault=='restore' else fault,late_ack=fault=='restore')
elif '--100' in sys.argv:run('continuous-100hz',hz=100)
else:
 run('continuous',strict=True)
 run('late-ack-requires-readback')
print('Evidence:',parent.resolve())
