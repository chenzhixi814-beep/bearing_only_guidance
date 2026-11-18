"""Independent PTY end-to-end: dynamic sync, ODOMETRY mapping and restore readback."""
from test_telemetry import *
import json,sys
EXTRA[331]=91
parent=BASE/'../artifacts/logs'/time.strftime('pty-time-%Y%m%dT%H%M%S')
parent.mkdir(parents=True)

def run(name,late_ack=False,hz=20,live=False,strict=False):
 m,s=pty.openpty();before=termios.tcgetattr(s);directory=parent/name
 console=open(parent/(name+".console.log"),"wb")
 p=subprocess.Popen([str(EXE)]+(["run"] if live else ["mavlink","time-telemetry"])+[os.ttyname(s),'23','57600',str(directory),'--sample-verified']+(['--odometry-hz=100'] if hz==100 else [])+(['--strict-timesync-address'] if strict else []),stdout=console,stderr=subprocess.PIPE)
 start=time.monotonic();next_rx=start+.1;buf=b'';current=100000;initial=True;gets=0;restore_seen=False
 try:
  while p.poll() is None:
   now=time.monotonic()
   if now>=next_rx:
    os.write(m,heartbeat())
    payload=bytearray(233);struct.pack_into('<Q',payload,0,(time.monotonic_ns()+1000000000-10000000)//1000)
    struct.pack_into('<4f',payload,20,1,0,0,0);struct.pack_into('<3f',payload,36,2,0,0);payload[228:230]=bytes([1,1])
    os.write(m,frame(331,payload));next_rx=now+1/hz
   if select.select([m],[],[],.005)[0]:
    buf+=os.read(m,4096);messages,buf=packets(buf)
    for mid,payload in messages:
     assert mid in (0,76,111)
     if mid==111:
      tc,ts=struct.unpack_from('<qq',payload)
      if tc==0:
       os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts,1,191),sys=2))
       os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts-1,42,99)))
       os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts,42,99)))
       os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts,1,191)))
     if mid!=76:continue
     vals=struct.unpack('<7fHBBB',payload.ljust(33,b'\0'));cmd=int(vals[7]);ident=int(vals[0]);interval=int(vals[1]);assert ident==331
     if cmd==510:
      gets+=1;os.write(m,frame(77,struct.pack('<HBBiBB',cmd,0,0,0,1,191)));os.write(m,frame(244,struct.pack('<iH',current,331)))
     else:
      assert cmd==511
      if initial:
       initial=False;assert interval==1000000//hz;current=interval
       if late_ack:p.send_signal(signal.SIGTERM);continue
      else:
       restore_seen=True
       if not late_ack:current=interval
      # In late_ack case this is the delayed initial ACK; restoration was NOT applied.
      os.write(m,frame(77,struct.pack('<HBBiBB',cmd,0,0,0,1,191)))
   assert now-start<38
  _,err=p.communicate();assert p.returncode==(1 if late_ack else 0),err
  assert restore_seen and gets>=2
  assert termios.tcgetattr(s)==before
  events=(directory/'events.log').read_text();assert ('RESTORE_REQUIRED' in events)==late_ack
  rows=[json.loads(l) for l in (directory/'timing.jsonl').read_text().splitlines()]
  if not late_ack:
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
   console.flush()
   diagnostics=[json.loads(l) for l in (parent/(name+".console.log")).read_text().splitlines() if l.startswith('{')]
   assert diagnostics and all(not r['core_input_ready'] and r['physical_control_tx']==0 for r in diagnostics)
   assert any(r['reason']!='sync_invalid' for r in diagnostics)
   # Replay the same frozen records through the offline entry and compare each query.
   events=[];index=0
   for diagnostic in diagnostics:
    while index<len(rows) and rows[index]['received_ns']<=diagnostic['now_ns']:
     events.append(rows[index]);index+=1
    events.append({'type':'observation','sample_ns':diagnostic['observation_ns'],'now_ns':diagnostic['now_ns']})
   replay=subprocess.run([str(EXE),'time-inspect','-'],input=''.join(json.dumps(r)+'\n' for r in events),capture_output=True,text=True,check=True)
   matches=[json.loads(l) for l in replay.stdout.splitlines() if json.loads(l)['type']=='match']
   assert len(matches)==len(diagnostics)
   for online,offline in zip(diagnostics,matches):
    assert {k:online[k] for k in offline if k!='type'}=={k:v for k,v in offline.items() if k!='type'}
  print('PASS',name,flush=True)
 finally:
  if p.poll() is None:p.kill();p.wait()
  console.close()
  os.close(m);os.close(s)
if '--live' in sys.argv:run('internal-live',live=True)
elif '--100' in sys.argv:run('continuous-100hz',hz=100)
else:
 run('continuous',strict=True)
 run('late-ack-requires-readback')
print('Evidence:',parent.resolve())
