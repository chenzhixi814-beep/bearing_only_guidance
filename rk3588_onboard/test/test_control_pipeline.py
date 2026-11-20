"""Real serial loop against a PTY PX4 emulator; never opens flight hardware."""
from test_telemetry import *
import json
EXTRA.update({331:91,82:49,84:143})
parent=BASE/'../artifacts/logs'/time.strftime('pty-control-%Y%m%dT%H%M%S')
parent.mkdir(parents=True)
config=json.loads((BASE/'../../bearing_only_guidance_core/test/fixtures/resolved.json').read_text())
config['guidance']['methods']['pn']['truth']=False
config['guidance']['allow_unobserved_hold']=True
cfg=parent/'resolved.json';cfg.write_text(json.dumps(config))

def scenario(enabled):
 m,s=pty.openpty();before=termios.tcgetattr(s);name='enabled' if enabled else 'dry'
 directory=parent/name;console=(parent/(name+'.console.log')).open('wb')
 command=[str(EXE),'control',str(cfg),os.ttyname(s),'24' if enabled else '17','460800',str(directory),'--sample-verified','--odometry-hz=100']
 if enabled:command.append('--enable-control-tx')
 p=subprocess.Popen(command,stdout=console,stderr=subprocess.PIPE)
 start=time.monotonic();next_rx=start+.1;buf=b'';current=10000;restored=False;sets=0;controls=[];stale_at=None;rearm=False;resume=False;engaged=False
 try:
  while p.poll() is None:
   now=time.monotonic()
   if now>=next_rx:
    # PX4 mode is reported, never commanded by the runtime.
    custom=(6 if engaged else 3)<<16
    os.write(m,frame(0,struct.pack('<IBBBBB',custom,2,12,1|(128 if engaged else 0),3,3)))
    freeze=stale_at is not None and now-stale_at<.7
    if not freeze:
     payload=bytearray(233)
     struct.pack_into('<Q',payload,0,(time.monotonic_ns()+1000000000-10000000)//1000)
     struct.pack_into('<3f',payload,8,4,5,-3);struct.pack_into('<4f',payload,20,1,0,0,0)
     struct.pack_into('<3f',payload,36,2,0,0);payload[228:230]=bytes([1,1])
     os.write(m,frame(331,payload))
    next_rx=now+.01
   if select.select([m],[],[],.002)[0]:
    buf+=os.read(m,8192);messages,buf=packets(buf)
    for mid,payload in messages:
     assert mid in (0,76,111,82,84),mid
     assert mid!=82,'no visual input: must never send attitude/thrust'
     if mid==111:
      tc,ts=struct.unpack_from('<qq',payload)
      if tc==0:os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts,120,87)))
     elif mid==76:
      vals=struct.unpack('<7fHBBB',payload.ljust(33,b'\0'));cmd=int(vals[7]);ident=int(vals[0]);assert ident==331
      assert cmd in (510,511),'must not arm or change flight mode'
      if cmd==511:
       current=int(vals[1]);sets+=1;restored=sets>=2
      os.write(m,frame(77,struct.pack('<HBBiBB',cmd,0,0,0,1,191)))
      if cmd==510:os.write(m,frame(244,struct.pack('<iH',current,331)))
     elif mid==84:
      assert enabled
      assert struct.unpack_from('<3f',payload.ljust(53,b'\0'),4)==(4.,5.,-3.)
      controls.append(now)
      if len(controls)==20:engaged=True
      if len(controls)==70 and stale_at is None:stale_at=now
      if rearm:resume=True
   if stale_at and .3<now-stale_at<.6:
    assert not controls or now-controls[-1]>.15,'stale state still sends control'
   if stale_at and now-stale_at>1.0 and not rearm:
    engaged=False;p.send_signal(signal.SIGUSR1);rearm=True
   if resume and len(controls)>100:p.send_signal(signal.SIGTERM)
   assert now-start<35,'runtime/cleanup timeout'
  _,err=p.communicate(timeout=3);assert p.returncode==0,err
  assert termios.tcgetattr(s)==before and restored and current==10000
  rows=[json.loads(l) for l in (directory/'control.jsonl').read_text().splitlines()]
  cycles=[r for r in rows if r['type']=='control_cycle'];assert cycles
  sent=[r for r in rows if r['type']=='control_sent']
  assert all('display_reason' in r and 'estimate_forwarded' in r and 'estimator_status' in r
             and 'observation_stamp' in r and 'los_valid' in r and 'rate_valid' in r
             and 'velocity_valid' in r for r in cycles)
  stop=rows[-1];assert stop['type']=='control_stop'
  assert stop['priming_total']<=stop['sent_total']
  assert stop['sent_total']<=stop['serial_total']<=stop['encoded_total']
  if enabled:
   assert len(controls)>100 and resume
   assert any(r['ready_for_manual_offboard'] for r in sent)
   gaps=[b-a for a,b in zip(controls,controls[1:]) if b-a<.1]
   assert gaps and .01<sorted(gaps)[len(gaps)//2]<.04
   assert any(r['type']=='control_fault' and r['latched'] for r in rows)
   assert stop['encoded_total']>0 and stop['sent_total']>0
   assert stop['serial_total']>0
  else:
   assert not sent and not controls
   assert stop['encoded_total']==0 and stop['sent_total']==0
   assert stop['serial_total']==0
  snapshot=json.loads((directory/'control.resolved.json').read_text());assert snapshot['board_runtime']['enable_control_tx']==enabled
  print('PASS',name,'control frames',len(controls),flush=True)
 finally:
  if p.poll() is None:p.terminate();p.wait(timeout=5)
  console.close();os.close(m);os.close(s)
scenario(False)
scenario(True)
print('Evidence:',parent.resolve())
