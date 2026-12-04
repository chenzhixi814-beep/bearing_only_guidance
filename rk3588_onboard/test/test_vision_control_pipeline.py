"""UDP v1 -> shared LOS/guidance -> MAVLink PTY, with loss and stale observation."""
from test_telemetry import *
import json,math,re,socket
EXTRA.update({331:91,82:49,83:22,84:143})
parent=BASE/'../artifacts/logs'/time.strftime('vision-control-%Y%m%dT%H%M%S');parent.mkdir(parents=True)
cfg=json.loads((BASE/'../../bearing_only_guidance_core/test/fixtures/resolved.json').read_text())
cfg['guidance']['methods']['pn']['truth']=False;cfg['guidance']['allow_unobserved_hold']=False
cfg['guidance']['target_loss_hold_timeout_s']=.2
config=parent/'resolved.json';config.write_text(json.dumps(cfg))
sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.bind(('127.0.0.1',0));port=sock.getsockname()[1];sock.close()
vision=json.loads((BASE/'../config/flight-vision.json').read_text());vision.update(port=port,allow_approximate_time=False)
vc=parent/'vision.json';vc.write_text(json.dumps(vision));sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
m,s=pty.openpty();before=termios.tcgetattr(s);console=(parent/'console.log').open('wb')
p=subprocess.Popen([str(EXE),'control',str(config),os.ttyname(s),'25','460800',str(parent/'session'),'--odometry-hz=100','--enable-control-tx','--vision-config',str(vc)],stdout=console,stderr=subprocess.PIPE)
start=time.monotonic();next_rx=start+.1;buf=b'';frame_id=0;current=10000;sets=0;primed=None;engaged=False;tracking=None;lost=None;held=None;stop_visual=None;restarted=None;reprimed=None;resumed=None;attitudes=positions=0
try:
 while p.poll() is None:
  now=time.monotonic()
  if now>=next_rx:
   os.write(m,frame(0,struct.pack('<IBBBBB',(6 if engaged else 3)<<16,2,12,1|(128 if engaged else 0),3,3)))
   payload=bytearray(233);struct.pack_into('<Q',payload,0,(time.monotonic_ns()+1000000000-5000000)//1000)
   struct.pack_into('<3f',payload,8,0,0,-3);struct.pack_into('<4f',payload,20,1,0,0,0);struct.pack_into('<3f',payload,36,5,0,0);payload[228:230]=bytes([1,1])
   os.write(m,frame(331,payload));next_rx=now+.01
   feedback = struct.pack('<I8fB', 0, 1, 0, 0, 0, 0, 0, 0, .42, 0)
   os.write(m, frame(83, feedback))
   os.write(m, frame(83, feedback[:-1] + bytes([64]), sys=2))
   if stop_visual is None or restarted is not None:
    frame_id+=1;capture=time.monotonic_ns()-15000000
    # Vertical installation with target near the optical axis: finite LOS.
    flags=(10 if lost and restarted is None else 11) | (4 if frame_id % 2 else 0)
    b=bytearray(struct.pack('<2sBBBBhhIQQBB',b'\xee\x16',4,0,1,0,100,100,frame_id,capture,capture+1000000,flags,0));b[31]=sum(b[:31])&255
    sock.sendto(b,('127.0.0.1',port))
  if select.select([m],[],[],.002)[0]:
   buf+=os.read(m,8192);messages,buf=packets(buf)
   for mid,payload in messages:
    assert mid in (0,76,111,82,84),mid
    if mid==111:
     tc,ts=struct.unpack_from('<qq',payload)
     if tc==0:os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts,1,191)))
    elif mid==76:
     v=struct.unpack('<7fHBBB',payload.ljust(33,b'\0'));cmd=int(v[7])
     if cmd==176:
      assert lost is not None and v[0:3]==(1.,3.,0.)
      assert engaged
      held=now
      engaged=False
      os.write(m,frame(77,struct.pack('<HBBiBB',cmd,0,0,0,1,191)))
      continue
     assert int(v[0])==331 and cmd in (510,511)
     if cmd==511:current=int(v[1]);sets+=1
     os.write(m,frame(77,struct.pack('<HBBiBB',cmd,0,0,0,1,191)))
     if cmd==510:os.write(m,frame(244,struct.pack('<iH',current,331)))
    elif mid==82:
     attitudes+=1
     if primed is None:primed=now
     if engaged and tracking is None:tracking=now
     if restarted is not None and not engaged and reprimed is None:reprimed=now
     if restarted is not None and engaged and resumed is None:resumed=now
    elif mid==84:
     positions+=1
     assert held is None or resumed is not None, "unexpected position setpoint after handoff"
  if primed and not engaged and lost is None and now-primed>1.2:engaged=True
  if reprimed and not engaged and now-reprimed>1.2:engaged=True
  if tracking and lost is None and now-tracking>.5:lost=now
  if held and stop_visual is None and now-held>.3:stop_visual=now
  if stop_visual and restarted is None and now-stop_visual>.5:
   frame_id=0;restarted=now
  if resumed is not None and now-resumed>.3:p.send_signal(signal.SIGTERM)
  assert now-start<35
 _,err=p.communicate(timeout=3);assert p.returncode==0,err
 (parent/'session.exit').write_text(f'{p.returncode}\n')
 assert sets>=2 and current==10000 and termios.tcgetattr(s)==before
 rows=[json.loads(l) for l in (parent/'session/control.jsonl').read_text().splitlines()]
 assert attitudes>10 and positions>0 and tracking and held and resumed
 assert {r['capture_approximate'] for r in rows
         if r.get('type')=='vision_frame' and r.get('reason')=='accepted' and r.get('forwarded')}=={False,True}
 resolved=json.loads((parent/'session/control.resolved.json').read_text())
 assert 'allow_approximate_time' not in resolved['board_runtime']['vision']
 assert any(r.get('type')=='vision_frame' and r.get('reason')=='target_lost' for r in rows)
 assert any(r.get('type')=='control_sent' and r.get('priming_only') for r in rows)
 assert any(r.get('type')=='control_cycle' and r.get('state')=='tracking' for r in rows)
 assert any(r.get('type')=='control_offboard_exit' and r['reason']=='vendor_target_lost' for r in rows)
 assert any(r.get('type')=='control_offboard_exit_confirmed' and r['px4_main_mode']==3 for r in rows)
 assert any(r.get('type')=='control_offboard_reentered' for r in rows)
 assert not any(r.get('type')=='control_fault' and r.get('latched') and
                r.get('reason')!='runtime stopping' for r in rows)
 matches=[r for r in rows if r.get('type')=='observation_match']
 assert matches and all(r.get('phase')=='udp_receive' and isinstance(r.get('target_valid'),bool) for r in matches)
 assert any(r['target_valid'] for r in matches) and any(not r['target_valid'] for r in matches)
 assert any(r.get('type')=='control_cycle' and r.get('estimate_forwarded') and
            r.get('estimator_status')==0 and r.get('los_valid') and r.get('observation_stamp') for r in rows)
 assert any(r.get('type')=='control_cycle' and r.get('estimator_status')==1 for r in rows)
 assert any(r.get('type')=='control_write' and r.get('msgid')==82 and
            isinstance(r.get('attitude'),list) and len(r['attitude'])==4 and
            isinstance(r.get('thrust'),(int,float)) for r in rows)
 assert any(r.get('type')=='control_write' and r.get('msgid')==84 and
            r.get('coordinate_frame')==1 and 'yaw' in r for r in rows)
 writes = {r['tx_id']: r for r in rows
           if r.get('type') == 'control_write' and r['result'] == 'complete'}
 output = (parent/'console.log').read_text()
 assert 'los_x_deg=1.00 los_y_deg=1.00 alpha_deg=1.00 beta_deg=-1.00' in output
 assert 'target_valid=1 observation=matched' in output
 samples = re.findall(r'^  OFFBOARD  frame=attitude msgid=82 tx_id=(\d+) age_ms=\S+\n'
                      r' {12}desired_rpy_deg=\[([^]]+)\] desired_thrust=(\S+)\n'
                      r' {12}current_rpy_deg=\[([^]]+)\] px4_thrust_sp=(\S+)$',
                      output, re.MULTILINE)
 assert samples
 for tx_id, angles, thrust, current_angles, feedback in samples:
     row = writes[int(tx_id)]
     assert row['msgid'] == 82
     payload = bytes.fromhex(row['payload_hex']).ljust(39, b'\0')
     q = struct.unpack_from('<4f', payload, 4)
     norm = math.sqrt(sum(value * value for value in q))
     w, x, y, z = (value / norm for value in q)
     expected = (
         math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
         math.asin(max(-1, min(1, 2*(w*y-z*x)))),
         math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)),
     )
     assert all(abs(a-math.degrees(b)) <= .0051 for a,b in zip(map(float, angles.split(',')), expected))
     assert abs(float(thrust)-struct.unpack_from('<f', payload, 32)[0]) <= .00051
     assert list(map(float, current_angles.split(','))) == [0, 0, 0]
     assert float(feedback) == .42
 stop=rows[-1];assert stop.get('type')=='control_stop'
 assert stop.get('encoded_total',0)>0 and stop.get('sent_total',0)>0
 assert stop.get('sent_total',0)<=stop.get('serial_total',0)<=stop.get('encoded_total',0)
 print('PASS UDP to MAVLink: priming, manual engagement, tracking, loss-to-hold, observation timeout, interval restore; evidence',parent.resolve())
finally:
 if p.poll() is None:p.terminate();p.wait(timeout=5)
 sock.close();console.close();os.close(m);os.close(s)
