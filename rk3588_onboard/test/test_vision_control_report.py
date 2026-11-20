"""Stable vision-control session; the enabled offline report must pass."""
from test_telemetry import *
import importlib.util
import json
import socket

EXTRA.update({331:91,82:49,84:143})
parent=BASE/'../artifacts/logs'/time.strftime('vision-report-%Y%m%dT%H%M%S');parent.mkdir(parents=True)
cfg=json.loads((BASE/'../../bearing_only_guidance_core/test/fixtures/resolved.json').read_text())
cfg['guidance']['methods']['pn']['truth']=False;cfg['guidance']['allow_unobserved_hold']=False
config=parent/'resolved.json';config.write_text(json.dumps(cfg))
sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.bind(('127.0.0.1',0));port=sock.getsockname()[1];sock.close()
vision=json.loads((BASE/'../config/vision_hezi_v1.json').read_text());vision['port']=port
vc=parent/'vision.json';vc.write_text(json.dumps(vision));sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
m,s=pty.openpty();before=termios.tcgetattr(s);console=(parent/'console.log').open('wb')
session=parent/'session'
p=subprocess.Popen([str(EXE),'control',str(config),os.ttyname(s),'27','460800',str(session),
                    '--sample-verified','--odometry-hz=100','--enable-control-tx',
                    '--vision-config',str(vc)],stdout=console,stderr=subprocess.PIPE)
start=time.monotonic();next_rx=start+.1;buf=b'';frame_id=0;current=10000;sets=0;primed=None;engaged=False
try:
 while p.poll() is None:
  now=time.monotonic()
  if now>=next_rx:
   os.write(m,frame(0,struct.pack('<IBBBBB',(6 if engaged else 3)<<16,2,12,1|(128 if engaged else 0),3,3)))
   payload=bytearray(233);struct.pack_into('<Q',payload,0,(time.monotonic_ns()+1000000000-5000000)//1000)
   struct.pack_into('<3f',payload,8,0,0,-3);struct.pack_into('<4f',payload,20,1,0,0,0);struct.pack_into('<3f',payload,36,5,0,0);payload[228:230]=bytes([1,1])
   os.write(m,frame(331,payload));next_rx=now+.01
   # Leave time for the serial clock to converge and build odometry history.
   # Use a capture time bracketed by earlier samples even if PTY and UDP are
   # serviced in different iterations.
   if now-start>=17:
    frame_id+=1;capture=time.monotonic_ns()-45000000
    b=bytearray(struct.pack('<2sBBBBhhIQQBB',b'\xee\x16',4,0,1,0,100,100,frame_id,capture,capture+1000000,11,0));b[31]=sum(b[:31])&255
    sock.sendto(b,('127.0.0.1',port))
  if select.select([m],[],[],.002)[0]:
   buf+=os.read(m,8192);messages,buf=packets(buf)
   for mid,payload in messages:
    assert mid in (0,76,111,82,84),mid
    if mid==111:
     tc,ts=struct.unpack_from('<qq',payload)
     if tc==0:os.write(m,frame(111,struct.pack('<qqBB',time.monotonic_ns()+1000000000,ts,1,191)))
    elif mid==76:
     v=struct.unpack('<7fHBBB',payload.ljust(33,b'\0'));cmd=int(v[7]);assert int(v[0])==331 and cmd in (510,511)
     if cmd==511:current=int(v[1]);sets+=1
     os.write(m,frame(77,struct.pack('<HBBiBB',cmd,0,0,0,1,191)))
     if cmd==510:os.write(m,frame(244,struct.pack('<iH',current,331)))
    elif mid==82 and primed is None:
     primed=now
  if primed and not engaged and now-primed>1.2:engaged=True
  assert now-start<40
 _,err=p.communicate(timeout=5);assert p.returncode==0,err
 (parent/'session.exit').write_text(f'{p.returncode}\n')
 assert sets>=2 and current==10000 and termios.tcgetattr(s)==before
 rows=[json.loads(l) for l in (session/'control.jsonl').read_text().splitlines()]
 stop=rows[-1];assert stop.get('type')=='control_stop' and stop.get('log_dropped')==0
 assert any(r.get('type')=='control_ready' for r in rows)
 assert any(r.get('type')=='control_write' and r.get('result')=='complete' for r in rows)
 spec=importlib.util.spec_from_file_location('control_report',BASE/'../tools/report_control.py')
 module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
 text=module.report(session,scope='enabled')
 assert '**本报告结论：启用发送本地证据检查通过**' in text,text
 print('PASS stable vision report; evidence',parent.resolve())
finally:
 if p.poll() is None:p.terminate();p.wait(timeout=5)
 sock.close();console.close();os.close(m);os.close(s)
