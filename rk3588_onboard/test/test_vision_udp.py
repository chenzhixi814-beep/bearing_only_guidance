"""Loopback UDP diagnostic, no hezi or flight hardware required."""
import json,os,signal,socket,struct,subprocess,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
EXE=ROOT/'artifacts/build/runtime/onboard_runtime'
OUT=ROOT/'artifacts/logs'/time.strftime('vision-udp-%Y%m%dT%H%M%S');OUT.mkdir(parents=True)
# Allocate a currently free local port; the receiver itself still binds exclusively.
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);s.bind(('127.0.0.1',0));port=s.getsockname()[1];s.close()
cfg=OUT/'vision.json';cfg.write_text(json.dumps({'port':port,'mapping_verified':True,'units':'deg','alpha_source':'y','beta_source':'x','alpha_sign':1,'beta_sign':-1}))
sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
def packet(i,flags=11,version=1,age=5000000):
 t=time.monotonic_ns()-age
 b=bytearray(struct.pack('<2sBBBBhhIQQBB',b'\xee\x16',4,0,version,0,123,-456,i,t,t+1000000,flags,0))
 b[31]=sum(b[:31])&255;return b
with (OUT/'console.log').open('w') as console:
 p=subprocess.Popen([str(EXE),'vision','5',str(OUT/'session'),'--vision-config',str(cfg)],stdout=console,stderr=subprocess.PIPE)
 try:
  deadline=time.monotonic()+3
  while 'Listening exclusively' not in (OUT/'console.log').read_text():
   assert p.poll() is None;assert time.monotonic()<deadline;time.sleep(.01)
  # A second receiver must fail rather than share or steal packets.
  other=subprocess.run([str(EXE),'vision','1',str(OUT/'conflict'),'--vision-config',str(cfg)],capture_output=True,text=True)
  assert other.returncode!=0 and 'exclusive bind' in other.stderr
  def send(b):sock.sendto(b,('127.0.0.1',port));time.sleep(.025)
  b=packet(1);send(b);send(b)
  send(packet(2,flags=10));send(packet(3,flags=15));send(packet(4,version=0));time.sleep(.2);send(packet(5,age=150000000))
  bad=packet(6);bad[-1]^=1;send(bad);send(b'bad');send(bytes(4096))
  send(packet(7,age=-100000000));send(packet(8,flags=9));send(packet(9))
  time.sleep(1.1);p.send_signal(signal.SIGINT);_,err=p.communicate(timeout=3);assert p.returncode==0,err
 finally:
  if p.poll() is None:p.terminate();p.wait(timeout=3)
sock.close()
rows=[json.loads(l) for l in (OUT/'session/vision.jsonl').read_text().splitlines()]
frames=[r for r in rows if r['type']=='vision_frame'];reasons={r['reason'] for r in frames}
assert {'accepted','duplicate','target_lost','legacy_version','capture_expired','bad_checksum','bad_length','future_capture','capture_time_invalid'}<=reasons,reasons
assert [(r['frame_id'],r['capture_approximate']) for r in frames if r['reason']=='accepted']==[(1,False),(3,True),(9,False)]
assert 'allow_approximate_time' not in json.loads((OUT/'session/vision.resolved.json').read_text())
assert len(frames)==12 and all(not r['forwarded'] for r in frames)
assert any(r.get('raw_truncated') for r in frames)
assert rows[-1]['type']=='vision_stop'
assert any(r['type']=='vision_summary' and r['datagrams']==12 for r in rows)
print('PASS real UDP, exact layout, timestamps, duplicate/loss, malformed/truncated packets, exclusive bind, clean shutdown; evidence',OUT)
