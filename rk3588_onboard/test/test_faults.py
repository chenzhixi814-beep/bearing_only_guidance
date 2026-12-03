"""Timeout/recovery and restoration failure under simulated serial disconnect."""
from test_telemetry import *

parent = BASE / '../artifacts/logs' / time.strftime('pty-faults-%Y%m%dT%H%M%S')
parent.mkdir(parents=True)
m, s = pty.openpty()
p = subprocess.Popen([str(EXE), "mavlink", os.ttyname(s), '9', '57600', str(parent/'timeout')], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
time.sleep(.2)
os.write(m, heartbeat())
time.sleep(4)
os.write(m, heartbeat())
time.sleep(.7)
os.write(m, heartbeat())
out, err = p.communicate(timeout=10)
assert p.returncode == 1, (out, err)
assert 'reason=heartbeat_stale' in out and out.rfind('reason=odometry_missing') > out.find('reason=heartbeat_stale')
buf = os.read(m, 4096)
parsed, remaining = packets(buf)
assert not remaining and all(mid in (0,111) for mid, _ in parsed)
os.close(m); os.close(s)
print('PASS heartbeat timeout marked stale, recovery in same process, no business requests', flush=True)

m, s = pty.openpty()
directory = parent/'disconnect'
p = subprocess.Popen([str(EXE), "mavlink", os.ttyname(s), '30', '57600', str(directory)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
began = time.monotonic(); next_hb = began+.2; buf=b''; applied=False
while time.monotonic()-began < 12:
    now=time.monotonic()
    if now>=next_hb:
        os.write(m, heartbeat()); next_hb=now+.5
    if select.select([m], [], [], .02)[0]:
        buf+=os.read(m,4096); parsed,buf=packets(buf)
        for mid,payload in parsed:
            if mid != 76: continue
            vals=struct.unpack('<7fHBBB', payload.ljust(33,b'\0'))
            cmd=int(vals[7]); msgid=int(vals[0])
            if cmd==510 and msgid==331:
                os.write(m,frame(244,struct.pack('<iH',500000,331)))
                os.write(m,frame(77,struct.pack('<HBBiBB',510,0,0,0,1,191)))
            if cmd==511:
                assert msgid==331
                applied=True
                os.write(m,frame(77,struct.pack('<HBBiBB',511,0,0,0,1,191)))
assert applied
os.close(m)
out,err=p.communicate(timeout=4)
assert p.returncode==1 and 'RESTORE_REQUIRED id=331 original_interval_us=500000' in err, (out,err)
assert 'RESTORE_REQUIRED' in (directory/'events.log').read_text()
os.close(s)
print('PASS disconnect reports un-restored interval, exits with error', flush=True)
print('Evidence:',parent.resolve())

# A full log filesystem must produce failure, rather than continued fresh output.
import resource

def file_limit():
    signal.signal(signal.SIGXFSZ, signal.SIG_IGN)
    resource.setrlimit(resource.RLIMIT_FSIZE, (1600, 1600))

m,s=pty.openpty()
p=subprocess.Popen([str(EXE), "mavlink",os.ttyname(s),'20','57600',str(parent/'log-full')],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,preexec_fn=file_limit)
time.sleep(.2)
for _ in range(30):
    if p.poll() is not None: break
    os.write(m,heartbeat());time.sleep(.02)
out,err=p.communicate(timeout=4)
assert p.returncode==1 and 'LOG_WRITE_FAILED' in err,(out,err)
os.close(m);os.close(s)
print('PASS log write failure stops collection',flush=True)
