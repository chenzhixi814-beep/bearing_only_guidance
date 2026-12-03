import os,pty,subprocess,time,struct,select
from pathlib import Path
root=Path.cwd();exe=str(root/'rk3588_onboard/artifacts/build/runtime/onboard_runtime')
def crc(data):
 c=65535
 for b in data:
  t=b^(c&255);t^=(t<<4)&255;c=((c>>8)^(t<<8)^(t<<3)^(t>>4))&65535
 return c
payload=struct.pack('<IBBBBB',0,2,12,0,3,3)
header=bytes([9,0,1,1,0]);frame=b'\xfe'+header+payload+struct.pack('<H',crc(header+payload+bytes([50])))
m,s=pty.openpty();before=__import__('termios').tcgetattr(s)
p=subprocess.Popen([exe, "mavlink",os.ttyname(s),'3','57600'],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
time.sleep(.2);bad=bytearray(frame);bad[-1]^=1;os.write(m,bad);time.sleep(.15)
assert not select.select([m],[],[],0)[0], 'transmitted before valid heartbeat'
os.write(m,frame[:6]);time.sleep(.05);os.write(m,frame[6:]);time.sleep(1.2)
assert select.select([m],[],[],1)[0], 'no outbound heartbeat'
out=os.read(m,1024);assert out[0] in (253,254)
stdout,stderr=p.communicate(timeout=5);assert p.returncode==1,(stdout,stderr)
assert 'px4_sys=1' in stdout and 'reason=odometry_missing' in stdout
assert __import__('termios').tcgetattr(s)==before
print('PASS: bad CRC rejected; fragmented PX4 heartbeat decoded; heartbeat transmitted; settings restored')
os.close(m);os.close(s)
m,s=pty.openpty();p=subprocess.run([exe, "mavlink",os.ttyname(s),'1','57600'],capture_output=True,text=True);assert p.returncode==3 and 'tx_written=0' in p.stdout;os.close(m);os.close(s)
print('PASS: no-data timeout returns 3 and transmits nothing')

# Verify the requested speed reaches termios, not just CLI acceptance.
import termios
for args, status in ((['mavlink', '--help'], 0), (['run'], 2),
                     (['mavlink', '/dev/null', '60'], 2)):
    result = subprocess.run([exe, *args], capture_output=True, text=True)
    assert result.returncode == status, result
    if status == 0:
        assert '[new_session]' in result.stdout and 'Advanced:' not in result.stdout
for retired in ('heartbeat', 'telemetry', 'telemetry-readback', 'guidance-telemetry',
                'guidance-readback', 'time-telemetry', 'time-readback'):
 result = subprocess.run([exe, 'mavlink', retired, '/dev/null', '60', '921600'],
                         capture_output=True, text=True)
 assert result.returncode == 2 and 'reason=invalid_arguments' in result.stderr, result

for record_session in (False, True):
 m,s=pty.openpty();before=termios.tcgetattr(s)
 args=[exe,'mavlink',os.ttyname(s),'1','921600']
 import tempfile
 with tempfile.TemporaryDirectory() as tmp:
  if record_session:args.append(str(Path(tmp)/'session'))
  p=subprocess.Popen(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
  try:
   deadline=time.monotonic()+2
   while termios.tcgetattr(s)[4]!=termios.B921600 and p.poll() is None and time.monotonic()<deadline:time.sleep(.01)
   actual=termios.tcgetattr(s)
   assert actual[4]==actual[5]==termios.B921600, actual
   stdout,stderr=p.communicate(timeout=5)
   assert p.returncode==3,(stdout,stderr,p.returncode)
   assert 'reason=no_px4_heartbeat' in stdout and 'exit=3' in stdout
   assert termios.tcgetattr(s)==before
  finally:
   if p.poll() is None:p.kill();p.wait()
   os.close(m);os.close(s)
print('PASS: mavlink sets 921600 input/output speed and restore original settings')

# Compare the live window with the exact board receive timestamps saved in timing.jsonl.
import json
import math
import re
from test_telemetry import EXTRA, frame as telemetry_frame, heartbeat

EXTRA[331] = 91
with tempfile.TemporaryDirectory() as tmp:
    session = Path(tmp) / 'session'
    master, slave = pty.openpty()
    child = subprocess.Popen(
        [exe, 'mavlink', os.ttyname(slave), '3', '57600', str(session), '--odometry-hz=100'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )
    try:
        time.sleep(.15)
        os.write(master, heartbeat())
        for _ in range(21):
            os.write(master, telemetry_frame(331, bytes(233)))
            time.sleep(.01)
        # One deliberate long interval. Another system's frame must not split it.
        time.sleep(.05)
        os.write(master, telemetry_frame(331, bytes(233), sys=2))
        time.sleep(.05)
        os.write(master, telemetry_frame(331, bytes(233)))
        stdout, stderr = child.communicate(timeout=5)
        assert child.returncode == 1, (stdout, stderr)
        assert 'sample_age_ms=' not in stdout
        # Measurements still work during WARMUP, before the first synchronisation.
        rows = [json.loads(line) for line in (session / 'timing.jsonl').read_text().splitlines()]
        received = [row['received_ns'] for row in rows if row['type'] == 'odometry']
        assert len(received) == 22
        gaps = [b - a for a, b in zip(received, received[1:])]
        errors = sorted(abs(gap - 10_000_000) for gap in gaps)
        p95 = errors[math.ceil(len(errors) * .95) - 1]
        assert p95 < errors[-1]
        displayed = re.findall(r'odom_rx_jitter_p95_ms=([\d.-]+) odom_rx_gap_max_ms=([\d.-]+)', stdout)
        assert displayed[0] == (f'{p95 / 1e6:.2f}', f'{max(gaps) / 1e6:.2f}'), displayed
        assert displayed[1:] and all(pair == ('-1.00', '-1.00') for pair in displayed[1:])
    finally:
        if child.poll() is None:
            child.kill()
            child.wait()
        os.close(master)
        os.close(slave)
print('PASS: live odometry period P95 and maximum agree with receive timestamps')
