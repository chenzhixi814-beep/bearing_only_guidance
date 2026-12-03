"""Loopback UDP diagnostic, no hezi or flight hardware required."""
import json,os,re,signal,socket,struct,subprocess,time
from tempfile import TemporaryDirectory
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
  while 'VISION status=WAITING listen=' not in (OUT/'console.log').read_text():
   assert p.poll() is None;assert time.monotonic()<deadline;time.sleep(.01)
  # A second receiver must fail rather than share or steal packets.
  other=subprocess.run([str(EXE),'vision','1',str(OUT/'conflict'),'--vision-config',str(cfg)],capture_output=True,text=True)
  assert other.returncode==1 and 'exclusive bind' in other.stderr
  assert 'status=FAIL reason=udp_open_error exit=1' in other.stdout
  assert not (OUT/'conflict').exists()
  def send(b):sock.sendto(b,('127.0.0.1',port));time.sleep(.025)
  b=packet(1);send(b);send(b)
  send(packet(2,flags=10));send(packet(3,flags=15));send(packet(4,version=0));time.sleep(.2);send(packet(5,age=150000000))
  bad=packet(6);bad[-1]^=1;send(bad);send(b'bad');send(bytes(4096))
  send(packet(7,age=-100000000));send(packet(8,flags=9));send(packet(9))
  _,err=p.communicate(timeout=6);assert p.returncode==1,err
 finally:
  if p.poll() is None:p.terminate();p.wait(timeout=3)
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

summary = (OUT/'console.log').read_text()
assert f'CONFIG  file={cfg} units=deg mapping_verified=1 alpha_from=+y beta_from=-x' in summary
assert 'VISION_RESULT status=FAIL reason=bad_length exit=1' in summary
assert 'status=stale los_x=N/A los_y=N/A' in summary
gaps = [b['received_ns'] - a['received_ns'] for a, b in zip(frames, frames[1:])]
total = next(line for line in summary.splitlines() if line.startswith('  TOTAL '))
assert f'gap_max_ms={max(gaps) / 1e6:.2f}' in total
assert 'datagrams=12 protocol_invalid=4' in total
assert 2.38 <= float(re.search(r'rx_avg_hz=([0-9.]+)', total)[1]) <= 2.40
first_window = re.search(r'elapsed_s=([0-9.]+).*?rx_hz=([0-9.]+)', summary, re.S)
elapsed, rate = map(float, first_window.groups())
assert abs(rate - len(frames) / elapsed) < .1, (elapsed, rate)
assert rows[-1]['result'] == 1 and rows[-1]['log_dropped'] == 0


def terminal_only(seconds, send_packets=None, interrupt=False):
    with TemporaryDirectory() as folder:
        p = subprocess.Popen(
            [str(EXE), 'vision', str(seconds), '--vision-config', str(cfg)],
            cwd=folder, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )
        try:
            startup = p.stdout.readline()
            assert 'status=WAITING' in startup and 'session=none' in startup
            if send_packets:
                send_packets()
            if interrupt:
                p.send_signal(signal.SIGINT)
            output, error = p.communicate(timeout=5)
            assert not list(Path(folder).iterdir())
            return p.returncode, output, error
        finally:
            if p.poll() is None:
                p.kill()
                p.wait()


sent = 0


def stream():
    global sent
    until = time.monotonic() + 2.8
    i = 0
    while time.monotonic() < until:
        # Exercise both angle display and standby without a detected target.
        sock.sendto(packet(i, flags=15 if i < 80 else 2), ('127.0.0.1', port))
        i += 1
        time.sleep(.02)
    sent = i


code, output, error = terminal_only(3, stream)
assert code == 0 and 'VISION_RESULT status=PASS reason=none exit=0' in output, (output, error)
assert 'capture_time=approximate' in output and 'target_valid=1 los_x=1.23 los_y=-4.56 units=deg' in output
assert 'POLARITY alpha_rad=-0.0796 beta_rad=-0.0215' in output
assert 'target_valid=0 los_x=N/A los_y=N/A' in output
assert 'POLARITY alpha_rad=N/A beta_rad=N/A' in output
assert f'TOTAL  datagrams={sent} protocol_invalid=0' in output
code, output, error = terminal_only(2, lambda: sock.sendto(packet(1), ('127.0.0.1', port)))
assert code == 1 and 'reason=no_recent_valid_frame exit=1' in output, (output, error)
code, output, error = terminal_only(1)
assert code == 3 and 'reason=no_datagrams exit=3' in output, (output, error)
assert 'datagrams=0 protocol_invalid=0 rx_avg_hz=0.00 gap_max_ms=-1.00' in output
code, output, error = terminal_only(4, interrupt=True)
assert code == 1 and 'status=INCOMPLETE reason=interrupted exit=1' in output, (output, error)
sock.close()

help_result = subprocess.run([str(EXE), 'vision', '--help'], capture_output=True, text=True)
assert help_result.returncode == 0 and '[new_session]' in help_result.stdout
default_config = Path('/root/rk3588_onboard/configs/vision_hezi_v1.json')
assert str(default_config) in help_result.stdout
if not os.access(default_config, os.R_OK):
    no_config = subprocess.run([str(EXE), 'vision', '1'], capture_output=True, text=True)
    assert no_config.returncode == 2 and str(default_config) in no_config.stderr
invalid = subprocess.run([str(EXE), 'vision', '0'], capture_output=True, text=True)
assert invalid.returncode == 2 and 'reason=invalid_arguments exit=2' in invalid.stdout
print('PASS vision terminal output, no files, dropout, timeout, interrupt, and argument handling')
