"""Exercise structured time input, synthetic camera matching and malformed tail."""
import json,subprocess,sys
exe=sys.argv[1]
rows=[{'type':'sync','received_ns':1000000000,'epoch':0,'sync_valid':True,'accepted':True}]
for t in [1000000000,1020000000]:
 rows.append({'type':'odometry','received_ns':t+1000000,'sample_ns':t,'epoch':0,'sync_valid':True,'reason':'ready','q':[1,0,0,0],'velocity':[2,0,0]})
rows.append({'type':'observation','sample_ns':1010000000,'now_ns':1030000000})
p=subprocess.run([exe,'time-inspect','-'],input=''.join(json.dumps(r)+'\n' for r in rows),capture_output=True,text=True,check=True)
result=list(map(json.loads,p.stdout.splitlines()))
assert result[0]['matched'] and result[0]['velocity_sample_ns']==1000000000
assert result[0]['core_input_ready'] is False and result[0]['physical_control_tx']==0
assert result[-1]['records']==3
p=subprocess.run([exe,'time-inspect','-'],input='{"type":',capture_output=True,text=True)
assert p.returncode==1 and 'truncated' in p.stderr
print('PASS time CLI matching and truncated input')
# A growing file must resume after EOF, and a partial JSON line must wait for completion.
import tempfile,time,signal
from pathlib import Path
with tempfile.TemporaryDirectory() as d:
 path=Path(d)/'timing.jsonl';output=Path(d)/'preview.jsonl'
 path.write_text(json.dumps(rows[0])+'\n')
 with output.open('w') as f:
  process=subprocess.Popen([exe,'time-preview',str(path)],stdout=f,stderr=subprocess.PIPE,text=True)
  try:
   time.sleep(.2)
   with path.open('a') as stream:
    stream.write(json.dumps(rows[1])[:20]);stream.flush()
    time.sleep(.1);stream.write(json.dumps(rows[1])[20:]+'\n');stream.flush()
   time.sleep(1.2);process.send_signal(signal.SIGTERM)
   _,err=process.communicate(timeout=3);assert process.returncode==0,err
  finally:
   if process.poll() is None:process.kill();process.wait()
 records=[json.loads(l) for l in output.read_text().splitlines()]
 assert records[0]['records']==1 and records[-1]['records']==2,records
print('PASS growing file and partial line recovery')
