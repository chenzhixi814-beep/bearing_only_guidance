"""Own-session launch/probe with SIGINT sent only to the launch parent."""
import json,os,signal,subprocess,sys
from pathlib import Path
out=Path(__file__).resolve().parent
run=out/'unarmed-final';run.mkdir(exist_ok=True)
env=dict(os.environ,ROS_DOMAIN_ID='183',GZ_PARTITION='tracking_final_unarmed',ROS_LOG_DIR=str(run/'ros'))
with (run/'launch.log').open('w') as log:
 process=subprocess.Popen(['ros2','launch','bearing_only_guidance_sim','sitl.launch.py','world:=default','enable_gui:=false','enable_qgc:=false','enable_bridge:=false'],env=env,stdout=log,stderr=log,start_new_session=True)
 try:
  with (run/'probe.json').open('w') as result:
   subprocess.run([sys.executable,str(out/'probe_unarmed.py')],env=env,stdout=result,check=True,timeout=50)
 finally:
  if process.poll() is None:
   process.send_signal(signal.SIGINT)
   process.wait(timeout=40)
 assert process.returncode==0,process.returncode
probe=json.loads((run/'probe.json').read_text())
assert probe['ready_seen'] and probe['feedback_count']>0 and not probe['armed'] and not probe['offboard'] and probe['command_count']==0
print(json.dumps(dict(returncode=process.returncode,ready_seen=probe['ready_seen'],feedback_count=probe['feedback_count'])))
