"""Read-only ROS subscriptions; save receipt and simulation timestamps."""
import json
from pathlib import Path
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

rclpy.init()
node=rclpy.create_node('acro_readonly_probe')
root=Path(__file__).resolve().parent
out=(root/'live-samples.jsonl').open('w')
counts={}
topics={'/fmu/out/manual_control_setpoint','/fmu/out/vehicle_status_v4','/sim/imu/gyro','/sim/motors/speed_command'}
end=time.monotonic()+35
subscribed=set()
def callback(topic):
 def receive(msg):
  counts[topic]=counts.get(topic,0)+1
  out.write(json.dumps(dict(topic=topic,wall_time=time.time(),data=message_to_ordereddict(msg)))+'\n')
 return receive
while time.monotonic()<end:
 for topic,types in node.get_topic_names_and_types():
  if topic in topics and topic not in subscribed:
   node.create_subscription(get_message(types[0]),topic,callback(topic),qos_profile_sensor_data)
   subscribed.add(topic)
 rclpy.spin_once(node,timeout_sec=.1)
out.close()
(root/'counts.json').write_text(json.dumps(counts,indent=2))
node.destroy_node();rclpy.shutdown()
print(counts)
