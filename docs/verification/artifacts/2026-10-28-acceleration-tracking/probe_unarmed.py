"""Read-only dedicated-domain probe; never arms or changes mode."""
import json,time
from pathlib import Path
import rclpy
from geometry_msgs.msg import Vector3Stamped
from bearing_only_guidance_msgs.msg import GuidanceStatus
from px4_msgs.msg import VehicleControlMode, SensorCombined
rclpy.init();node=rclpy.create_node('acceleration_tracking_unarmed_probe')
from rclpy.qos import qos_profile_sensor_data
result=dict(status_count=0,feedback_count=0,sensor_count=0,armed=False,offboard=False,ready_seen=False,command_count=0)
last={}
def status(m):
 result['status_count']+=1;result['ready_seen'] |= m.ready
 last['status']=dict(ready=m.ready,state=m.state,reason=m.reason)
def feedback(m):
 result['feedback_count']+=1
 last['feedback']=dict(stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,acceleration=[m.vector.x,m.vector.y,m.vector.z])
def mode(m):
 result['armed'] |= m.flag_armed;result['offboard'] |= m.flag_control_offboard_enabled
def sensor(m):result['sensor_count']+=1
def command(m):result['command_count']+=1
for kind,topic,callback,qos in [(GuidanceStatus,'/sim/guidance/status',status,10),(Vector3Stamped,'/sim/guidance/acceleration_feedback_ned',feedback,10),(Vector3Stamped,'/sim/guidance/acceleration_command_ned',command,10),(VehicleControlMode,'/fmu/out/vehicle_control_mode',mode,qos_profile_sensor_data),(SensorCombined,'/fmu/out/sensor_combined',sensor,qos_profile_sensor_data)]:node.create_subscription(kind,topic,callback,qos)
end=time.monotonic()+35
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
result.update(last);result['topics']=dict(node.get_topic_names_and_types());print(json.dumps(result,indent=2))
node.destroy_node();rclpy.shutdown()
