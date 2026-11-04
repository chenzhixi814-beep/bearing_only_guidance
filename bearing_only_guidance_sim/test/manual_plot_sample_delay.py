"""Isolated ROS domain: delay raw delivery 250 ms and verify acquisition time."""
import os
os.environ['ROS_DOMAIN_ID']='185'
import sys,time,subprocess,json
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleLocalPosition
from geometry_msgs.msg import PointStamped
rclpy.init()
n=rclpy.create_node('delay_probe')
p=n.create_publisher(VehicleLocalPosition,'/fmu/out/vehicle_local_position_v1',qos_profile_sensor_data)
received=[]
n.create_subscription(PointStamped,'/sim/estimate/custom_drone_0/position',received.append,10)
proc=subprocess.Popen([sys.executable,str(Path(__file__).resolve().parents[1] / 'scripts/plot_samples.py')])
try:
    deadline=time.monotonic()+10
    while p.get_subscription_count()==0 and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.1)
    assert p.get_subscription_count()
    m=VehicleLocalPosition();m.timestamp_sample=1234567;m.timestamp=2345678
    m.xy_valid=m.z_valid=True;m.x=10.;m.y=-20.;m.z=.25
    started=time.monotonic();time.sleep(.25);p.publish(m)
    deadline=time.monotonic()+5
    while not received and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.05)
    assert received
    out=received[0]
    assert (out.header.stamp.sec,out.header.stamp.nanosec)==(1,234567000)
    assert (out.point.x,out.point.y,out.point.z)==(10.,-20.,.25)
    print(json.dumps({'injected_delay_s':.25,'elapsed_s':time.monotonic()-started,'input_sample_us':m.timestamp_sample,'output_stamp_ns':out.header.stamp.sec*10**9+out.header.stamp.nanosec,'values_preserved':True},indent=2))
finally:
    proc.terminate();proc.wait(timeout=5);n.destroy_node();rclpy.shutdown()
