#!/usr/bin/env python3
"""Seeker FOV reference on the wide-angle camera; raw images stay intact."""
import argparse
import math
import signal

import numpy as np
from camera_up import CameraModel, load_camera_config


def rectangle(camera):
    """Continuous image-edge coordinates for a coaxial pinhole reference FOV."""
    if camera.view != 'video':
        raise ValueError('overlay projection requires the video camera model')
    reference = camera.config['seeker_fov']
    half_width = camera.fx * math.tan(math.radians(reference['horizontal_fov_deg'])/2)
    half_height = camera.fy * math.tan(math.radians(reference['vertical_fov_deg'])/2)
    return (camera.width/2-half_width, camera.height/2-half_height,
            camera.width/2+half_width, camera.height/2+half_height)


def annotate(msg, camera):
    """Return RGB8 bytes; respect row stride and preserve the input buffer."""
    if (msg.encoding != 'rgb8' or msg.width != camera.width or msg.height != camera.height
            or msg.step < msg.width*3 or len(msg.data) != msg.step*msg.height):
        raise ValueError('FOV overlay requires configured RGB8 image dimensions and valid stride')
    data = np.frombuffer(msg.data, dtype=np.uint8).copy()
    pixels = data.reshape(msg.height, msg.step)[:, :msg.width*3].reshape(msg.height, msg.width, 3)
    x0, y0, x1, y1 = rectangle(camera)
    x0, y0 = max(0, round(x0)), max(0, round(y0))
    x1, y1 = min(msg.width-1, round(x1)), min(msg.height-1, round(y1))
    # A black outer stroke keeps the yellow reference visible on bright scenery.
    for thickness, color in ((5, (0, 0, 0)), (2, (255, 255, 0))):
        for x in (x0, x1):
            pixels[max(0, y0-thickness):min(msg.height, y1+thickness+1),
                   max(0, x-thickness):min(msg.width, x+thickness+1)] = color
        for y in (y0, y1):
            pixels[max(0, y-thickness):min(msg.height, y+thickness+1),
                   max(0, x0-thickness):min(msg.width, x1+thickness+1)] = color
    return data.tobytes()


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-config', required=True)
    args = parser.parse_args()
    camera = CameraModel(load_camera_config(args.camera_config), view='video')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('camera_fov_overlay')
    output = node.create_publisher(Image, '/sim/camera/up/image_fov', qos_profile_sensor_data)

    def on_image(msg):
        try:
            data = annotate(msg, camera)
        except ValueError as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=5.)
            return
        result = Image()
        result.header = msg.header
        result.height, result.width = msg.height, msg.width
        result.encoding, result.is_bigendian, result.step = msg.encoding, msg.is_bigendian, msg.step
        result.data = data
        output.publish(result)

    node.create_subscription(Image, '/sim/camera/up/image_raw', on_image, qos_profile_sensor_data)
    stopped = False

    def stop(_signum, _frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    reference = camera.config['seeker_fov']
    node.get_logger().info(f"Display reference {reference['horizontal_fov_deg']} x "
                           f"{reference['vertical_fov_deg']} deg -> /sim/camera/up/image_fov")
    try:
        while rclpy.ok() and not stopped:
            rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
