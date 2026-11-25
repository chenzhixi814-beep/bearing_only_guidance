#!/usr/bin/env python3
"""Optical sensor FOV reference on the wide-angle camera; Gazebo images with time-matched display truth."""
import argparse
import math
import signal
import time
import threading
from collections import deque

import cv2

import numpy as np
from camera_up import CameraModel, load_camera_config
from first_approach import closest_on_relative_segment


# Truth is scheduled at 20 ms in simulation time. Allow step jitter without
# joining samples across a missed nominal tick.
MAX_DISTANCE_SAMPLE_GAP_NS = 30_000_000


def rectangle(camera):
    """Continuous image-edge coordinates for a coaxial pinhole reference FOV."""
    if camera.view != 'video':
        raise ValueError('overlay projection requires the video camera model')
    reference = camera.config['seeker_fov']
    half_width = camera.fx * math.tan(math.radians(reference['horizontal_fov_deg'])/2)
    half_height = camera.fy * math.tan(math.radians(reference['vertical_fov_deg'])/2)
    return (camera.width/2-half_width, camera.height/2-half_height,
            camera.width/2+half_width, camera.height/2+half_height)


def target_marker(snapshot, camera, target):
    from guidance_math import bearing
    try:
        if not snapshot.custom_drone_valid or not getattr(snapshot, target + '_valid'):
            return None
        pose = snapshot.custom_drone.pose
        point = getattr(snapshot, target).pose.position
        q = pose.orientation
        attitude = (q.w, q.x, q.y, q.z)
        relative = tuple(getattr(point, a)-getattr(pose.position, a) for a in 'xyz')
        relative = camera.relative_from_com(relative, attitude)
        projection = camera.project(relative, attitude)
        angles = tuple(math.degrees(a) for a in bearing(relative, attitude, camera.tilt))
        if not all(math.isfinite(v) for v in (*(projection['pixel'] or ()), *angles)):
            return None
        return projection['pixel'], angles
    except (ValueError, OverflowError):
        return None


def stamp_ns(msg):
    return msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec


class Matcher:
    """Bounded arrival-order matcher; caller serializes access."""
    def __init__(self):
        self.truth = deque(maxlen=128)
        self.images = deque(maxlen=2)
        self.segment = None
        self.last_truth = self.last_image = None

    def reset(self):
        self.truth.clear()
        self.images.clear()
        self.last_truth = self.last_image = None

    def add_truth(self, msg):
        segment = (msg.run_id, msg.epoch)
        stamp = stamp_ns(msg)
        if ((self.segment is not None and self.segment != segment) or
                (self.last_truth is not None and stamp < self.last_truth)):
            self.reset()
        self.segment, self.last_truth = segment, stamp
        self.truth.append(msg)

    def add_image(self, msg, now):
        stamp = stamp_ns(msg)
        if self.last_image is not None and stamp < self.last_image:
            self.reset()
        self.last_image = stamp
        self.images.append((msg, now))

    def ready(self, now):
        result = []
        while self.images:
            image, arrival = self.images[0]
            nearest = min(self.truth, key=lambda t: abs(stamp_ns(t)-stamp_ns(image)), default=None)
            matched = nearest is not None and abs(stamp_ns(nearest)-stamp_ns(image)) <= 20_000_000
            # Wait for a future bracketing truth sample before deciding nearest.
            bracketed = self.truth and max(stamp_ns(t) for t in self.truth) >= stamp_ns(image)
            if now-arrival < .1 and not (matched and bracketed):
                break
            self.images.popleft()
            result.append((image, nearest if matched else None))
        return result


class MinimumDistance:
    """Closest center distance during armed Offboard intervals, display only."""
    def __init__(self):
        self.modes = deque(maxlen=200)
        self.segment = None
        self.active = False
        self.sampled_minimum = self.closest = None
        self.skipped_gaps = 0
        self.last_stamp = None
        self.previous = None

    @property
    def minimum(self):
        return self.closest[0] if self.closest is not None else None

    def update(self, snapshot, target):
        stamp = stamp_ns(snapshot)
        segment = (snapshot.run_id, snapshot.epoch)
        if segment != self.segment or (self.last_stamp is not None and stamp < self.last_stamp):
            self.active = False
            self.sampled_minimum = self.closest = None
            self.skipped_gaps = 0
            self.previous = None
            if self.segment is not None:
                self.modes.clear()
        elif stamp == self.last_stamp:
            return
        self.segment, self.last_stamp = segment, stamp
        mode = next((m for m in reversed(self.modes) if m.timestamp*1000 <= stamp), None)
        active = bool(mode and mode.flag_armed and mode.flag_control_offboard_enabled)
        if active and not self.active:
            self.sampled_minimum = self.closest = None
            self.skipped_gaps = 0
        self.active = active

        previous, self.previous = self.previous, None
        if not (active and snapshot.custom_drone_valid and getattr(snapshot, target + '_valid')):
            return
        own = snapshot.custom_drone.pose.position
        goal = getattr(snapshot, target).pose.position
        relative = (goal.x - own.x, goal.y - own.y, goal.z - own.z)
        distance = math.hypot(*relative)
        if not math.isfinite(distance):
            return
        if self.sampled_minimum is None or distance < self.sampled_minimum:
            self.sampled_minimum = distance
        closest_stamp, closest_relative = stamp, relative
        if previous is not None:
            previous_stamp, previous_relative = previous
            gap = stamp - previous_stamp
            if gap > MAX_DISTANCE_SAMPLE_GAP_NS:
                self.skipped_gaps += 1
            else:
                fraction, segment_distance = closest_on_relative_segment(previous_relative, relative)
                if segment_distance < distance:
                    distance = segment_distance
                    closest_stamp = previous_stamp + round(fraction * gap)
                    closest_relative = tuple(a + fraction * (b - a)
                                             for a, b in zip(previous_relative, relative))
        self.previous = stamp, relative
        if self.closest is None or distance < self.minimum:
            self.closest = distance, closest_stamp, closest_relative

    def label(self):
        value = '--' if self.minimum is None else f'{self.minimum:.2f} m'
        prefix = 'Min center distance: ' if self.active or self.minimum is None else 'Last min center distance: '
        return prefix + value

    def summary(self):
        if self.closest is None:
            return 'Closest center distance: no valid truth samples'
        distance, stamp, (north, east, down) = self.closest
        return (f'Closest center distance: sampled_min_m={self.sampled_minimum:.4f} '
                f'min_m={distance:.4f} correction_m={self.sampled_minimum - distance:.4f} '
                f'sim_time_ns={stamp} skipped_gaps={self.skipped_gaps} target_minus_vehicle_ned_m='
                f'({north:+.4f}, {east:+.4f}, {down:+.4f})')


def annotate(msg, camera, marker=None, minimum_label=None):
    """Return RGB8 bytes; respect row stride and preserve the input buffer."""
    if (msg.encoding != 'rgb8' or msg.width != camera.width or msg.height != camera.height
            or msg.step < msg.width*3 or len(msg.data) != msg.step*msg.height):
        raise ValueError('FOV overlay requires configured RGB8 image dimensions and valid stride')
    data = np.frombuffer(msg.data, dtype=np.uint8).copy()
    rows = data.reshape(msg.height, msg.step)
    pixels = rows[:, :msg.width*3].reshape(msg.height, msg.width, 3).copy()
    x0, y0, x1, y1 = rectangle(camera)
    x0, y0 = max(0, round(x0)), max(0, round(y0))
    x1, y1 = min(msg.width-1, round(x1)), min(msg.height-1, round(y1))
    yellow = (255, 255, 0)
    for thickness, color in ((7, (0, 0, 0)), (3, yellow)):
        cv2.rectangle(pixels, (x0, y0), (x1, y1), color, thickness)
    scale = min(1., max(.3, msg.width/1067))
    (_, text_height), baseline = cv2.getTextSize(
        'Az: -180.0 deg', cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
    line_spacing = text_height + baseline + 10
    def text(label, x, y, color=yellow):
        nonlocal scale
        (w, h), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
        x = max(3, min(round(x), msg.width-w-3))
        y = max(h+3, min(round(y), msg.height-baseline-3))
        for thickness, ink in ((5, (0, 0, 0)), (2, color)):
            cv2.putText(pixels, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                        scale, ink, thickness, cv2.LINE_AA)
    fov = camera.config['seeker_fov']
    az, el = fov['horizontal_fov_deg']/2, fov['vertical_fov_deg']/2
    labels = [(f'+{az:g} deg', x0+8, (y0+y1)/2),
              (f'-{az:g} deg', x1-8, (y0+y1)/2),
              (f'+{el:g} deg', (x0+x1)/2, y0+text_height+10),
              (f'-{el:g} deg', (x0+x1)/2, y1-10)]
    for i, (label, x, y) in enumerate(labels):
        w = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)[0][0]
        text(label, x-(w if i == 1 else w/2 if i > 1 else 0), y)
    if marker is not None:
        pixel, (az, el) = marker
        sx0, sy0, sx1, sy1 = rectangle(camera)
        seeker_visible = pixel is not None and sx0 <= pixel[0] < sx1 and sy0 <= pixel[1] < sy1
        target_color = (0, 255, 0) if seeker_visible else (255, 0, 0)
        visible = pixel is not None and 0 <= pixel[0] < msg.width and 0 <= pixel[1] < msg.height
        if visible:
            x, y = map(round, pixel)
            cv2.drawMarker(pixels, (x, y), target_color, cv2.MARKER_CROSS, 21, 2)
        else:
            # Front hemisphere: preserve the pinhole projection direction.
            # Behind the camera: use signed angular direction, avoiding mirrored projection.
            if pixel is None:
                vfov = camera.config['video_fov']
                dx = -az / (vfov['horizontal_fov_deg']/2)
                dy = -el / (vfov['vertical_fov_deg']/2)
            else:
                dx = (pixel[0]-msg.width/2)/(msg.width/2)
                dy = (pixel[1]-msg.height/2)/(msg.height/2)
            extent = max(abs(dx), abs(dy), 1e-12)
            x = msg.width/2 + dx/extent*(msg.width/2-8)
            y = msg.height/2 + dy/extent*(msg.height/2-8)
        labels = (f'Az: {az:.1f} deg', f'El: {el:.1f} deg') + ((minimum_label,) if minimum_label else ())
        widths = [cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)[0][0]
                  for label in labels]
        # Position and clamp the complete block, keeping both lines inside the image.
        left = max(8, min(x+15, msg.width-max(widths)-8))
        top = max(text_height+8, min(y-10, msg.height-baseline-line_spacing*(len(labels)-1)-8))
        for i, label in enumerate(labels):
            text(label, left, top+i*line_spacing, target_color)
    if marker is None and minimum_label:
        text(minimum_label, 8, text_height+8)
    rows[:, :msg.width*3] = pixels.reshape(msg.height, msg.width*3)
    return data.tobytes()


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-config', required=True)
    parser.add_argument('--target', choices=('target_point', 'target_drone'), default='target_point')
    args = parser.parse_args()
    camera = CameraModel(load_camera_config(args.camera_config), view='video')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('camera_fov_overlay')
    output = node.create_publisher(Image, '/sim/camera/up/image_fov', qos_profile_sensor_data)

    minimum = MinimumDistance()
    from px4_msgs.msg import VehicleControlMode
    node.create_subscription(VehicleControlMode, '/fmu/out/vehicle_control_mode', minimum.modes.append, qos_profile_sensor_data)

    def publish(msg, snapshot):
        try:
            data = annotate(msg, camera, target_marker(snapshot, camera, args.target) if snapshot else None, minimum.label())
        except ValueError as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=5.)
            return
        result = Image()
        result.header = msg.header
        result.height, result.width = msg.height, msg.width
        result.encoding, result.is_bigendian, result.step = msg.encoding, msg.is_bigendian, msg.step
        result.data = data
        output.publish(result)

    from bearing_only_guidance_msgs.msg import TruthSnapshot
    from gz.transport import Node as GzNode
    from gz.msgs.image_pb2 import Image as GzImage, RGB_INT8
    matcher, lock = Matcher(), threading.Lock()
    def truth(msg):
        with lock:
            was_active = minimum.active
            minimum.update(msg, args.target)
            matcher.add_truth(msg)
        if was_active and not minimum.active and minimum.closest is not None:
            node.get_logger().info(minimum.summary())
    node.create_subscription(TruthSnapshot, '/sim/truth/snapshot', truth, 10)
    def on_image(source):
        if source.pixel_format_type != RGB_INT8:
            node.get_logger().warning('Gazebo overlay requires RGB_INT8', throttle_duration_sec=5.)
            return
        msg = Image()
        msg.header.stamp.sec = source.header.stamp.sec
        msg.header.stamp.nanosec = source.header.stamp.nsec
        msg.header.frame_id = camera.config['frame_id']
        msg.width, msg.height, msg.step = source.width, source.height, source.step
        msg.encoding, msg.data = 'rgb8', source.data
        with lock:
            matcher.add_image(msg, time.monotonic())
    transport = GzNode()
    if not transport.subscribe(GzImage, camera.config['gz_image_topic'], on_image):
        raise RuntimeError('Gazebo image subscription failed')
    def flush():
        with lock:
            ready = matcher.ready(time.monotonic())
        for image, snapshot in ready:
            publish(image, snapshot)
    node.create_timer(.005, flush)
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
        if minimum.active:
            node.get_logger().info(minimum.summary())
        transport.unsubscribe(camera.config['gz_image_topic'])
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
