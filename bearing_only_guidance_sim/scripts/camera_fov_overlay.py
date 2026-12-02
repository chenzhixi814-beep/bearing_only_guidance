#!/usr/bin/env python3
"""Optical sensor FOV reference on the wide-angle camera; Gazebo images with time-matched display truth."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import signal
import time
import threading
from collections import deque
from dataclasses import dataclass
from yolo_preview import Predictor, PreviewWorker

import cv2

import numpy as np
from camera_up import CameraModel, load_camera_config, seeker_image_topic
from first_approach import closest_on_relative_segment


# Truth is scheduled at 20 ms in simulation time. Allow step jitter without
# joining samples across a missed nominal tick.
MAX_DISTANCE_SAMPLE_GAP_NS = 30_000_000
WORKER_TIMINGS = {
    'preprocess': 'preprocess_ms',
    'inference': 'gpu_inference_ms',
    'postprocess': 'postprocess_ms',
    'socket_send': 'socket_send_ms',
    'worker_receive': 'worker_receive_ms',
    'rgb_to_bgr': 'rgb_to_bgr_ms',
}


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


@dataclass(frozen=True, slots=True)
class SeekerFrame:
    stamp: int
    received_ns: int
    rgb: bytes

    @classmethod
    def from_gazebo(cls, source, camera, received_ns):
        stamp = source.header.stamp
        image_ns = stamp.sec*1_000_000_000 + stamp.nsec
        width, height, stride = source.width, source.height, source.step
        raw = source.data
        if ((width, height) != (camera.width, camera.height) or stride < width*3
                or len(raw) != stride*height):
            raise ValueError('Seeker overlay requires configured RGB8 dimensions and valid stride')
        if stride != width*3:
            raw = np.frombuffer(raw, np.uint8).reshape(height, stride)[:, :width*3].tobytes()
        return cls(image_ns, received_ns, raw)


class Matcher:
    """Bounded arrival-order matcher; caller serializes access."""
    def __init__(self):
        self.truth = deque(maxlen=128)
        self.images = deque(maxlen=8)
        self.seeker_images = deque(maxlen=12)
        self.segment = None
        self.generation = 0
        self.evicted = 0
        self.last_truth = self.last_image = None
        self.image_arrival = None

    def reset(self):
        self.generation += 1
        self.truth.clear()
        self.images.clear()
        self.seeker_images.clear()
        self.last_truth = self.last_image = None
        self.image_arrival = None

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
        if self.last_image != stamp:
            self.image_arrival = now
        self.last_image = stamp
        self.evicted += len(self.images) == self.images.maxlen
        self.images.append((msg, now))

    def ready(self, now, *, match_seeker=False, inference_results=None):
        result = []
        while self.images:
            image, arrival = self.images[0]
            image_stamp = stamp_ns(image)
            seeker = next((frame for frame in reversed(self.seeker_images)
                           if frame.stamp == image_stamp), None) if match_seeker else None
            nearest = min(self.truth, key=lambda t: abs(stamp_ns(t)-image_stamp), default=None)
            matched = nearest is not None and abs(stamp_ns(nearest)-image_stamp) <= 20_000_000
            # Wait for a future bracketing truth sample before deciding nearest.
            bracketed = self.truth and max(stamp_ns(t) for t in self.truth) >= image_stamp
            awaiting_inference = (inference_results is not None
                                  and (self.generation, image_stamp) not in inference_results)
            if now-arrival < .1 and (not (matched and bracketed)
                                     or (match_seeker and seeker is None) or awaiting_inference):
                break
            self.images.popleft()
            result.append((image, nearest if matched else None, seeker))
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
        suffix = ' (last)' if not self.active and self.minimum is not None else ''
        return f'Min center distance: {value}{suffix}'

    def summary(self):
        if self.closest is None:
            return 'Closest center distance: no valid truth samples'
        distance, stamp, (north, east, down) = self.closest
        return (f'Closest center distance: sampled_min_m={self.sampled_minimum:.4f} '
                f'min_m={distance:.4f} correction_m={self.sampled_minimum - distance:.4f} '
                f'sim_time_ns={stamp} skipped_gaps={self.skipped_gaps} target_minus_vehicle_ned_m='
                f'({north:+.4f}, {east:+.4f}, {down:+.4f})')


def pixel_angles(fx, fy, cx, cy, u, v):
    right = (u-cx)/fx
    up = (cy-v)/fy
    return math.degrees(math.atan2(-right, 1.)), math.degrees(math.atan2(up, math.hypot(1., right)))


def map_pixel(pixel, source, destination):
    u, v = pixel
    return (destination.width/2+(u-source.width/2)*destination.fx/source.fx,
            destination.height/2+(v-source.height/2)*destination.fy/source.fy)


def rgb_rows(msg, camera):
    if (msg.encoding != 'rgb8' or msg.width != camera.width or msg.height != camera.height
            or msg.step < msg.width*3 or len(msg.data) != msg.step*msg.height):
        raise ValueError('FOV overlay requires configured RGB8 image dimensions and valid stride')
    return np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)


PREVIEW_BLUE = (70, 205, 255)


def draw_target_cross(pixels, point, color):
    height, width = pixels.shape[:2]
    x = max(0, min(round(point[0]), width-1))
    y = max(0, min(round(point[1]), height-1))
    cv2.line(pixels, (0, y), (width-1, y), color, 1)
    cv2.line(pixels, (x, 0), (x, height-1), color, 1)


def draw_preview_box(pixels, box):
    x0, y0, x1, y1 = map(round, box[:4])
    height, width = pixels.shape[:2]
    cv2.rectangle(pixels, (x0, y0), (min(x1, width-1), min(y1, height-1)), PREVIEW_BLUE, 2)
    cv2.drawMarker(pixels, ((x0+x1)//2, (y0+y1)//2), PREVIEW_BLUE, cv2.MARKER_TILTED_CROSS, 15, 2)


def status_lines(angles, minimum_label, preview_labels):
    lines = ()
    if angles is not None:
        az, el = angles
        lines = (f'Az: {az:.1f} deg', f'El: {el:.1f} deg')
    elif preview_labels:
        lines = ('Az: --', 'El: --')
    if minimum_label:
        lines += (minimum_label,)
    return lines


def yolo_status_lines(detection, delta, *, detected, matched):
    if detection is None:
        return ('YOLO: --', 'dAz: --', 'dEl: --')
    suffix = '' if detected else ' (last)'
    delta_suffix = ' (last)' if not detected or (delta is not None and not matched) else ''
    az, el = (f'{value:+.2f} deg' for value in delta) if delta is not None else ('--', '--')
    return (f'YOLO: {detection}{suffix}', f'dAz: {az}{delta_suffix}',
            f'dEl: {el}{delta_suffix}')


def draw_status(pixels, lines, preview_labels, x, y, color, *, detected=False, avoid=None):
    labels = lines + preview_labels
    if not labels:
        return
    height, width = pixels.shape[:2]
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = min(1., max(.3, width/1067))
    metrics = [cv2.getTextSize(label, font, scale, 2) for label in labels]
    widest = max(size[0] for size, _ in metrics)
    text_height = max(size[1] for size, _ in metrics)
    baseline = max(tail for _, tail in metrics)
    spacing = text_height + baseline + 10
    left = round(max(8, min(x, width-widest-8)))
    min_top = text_height+8
    max_top = height-baseline-spacing*(len(labels)-1)-8
    top = round(max(min_top, min(y, max_top)))
    if avoid is not None:
        x0, y0, x1, y1 = avoid
        if left < x1 and left+widest > x0 and top-text_height < y1 and top+(len(labels)-1)*spacing > y0:
            top = round(max(min_top, min(y1+text_height+8, max_top)))
    preview_color = (0, 255, 0) if detected else PREVIEW_BLUE
    for i, label in enumerate(labels):
        position = (left, top+i*spacing)
        cv2.putText(pixels, label, position, font, scale, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(pixels, label, position, font, scale,
                    color if i < len(lines) else preview_color, 2, cv2.LINE_AA)


def visible_pixel(camera, pixel):
    return pixel is not None and 0 <= pixel[0] < camera.width and 0 <= pixel[1] < camera.height


def target_anchor(camera, pixel, angles):
    if visible_pixel(camera, pixel):
        return tuple(map(round, pixel))
    if pixel is None:
        # Behind the camera, use signed angular direction instead of a mirrored projection.
        az, el = angles
        fov = camera.config[camera.view+'_fov']
        dx = -az / (fov['horizontal_fov_deg']/2)
        dy = -el / (fov['vertical_fov_deg']/2)
    else:
        dx = (pixel[0]-camera.width/2)/(camera.width/2)
        dy = (pixel[1]-camera.height/2)/(camera.height/2)
    extent = max(abs(dx), abs(dy), 1e-12)
    return (camera.width/2 + dx/extent*(camera.width/2-8),
            camera.height/2 + dy/extent*(camera.height/2-8))


def seeker_preview(rgb, camera, box, truth, angles, minimum_label, preview_labels):
    pixels = np.frombuffer(rgb, np.uint8).reshape(camera.height, camera.width, 3).copy()
    if box is not None:
        draw_preview_box(pixels, box)
    lines = status_lines(angles, minimum_label, preview_labels)
    if angles is not None:
        x, y = target_anchor(camera, truth, angles)
        color = (0, 255, 0) if visible_pixel(camera, truth) else (255, 0, 0)
        draw_target_cross(pixels, (x, y), color)
        draw_status(pixels, lines, preview_labels, x+15, y-10, color, detected=box is not None)
    else:
        draw_status(pixels, lines, preview_labels, 8, 8, (255, 255, 0), detected=box is not None)
    return pixels.tobytes()


def summarize_preview(directory, dropped, metrics=None):
    with (directory/'yolo_angles.csv').open(newline='') as source:
        rows = list(csv.DictReader(source))
    matched = [row for row in rows if row['reason'] == 'matched']
    summary = dict(published_frames=len(rows), paired_frames=len(matched),
                   paired_fraction=len(matched)/len(rows) if rows else None,
                   superseded_frames=dropped, longest_no_detection_frames=0)
    streak = 0
    previous_segment = None
    for row in rows:
        segment = row['run_id'], row['epoch']
        streak = streak+1 if segment == previous_segment else 1
        if row['reason'] != 'no_detection':
            streak = 0
        summary['longest_no_detection_frames'] = max(summary['longest_no_detection_frames'], streak)
        previous_segment = segment
    for axis in ('az', 'el'):
        values = [float(row[f'delta_{axis}_deg']) for row in matched]
        summary[f'{axis}_bias_deg'] = float(np.mean(values)) if values else None
        summary[f'{axis}_abs_p95_deg'] = float(np.percentile(np.abs(values), 95)) if values else None
    if metrics is not None:
        summary.update(metrics)
    (directory/'yolo_summary.json').write_text(json.dumps(summary, indent=2)+'\n')


def annotate(msg, camera, marker=None, minimum_label=None, box=None, preview_labels=()):
    """Return RGB8 bytes; respect row stride and preserve the input buffer."""
    rows = rgb_rows(msg, camera).copy()
    pixels = rows[:, :msg.width*3].reshape(msg.height, msg.width, 3)
    if box is not None:
        draw_preview_box(pixels, box)
    sx0, sy0, sx1, sy1 = rectangle(camera)
    x0, y0 = max(0, round(sx0)), max(0, round(sy0))
    x1, y1 = min(msg.width-1, round(sx1)), min(msg.height-1, round(sy1))
    yellow = (255, 255, 0)
    for thickness, color in ((7, (0, 0, 0)), (3, yellow)):
        cv2.rectangle(pixels, (x0, y0), (x1, y1), color, thickness)
    if marker is not None:
        pixel, angles = marker
        seeker_visible = pixel is not None and sx0 <= pixel[0] < sx1 and sy0 <= pixel[1] < sy1
        target_color = (0, 255, 0) if seeker_visible else (255, 0, 0)
        x, y = target_anchor(camera, pixel, angles)
        draw_target_cross(pixels, (x, y), target_color)
    scale = min(1., max(.3, msg.width/1067))
    gap = 10

    def text(label, side):
        (w, h), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
        if side in ('left', 'right'):
            x = x0-gap-w if side == 'left' else x1+gap
            y = (y0+y1+h-baseline)/2
        else:
            x = (x0+x1-w)/2
            y = y0-gap-baseline if side == 'top' else y1+gap+h
        x = max(3, min(round(x), msg.width-w-3))
        y = max(h+3, min(round(y), msg.height-baseline-3))
        for thickness, ink in ((5, (0, 0, 0)), (2, yellow)):
            cv2.putText(pixels, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                        scale, ink, thickness, cv2.LINE_AA)
        return x, y-h, x+w, y+baseline

    fov = camera.config['seeker_fov']
    az, el = fov['horizontal_fov_deg']/2, fov['vertical_fov_deg']/2
    left = text(f'+{az:g} deg', 'left')
    right = text(f'-{az:g} deg', 'right')
    top = text(f'+{el:g} deg', 'top')
    bottom = text(f'-{el:g} deg', 'bottom')
    if marker is not None:
        lines = status_lines(angles, minimum_label, preview_labels)
        draw_status(pixels, lines, preview_labels, x+15, y-10, target_color,
                    detected=box is not None, avoid=(left[0], top[1], right[2], bottom[3]))
    else:
        lines = status_lines(None, minimum_label, preview_labels)
        draw_status(pixels, lines, preview_labels, 8, 8, yellow, detected=box is not None)
    return rows.tobytes()


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-config', required=True)
    parser.add_argument('--yolo-model')
    parser.add_argument('--yolo-python')
    parser.add_argument('--yolo-settings', type=json.loads)
    parser.add_argument('--yolo-output')
    args = parser.parse_args()
    if args.yolo_model and not (args.yolo_python and args.yolo_settings and args.yolo_output):
        parser.error('--yolo-model requires --yolo-python, --yolo-settings and --yolo-output')
    camera = CameraModel(load_camera_config(args.camera_config), view='video')
    seeker_camera = CameraModel(camera.config, view='seeker')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('camera_fov_overlay')
    output = node.create_publisher(Image, '/sim/camera/up/image_fov', qos_profile_sensor_data)
    seeker_output = (node.create_publisher(Image, '/sim/camera/up/image_seeker', qos_profile_sensor_data)
                     if args.yolo_model else None)

    minimum = MinimumDistance()
    from px4_msgs.msg import VehicleControlMode
    node.create_subscription(VehicleControlMode, '/fmu/out/vehicle_control_mode', minimum.modes.append, qos_profile_sensor_data)

    worker = records = writer = None
    results = {}
    generation = None
    last_frame = last_narrow = None
    last_detection = last_delta = None
    preview_state = {'state': 'starting'}
    rates = {}
    dropped = 0
    shown_state = 'starting'

    def sample_rate(name, stamp, wall=None):
        wall = time.monotonic_ns() if wall is None else wall
        count, first_sim, _, first_wall, _ = rates.get(name, (0, stamp, stamp, wall, wall))
        rates[name] = count+1, first_sim, stamp, first_wall, wall

    def publish(msg, snapshot, inference=None, seeker_frame=None):
        nonlocal last_detection, last_delta
        marker = target_marker(snapshot, camera, 'target_drone') if snapshot else None
        box = None
        labels = ()
        row = None
        if inference is not None:
            local_box, elapsed, error, speed, started, finished, submitted = inference
            ref = marker[1] if marker else (None, None)
            center = angles = delta = (None, None)
            reason = 'inference_error' if error else 'no_detection'
            truth_pixel = marker[0] if marker else None
            local_truth = map_pixel(truth_pixel, camera, seeker_camera) if truth_pixel is not None else None
            truth_in_roi = (local_truth is not None and 0 <= local_truth[0] < seeker_camera.width
                            and 0 <= local_truth[1] < seeker_camera.height)
            if seeker_frame is None:
                reason = 'seeker_frame_unavailable'
            if seeker_frame is not None and marker and not truth_in_roi and not error:
                reason = 'truth_outside_seeker'
            if local_box is not None:
                x0, y0, x1, y1, confidence = local_box
                center = ((x0+x1)/2, (y0+y1)/2)
                angles = pixel_angles(*seeker_intrinsics, *center)
                box = (*map_pixel((x0, y0), seeker_camera, camera),
                       *map_pixel((x1, y1), seeker_camera, camera), confidence)
                center = map_pixel(center, seeker_camera, camera)
                if truth_in_roi:
                    delta = tuple(a-b for a, b in zip(angles, ref))
                    last_delta = delta
                    reason = 'matched'
                elif marker is None:
                    reason = 'truth_unavailable'
                last_detection = f"{preview_state.get('class_name', 'YOLO')} conf {confidence:.2f}"
            else:
                confidence = None
            labels = yolo_status_lines(last_detection, last_delta, detected=local_box is not None,
                                       matched=reason == 'matched')
            if preview_state['state'] != 'ready':
                labels = (f"YOLO: {preview_state['state']}", 'dAz: --', 'dEl: --')
            stamp = stamp_ns(msg)
            truth_stamp = stamp_ns(snapshot) if snapshot else None
            pixel = marker[0] if marker and marker[0] is not None else (None, None)
            row = (stamp, truth_stamp, truth_stamp-stamp if snapshot else None,
                   snapshot.run_id if snapshot else None, snapshot.epoch if snapshot else None,
                   *center, *pixel, confidence, *angles, *ref, *delta, reason, error, elapsed,
                   dropped+matcher.evicted, (started-submitted)/1e6 if started else None,
                   *((speed or {}).get(stage) for stage in WORKER_TIMINGS), finished,
                   (submitted-seeker_frame.received_ns)/1e6 if seeker_frame and submitted else None,
                   (finished-seeker_frame.received_ns)/1e6 if seeker_frame and finished else None)
        minimum_label = minimum.label()
        try:
            data = annotate(msg, camera, marker, minimum_label, box, labels)
        except ValueError as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=5.)
            return
        result = Image()
        result.header = msg.header
        result.height, result.width = msg.height, msg.width
        result.encoding, result.is_bigendian, result.step = msg.encoding, msg.is_bigendian, msg.step
        result.data = data
        output.publish(result)
        if row is not None:
            sample_rate('wide_published', stamp_ns(msg))
            if seeker_frame is not None:
                seeker = Image()
                seeker.header = msg.header
                seeker.width, seeker.height = seeker_camera.width, seeker_camera.height
                seeker.encoding, seeker.step = 'rgb8', seeker.width*3
                seeker.data = seeker_preview(seeker_frame.rgb, seeker_camera, local_box, local_truth,
                                             marker[1] if marker else None, minimum_label, labels)
                seeker_output.publish(seeker)
                sample_rate('narrow_published', stamp_ns(seeker))
            writer.writerow(row)

    from bearing_only_guidance_msgs.msg import TruthSnapshot
    from gz.transport import Node as GzNode
    from gz.msgs.image_pb2 import Image as GzImage, RGB_INT8
    matcher, lock = Matcher(), threading.Lock()
    def truth(msg):
        with lock:
            was_active = minimum.active
            minimum.update(msg, 'target_drone')
            before = matcher.generation
            matcher.add_truth(msg)
            if worker and matcher.generation != before:
                worker.reset()
        if was_active and not minimum.active and minimum.closest is not None:
            node.get_logger().info(minimum.summary())
    node.create_subscription(TruthSnapshot, '/sim/truth/snapshot', truth, 10)
    def on_seeker_image(source):
        nonlocal last_narrow
        received_ns = time.monotonic_ns()
        if source.pixel_format_type != RGB_INT8:
            node.get_logger().warning('Gazebo overlay requires RGB_INT8', throttle_duration_sec=5.)
            return
        try:
            frame = SeekerFrame.from_gazebo(source, seeker_camera, received_ns)
        except ValueError as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=5.)
            return
        with lock:
            key = matcher.generation, frame.stamp
            if key == last_narrow:
                return
            last_narrow = key
            sample_rate('narrow_received', frame.stamp, frame.received_ns)
            matcher.seeker_images.append(frame)
            if worker is not None:
                worker.submit(key, (frame.rgb, seeker_camera.width, seeker_camera.height))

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
        stamp = stamp_ns(msg)
        with lock:
            if stamp != matcher.last_image:
                sample_rate('wide_received', stamp)
                before = matcher.generation
                matcher.add_image(msg, time.monotonic())
                if worker and matcher.generation != before:
                    worker.reset()
    transport = GzNode()
    if not transport.subscribe(GzImage, camera.config['gz_image_topic'], on_image):
        raise RuntimeError('Gazebo image subscription failed')
    seeker_topic = seeker_image_topic(camera.config)
    if args.yolo_model and not transport.subscribe(GzImage, seeker_topic, on_seeker_image):
        raise RuntimeError('Gazebo seeker image subscription failed')
    def flush():
        nonlocal generation, last_frame, dropped, last_detection, last_delta, shown_state
        now = time.monotonic()
        state = preview_state['state']
        if state != shown_state:
            if state != 'ready':
                last_detection = last_delta = None
            shown_state = state
        with lock:
            if worker and matcher.image_arrival is not None and now-matcher.image_arrival > .5:
                matcher.reset()
                worker.reset()
            if generation != matcher.generation:
                generation = matcher.generation
                results.clear()
                last_frame = last_detection = last_delta = None
            if worker:
                for key, *result in worker.take_results():
                    if key[0] == generation and not result[2]:
                        sample_rate('inference_completed', key[1], result[5])
                    if key[0] != generation or (last_frame is not None and key[1] <= last_frame):
                        dropped += 1
                        continue
                    results[key] = result
                while len(results) > 32:
                    del results[next(iter(results))]
                    dropped += 1
            ready = matcher.ready(now, match_seeker=bool(worker),
                                  inference_results=results if worker and preview_state['state'] in ('starting', 'ready') else None)
        for image, snapshot, seeker_frame in ready:
            stamp = stamp_ns(image)
            if worker:
                inference = results.pop((generation, stamp), None)
                if inference is None:
                    state = preview_state['state']
                    error = ('inference result unavailable' if state == 'ready' else state) if seeker_frame else None
                    inference = None, None, error, None, None, None, None
                publish(image, snapshot, inference, seeker_frame)
            else:
                publish(image, snapshot)
            last_frame = stamp
    node.create_timer(.001, flush)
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
        if args.yolo_model:
            seeker_intrinsics = (seeker_camera.fx, seeker_camera.fy,
                                 seeker_camera.width/2, seeker_camera.height/2)
            directory = Path(args.yolo_output)
            with Path(args.yolo_model).open('rb') as weights:
                digest = hashlib.file_digest(weights, 'sha256').hexdigest()
            records = (directory/'yolo_angles.csv').open('w', newline='', buffering=1)
            writer = csv.writer(records)
            writer.writerow(('image_ns', 'truth_ns', 'truth_minus_image_ns', 'run_id', 'epoch',
                             'yolo_u_px', 'yolo_v_px', 'truth_u_px', 'truth_v_px', 'confidence',
                             'yolo_az_deg', 'yolo_el_deg', 'truth_az_deg', 'truth_el_deg',
                             'delta_az_deg', 'delta_el_deg', 'reason', 'error',
                             'worker_roundtrip_ms', 'superseded_frames', 'queue_wait_ms',
                             *WORKER_TIMINGS.values(), 'inference_finished_ns',
                             'receive_to_submit_ms', 'receive_to_result_ms'))

            def status(state, *, info=None, error=None):
                nonlocal preview_state
                preview_state = dict(state=state, class_name=info['class_name'] if info else None,
                                     error=error, monotonic_ns=time.monotonic_ns())
                if state == 'ready':
                    (directory/'yolo.resolved.json').write_text(json.dumps({
                        'model': args.yolo_model, 'model_sha256': digest, 'python': args.yolo_python,
                        'input_fov': 'seeker_fov', 'input_fov_deg': reference,
                        'input_width_px': seeker_camera.width, 'input_height_px': seeker_camera.height,
                        'input_intrinsics_px': dict(zip(('fx', 'fy', 'cx', 'cy'), seeker_intrinsics)),
                        **info
                    }, indent=2)+'\n')
                    node.get_logger().info(f"YOLO preview ready on {info['gpu']}")
                else:
                    node.get_logger().warning(f'YOLO preview {state}: {error}')
                temporary = directory/'yolo.status.tmp'
                temporary.write_text(json.dumps(preview_state, indent=2)+'\n')
                temporary.replace(directory/'yolo.status.json')

            worker = PreviewWorker(lambda stop: Predictor(args.yolo_python, args.yolo_model,
                                   seeker_camera.width, seeker_camera.height, args.yolo_settings, stop), status)
        while rclpy.ok() and not stopped:
            rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        transport.unsubscribe(camera.config['gz_image_topic'])
        if args.yolo_model:
            transport.unsubscribe(seeker_topic)
        if worker:
            worker.close()
        if records:
            records.close()
            def measured(count, first_sim, last_sim, first_wall, last_wall):
                return dict(count=count,
                            sim_hz=(count-1)*1e9/(last_sim-first_sim) if last_sim > first_sim else None,
                            wall_hz=(count-1)*1e9/(last_wall-first_wall) if last_wall > first_wall else None)
            summarize_preview(directory, dropped+matcher.evicted, dict(
                worker_counts=dict(worker.counts) if worker else {},
                rates={name: measured(*samples) for name, samples in rates.items()},
                preview_state=preview_state['state']))
        if minimum.active:
            node.get_logger().info(minimum.summary())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
