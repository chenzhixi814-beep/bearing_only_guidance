"""GPU subprocess for the display-only camera preview."""

from collections import Counter, deque
import json
import os
import select
from pathlib import Path
import socket
import struct
import subprocess
import sys
import time
import threading


IMAGE = struct.Struct('!III')


def load_config(path, *, model_override='', python_override=''):
    import yaml

    path = Path(path).expanduser().resolve()
    config = yaml.safe_load(path.read_text())
    fields = {'model', 'python', 'device', 'imgsz', 'confidence', 'target_class'}
    if not isinstance(config, dict) or not fields <= config.keys() <= fields | {'fp16'}:
        raise ValueError(f'{path}: expected fields {", ".join(sorted(fields))}')

    def resolve_path(value, name):
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f'{path}: {name} must be a file path')
        return path.parent / Path(value).expanduser()

    model = resolve_path(model_override or config['model'], 'model').resolve()
    # Retain the virtualenv link rather than resolving it to the base interpreter.
    python = resolve_path(python_override or config['python'], 'python')
    if not model.is_file() or model.suffix.lower() != '.pt':
        raise ValueError(f'{path}: expected an existing Ultralytics .pt file: {model}')
    if not python.is_file() or not os.access(python, os.X_OK):
        raise ValueError(f'{path}: YOLO interpreter is not executable: {python}')
    device, imgsz, confidence, target_class = (
        config[key] for key in ('device', 'imgsz', 'confidence', 'target_class'))
    if type(device) is not int or device < 0:
        raise ValueError(f'{path}: device must be a nonnegative CUDA index')
    if imgsz is not None and (type(imgsz) is not int or imgsz <= 0):
        raise ValueError(f'{path}: imgsz must be null or a positive integer')
    if type(confidence) not in (int, float) or not 0 <= confidence <= 1:
        raise ValueError(f'{path}: confidence must be in [0, 1]')
    if not (target_class is None or type(target_class) is int and target_class >= 0
            or isinstance(target_class, str) and target_class.strip()):
        raise ValueError(f'{path}: target_class must be null, a class name or a nonnegative ID')
    fp16 = config.get('fp16', False)
    if type(fp16) is not bool:
        raise ValueError(f'{path}: fp16 must be true or false')
    return str(model), str(python), dict(device=device, imgsz=imgsz, conf=confidence,
                                        target_class=target_class, fp16=fp16)


def select_class(names, target_class):
    if target_class is None:
        matches = list(names) if len(names) == 1 else []
    elif isinstance(target_class, str):
        matches = [index for index, name in names.items() if name == target_class]
    else:
        matches = [target_class] if target_class in names else []
    if len(matches) != 1:
        raise ValueError(f'Set target_class to one name or ID from the model classes: {names}')
    return matches[0]


def align_input_size(size, stride):
    return [((dimension+stride-1)//stride)*stride for dimension in size]


class Predictor:
    def __init__(self, python, model, width, height, settings, stop=None):
        self.sock, child = socket.socketpair()
        try:
            with child:
                self.process = subprocess.Popen(
                    [python, '-E', str(Path(__file__).resolve()), str(child.fileno()), model,
                     str(width), str(height), json.dumps(settings)],
                    pass_fds=(child.fileno(),), start_new_session=True,
                )
        except BaseException:
            self.sock.close()
            raise
        self.reader = self.sock.makefile('rb')
        try:
            deadline = time.monotonic() + 30
            while not select.select([self.sock], [], [], .1)[0]:
                if stop is not None and stop.is_set():
                    raise RuntimeError('YOLO preview stopping')
                if time.monotonic() >= deadline:
                    raise TimeoutError('YOLO worker startup timed out')
            self.sock.settimeout(2)
            self.info = self._response()['ready']
        except BaseException:
            self.close()
            raise

    def _response(self):
        line = self.reader.readline(4096)
        if not line:
            raise RuntimeError('YOLO worker closed its connection')
        result = json.loads(line)
        if 'error' in result:
            raise RuntimeError(result['error'])
        return result

    def predict(self, rgb, width, height):
        try:
            start = time.monotonic_ns()
            self.sock.sendall(IMAGE.pack(width, height, width*3))
            self.sock.sendall(rgb)
            sent = time.monotonic_ns()
            result = self._response()
            finished = time.monotonic_ns()
            speed = dict(result.get('speed') or {}, socket_send=(sent-start)/1e6)
            return result.get('box'), (finished-start)/1e6, result.get('frame_error'), speed
        except (OSError, ValueError, RuntimeError) as exc:
            try:
                self.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            raise RuntimeError(f'YOLO worker failed: {exc}') from exc

    def close(self):
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.reader.close()
        self.sock.close()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()



class PreviewWorker:
    """Own the predictor in a background thread and keep a bounded input queue."""

    def __init__(self, factory, on_status, capacity=8):
        self.factory = factory
        self.on_status = on_status
        self.capacity = capacity
        self.condition = threading.Condition()
        self.pending = deque()
        self.results = deque(maxlen=32)
        self.counts = Counter()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, name='yolo-preview')
        self.thread.start()

    def reset(self):
        with self.condition:
            self.counts['reset_discarded'] += len(self.pending)
            self.pending.clear()

    def submit(self, key, frame):
        with self.condition:
            if len(self.pending) == self.capacity:
                self.pending.popleft()
                self.counts['queue_overflow'] += 1
            if self.stop.is_set() or not self.thread.is_alive():
                self.counts['unavailable'] += 1
                return
            self.pending.append((key, frame, time.monotonic_ns()))
            self.counts['submitted'] += 1
            self.counts['max_queue_depth'] = max(self.counts['max_queue_depth'], len(self.pending))
            self.condition.notify()

    def take_results(self):
        with self.condition:
            results = list(self.results)
            self.results.clear()
        return results

    def run(self):
        failures = 0
        while not self.stop.is_set():
            predictor = None
            try:
                predictor = self.factory(self.stop)
                self.on_status('ready', info=predictor.info)
                with self.condition:
                    if failures:
                        self.counts['recovery_discarded'] += max(0, len(self.pending)-1)
                        while len(self.pending) > 1:
                            self.pending.popleft()
                while not self.stop.is_set():
                    with self.condition:
                        self.condition.wait_for(lambda: self.pending or self.stop.is_set())
                        if self.stop.is_set():
                            break
                        key, (rgb, width, height), submitted = self.pending.popleft()
                    started = time.monotonic_ns()
                    try:
                        box, elapsed, error, speed = predictor.predict(rgb, width, height)
                    except RuntimeError as exc:
                        with self.condition:
                            self.counts['communication_errors'] += 1
                            self.results.append((key, None, None, str(exc), None,
                                                 started, time.monotonic_ns(), submitted))
                        raise
                    with self.condition:
                        self.counts['frame_errors' if error else 'completed'] += 1
                        self.results.append((key, box, elapsed, error, speed,
                                             started, time.monotonic_ns(), submitted))
                    if not error:
                        failures = 0
            except (OSError, RuntimeError, ValueError, KeyError) as exc:
                if self.stop.is_set():
                    break
                failures += 1
                self.on_status('failed' if failures >= 4 else 'recovering', error=str(exc))
                if failures >= 4:
                    break
            finally:
                if predictor is not None:
                    predictor.close()
            if not self.stop.is_set():
                self.stop.wait(min(.5 * 2**(failures-1), 2.))

    def close(self):
        self.stop.set()
        with self.condition:
            self.counts['shutdown_discarded'] += len(self.pending)
            self.pending.clear()
            self.condition.notify()
        self.thread.join()

def worker(fd, path, width, height, config):
    with socket.socket(fileno=fd) as sock, sock.makefile('rb') as reader:
        def reply(**values):
            sock.sendall((json.dumps(values, allow_nan=False)+'\n').encode())

        try:
            import numpy as np
            import torch
            import ultralytics
            from ultralytics import YOLO

            device = config['device']
            if device >= torch.cuda.device_count():
                raise RuntimeError(f'CUDA device {device} is unavailable in the YOLO interpreter')
            model = YOLO(path)
            if model.task != 'detect':
                raise ValueError(f'YOLO preview requires a detection model, got {model.task!r}')
            class_id = select_class(model.names, config['target_class'])
            requested_size = [height, width] if config['imgsz'] is None else [config['imgsz']]*2
            checkpoint_stride = getattr(model.model, 'stride', None)
            # Ultralytics' PyTorch backend uses a minimum stride of 32.
            model_stride = max(32, int(checkpoint_stride.max())) if checkpoint_stride is not None else 32
            settings = dict(device=device, conf=config['conf'], classes=[class_id],
                            imgsz=align_input_size(requested_size, model_stride), max_det=1,
                            save=False, verbose=False)
            if config.get('fp16'):
                settings['quantize'] = 16
            model.predict(np.zeros((height, width, 3), dtype=np.uint8), **settings)
            if model.predictor.device.type != 'cuda':
                raise RuntimeError('YOLO predictor did not initialize on CUDA')
            reply(ready=dict(gpu=torch.cuda.get_device_name(model.predictor.device),
                             torch=torch.__version__, ultralytics=ultralytics.__version__,
                             class_id=class_id, class_name=model.names[class_id], settings=settings,
                             requested_imgsz=requested_size, model_stride=model_stride,
                             network_imgsz=list(model.predictor.imgsz)))
        except Exception as exc:
            reply(error=f'YOLO initialization failed: {exc}')
            return

        while header := reader.read(IMAGE.size):
            if len(header) != IMAGE.size:
                return
            w, h, stride = IMAGE.unpack(header)
            if (w, h) != (width, height) or not width*3 <= stride <= width*3+4096:
                reply(error='Unexpected YOLO image dimensions or stride')
                return
            reading = time.monotonic_ns()
            raw = reader.read(stride*h)
            received = time.monotonic_ns()
            if len(raw) != stride*h:
                return
            rgb = np.frombuffer(raw, np.uint8).reshape(h, stride)[:, :w*3].reshape(h, w, 3)
            try:
                bgr = np.ascontiguousarray(rgb[:, :, ::-1])
                converted = time.monotonic_ns()
                result = model.predict(bgr, **settings)[0]
                boxes = result.boxes
                box = [*boxes.xyxy[0].tolist(), boxes.conf[0].item()] if len(boxes) else None
                reply(box=box, speed=dict(result.speed, worker_receive=(received-reading)/1e6,
                                          rgb_to_bgr=(converted-received)/1e6))
            except Exception as exc:
                reply(frame_error=str(exc))


if __name__ == '__main__':
    _, fd, path, width, height, config = sys.argv
    try:
        worker(int(fd), path, int(width), int(height), json.loads(config))
    except (BrokenPipeError, ConnectionResetError):
        # The camera can shut down while the worker is finishing a frame.
        pass
