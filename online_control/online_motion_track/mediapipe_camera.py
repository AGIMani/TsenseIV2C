"""Local V4L2 owner. Only the child loads OpenCV and the selected inference runtime."""
import base64
from contextlib import contextmanager
import importlib.util
import json
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / 'hand_landmarker.task'
CAMERA_LIB = Path(sys.prefix) / 'share' / 'mediapipe-camera'


CAMERA_SOURCES = {'native_mediapipe': 'mediapipe'}


def mediapipe_ready():
    if not MODEL.is_file() or not importlib.util.find_spec('cv2'):
        return False
    return (CAMERA_LIB/'mediapipe/__init__.py').is_file() or bool(importlib.util.find_spec('mediapipe'))


def cameras():
    choices = []
    for node in sorted(Path('/sys/class/video4linux').glob('video[0-9]*')):
        try:
            if not node.name[5:].isdigit() or (node/'index').read_text().strip() != '0':
                continue  # UVC metadata nodes are not image streams.
            if (Path('/dev') / node.name).is_char_device():
                choices.append(dict(id=node.name, label=(node/'name').read_text().strip()))
        except OSError:
            continue
    return choices


def observation(result, expected):
    def xyz(points):
        return [[p.x, p.y, p.z] for p in points]
    hands = [dict(label=h[0].category_name, score=h[0].score, world=xyz(world), normalized=xyz(norm))
             for h, world, norm in zip(result.handedness, result.hand_world_landmarks, result.hand_landmarks)
             if h and len(world) == len(norm) == 21]
    selected = next((i for i, h in enumerate(hands) if h['label'] == expected), -1)
    raw = dict(labels=[dict(label=h['label'], score=h['score']) for h in hands],
               world=[h['world'] for h in hands], normalized=[h['normalized'] for h in hands])
    return (hands[selected] if selected >= 0 else None), raw, selected


@contextmanager
def recognizer(config):
    import cv2
    if CAMERA_LIB.is_dir():
        sys.path.insert(0, str(CAMERA_LIB))
    import mediapipe as mp
    vision = mp.tasks.vision
    options = vision.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(MODEL)),
        running_mode=vision.RunningMode.VIDEO, num_hands=config['hands'])
    with vision.HandLandmarker.create_from_options(options) as detector:
        def detect(frame, timestamp, expected):
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            return observation(detector.detect_for_video(image, timestamp), expected)
        yield detect


def stream_frames(channel, cap, config, stop):
    import cv2
    cv2.setNumThreads(1)
    source = config.get('source', 'mediapipe')
    ready = threading.Condition()
    latest = None
    failure = None

    def capture():
        nonlocal latest, failure
        try:
            while not stop.is_set():
                ok, frame = cap.read()
                now = time.monotonic()
                if not ok:
                    raise RuntimeError('相机已断开或读帧失败')
                # Only use a V4L2 timestamp if it belongs to this monotonic clock.
                driver = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.
                clock = 'v4l2' if 0 < driver <= now and now-driver < 60 else 'read'
                stamp = driver if clock == 'v4l2' else now
                with ready:
                    latest = (frame, stamp, time.time() - (now-stamp), clock, now)
                    ready.notify()
        except Exception as error:
            with ready:
                failure = str(error)
                ready.notify()
        finally:
            cap.release()

    with recognizer(config) as detect:
        thread = threading.Thread(target=capture, daemon=False)
        thread.start()
        previous = -1
        revision = 0
        preview_at = 0.
        while not stop.is_set():
            with ready:
                ready.wait_for(lambda: latest is not None or failure or stop.is_set(), timeout=.25)
                if failure:
                    raise RuntimeError(failure)
                if latest is None:
                    continue
                frame, stamp, wall, clock, received = latest
                latest = None
            timestamp = int(stamp * 1000)
            if timestamp <= previous:
                continue
            previous = timestamp
            revision += 1
            start = time.monotonic()
            hand, raw, selected = detect(frame, timestamp, config['side'].title())
            inference = (time.monotonic()-start)*1000
            meta = dict(source=source, event='tracking' if hand else 'no_hand',
                        capture_clock=clock, captured=stamp, received=received, capture_unix_ms=wall*1000,
                        camera_size=[frame.shape[1],frame.shape[0]], inference_ms=inference)
            packet = dict(revision=revision, hand=hand, source_metadata=meta, raw_detection=raw)
            # Deliver keypoints before any preview work. The next capture never
            # waits for the browser, the solver, or this frame's JPEG.
            channel.send(b'K' + json.dumps(packet, allow_nan=False, separators=(',', ':')).encode())
            if start-preview_at >= .045:
                preview_at = start
                ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok and jpg.size < 170000:
                    overlay = dict(revision=revision, selected=selected, normalized=raw['normalized'],
                                   labels=[h['label'] for h in raw['labels']])
                    channel.send(b'J' + json.dumps(overlay).encode() + b'\n' + jpg.tobytes())


def child(channel):
    config = json.loads(channel.recv(4096))
    stop = threading.Event()

    def watch_parent():
        try:
            channel.recv(1)
        finally:
            stop.set()
    threading.Thread(target=watch_parent, daemon=True).start()
    try:
        import cv2
        cap = cv2.VideoCapture(int(config['device'][5:]), cv2.CAP_V4L2)
        if not cap.isOpened():
            raise RuntimeError('无法打开相机，请检查设备权限或其他程序占用')
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_FPS, 60)
        # UVC needs a second buffer queued while Python retrieves the first.
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
        stream_frames(channel, cap, config, stop)
    except Exception as error:
        if not stop.is_set():
            channel.send(b'E' + str(error).encode())
    finally:
        stop.set()


class CameraRelay:
    stale_after_ms = 400

    def __init__(self, device, side, hands, filtering, *, source='mediapipe'):
        if source not in CAMERA_SOURCES.values():
            raise ValueError('未知相机识别引擎')
        if not mediapipe_ready():
            raise ValueError('本机 MediaPipe 未安装')
        self.source = source
        if device not in [c['id'] for c in cameras()] or side not in ('left','right'):
            raise ValueError('请选择本机可用的摄像头')
        if type(hands) is not int or hands not in (1, 2) or type(filtering) is not bool:
            raise ValueError('相机识别参数无效')
        self.lock = threading.Lock()
        self.filtering = filtering
        self.running = True
        self.changed = None
        self.preview = None
        self.epoch = 0
        self.packet = dict(revision=0, hand=None, source_metadata=dict(event='starting'))
        self.channel, remote = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        with remote:
            self.process = subprocess.Popen([sys.executable, '-m', __name__, str(remote.fileno())],
                cwd=ROOT, pass_fds=(remote.fileno(),), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
        self.thread = threading.Thread(target=self._receive, daemon=True, name='camera-receiver')
        self.thread.start()
        try:
            self.channel.send(json.dumps(dict(device=device, side=side, hands=hands, source=source)).encode())
        except OSError:
            self.close()
            raise

    def _receive(self):
        try:
            while self.running:
                message = self.channel.recv(200000)
                if not message:
                    raise EOFError(f'{self.source} 相机进程已退出')
                if message[:1] == b'E':
                    raise RuntimeError(message[1:].decode())
                if message[:1] == b'J':
                    header, jpg = message[1:].split(b'\n', 1)
                    self.preview = {**json.loads(header), 'jpeg':base64.b64encode(jpg).decode('ascii')}
                    continue
                self._publish(json.loads(message[1:]))
        except Exception as exc:
            self._publish(dict(revision=self.packet['revision']+1, hand=None,
                               source_metadata=dict(event='error', error=str(exc))))

    def _publish(self, packet):
        with self.lock:
            if not self.running:
                return
            if bool(packet['hand']) != bool(self.packet['hand']):
                self.epoch += 1
            self.packet = packet
            if self.changed:
                self.changed()

    def subscribe(self, token, callback):
        with self.lock:
            self.changed = callback
        def unsubscribe():
            with self.lock:
                self.changed = None
        return unsubscribe

    def latest(self, token):
        with self.lock:
            packet = self.packet
            meta = dict(packet['source_metadata'])
            age = (time.monotonic()-meta['captured'])*1000 if 'captured' in meta else None
            fresh = age is not None and 0 <= age < self.stale_after_ms
            hand = packet['hand'] if fresh else None
            meta.update(age_ms=age, tracking=bool(hand), stale=not fresh)
            return dict(packet, source=meta.get('source', 'mediapipe'), hand=hand, source_metadata=meta,
                        connected=fresh, tracking=bool(hand), age_ms=age, epoch=self.epoch,
                        mediapipe_filter_enabled=self.filtering)

    def commit_if_current(self, token, snapshot, action):
        with self.lock:
            if not self.running or snapshot['epoch'] != self.epoch:
                return False
            if snapshot['hand'] and (time.monotonic()-snapshot['source_metadata']['captured'])*1000 >= self.stale_after_ms:
                return False
            action()
            return True

    def close(self):
        with self.lock:
            self.running = False
        try:
            self.channel.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.channel.close()
        try:
            self.process.wait(timeout=.65)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.thread.join(timeout=.5)
        self.preview = None


if __name__ == '__main__':
    with socket.socket(fileno=int(sys.argv[1])) as sock:
        child(sock)
