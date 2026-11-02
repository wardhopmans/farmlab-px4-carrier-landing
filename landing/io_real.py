"""The vehicle's camera on hardware: a V4L2 webcam (the lab C920) into the same on_frame
callback the simulated camera feeds, so the mission does not know which it has.

Structural settings only, applied at start (docs/decisions.md): automatic exposure with the
frame-rate drop disabled, autofocus off at infinity, 50 Hz flicker filter. No hand-set
exposure or gain - the camera must stay a general camera. CAM_DEV is a V4L2 index or, for a
bench test, a video file. Detections carry the capture time; the attitude is paired with
them in the mission exactly as for the simulated camera. REC=file.mjpeg records the camera's
own JPEG frames as they arrive, written by a worker thread behind a queue so the detector
never waits for the disk: no decode and no encode, every frame kept, nothing drawn. The
detections are drawn afterwards by tools/draw_rec.py from the recording and the run's CSV.
REC_DRAW=1 instead draws them live and encodes an .avi (the showcase mode), which decodes
and re-encodes every frame on another core and in flight c1 cost the detector every other
frame. The camera hands over its JPEG bytes as sent and the detector decodes them straight
to grey: half the cost of decoding colour and converting, which on the Pi 4 was the
difference between keeping up with 30 frames a second and catching every other one.
"""
import atexit, os, queue, subprocess, threading, time
import cv2

_FLAGS = ['auto_exposure=3', 'exposure_dynamic_framerate=0', 'power_line_frequency=1',
          'focus_automatic_continuous=0', 'focus_absolute=0']


class Camera:
    def __init__(self, width, height, on_frame, dev=None):
        dev = os.environ.get('CAM_DEV', '0') if dev is None else dev
        self.on_frame, self.lock = on_frame, threading.Lock()
        self.det, self.det_t, self.n_frames = None, -1.0, 0
        if str(dev).isdigit():
            for f in _FLAGS:                                   # a flag the unit lacks is skipped, not fatal
                subprocess.run(['v4l2-ctl', '-d', f'/dev/video{dev}', '-c', f], capture_output=True)
            self.cap = cv2.VideoCapture(int(dev), cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width); self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)         # the JPEG bytes as sent; decoded to grey by the detector
        else:
            self.cap = cv2.VideoCapture(str(dev))          # a bench test from a file: paced at 30 fps like a camera
        if not self.cap.isOpened():
            raise RuntimeError(f'camera {dev} did not open')
        self.rec, self.stop, self.paced = None, False, not str(dev).isdigit()
        self.thread = threading.Thread(target=self._loop, daemon=True); self.thread.start()
        atexit.register(self.close)

    def close(self):
        """Stop capturing and finish the recording; safe to call twice."""
        self.stop = True; self.thread.join(timeout=2.0)
        if self.rec is not None:
            self.q.put(None); self.writer.join(timeout=5.0)
            (self.rec.release if self.draw else self.rec.close)(); self.rec = None
            if self.dropped:
                print(f'[camera] recording dropped {self.dropped} frames (disk behind the camera)', flush=True)

    def _encode(self):
        """The recorder's thread, off the detection loop: the JPEG bytes as sent, or (REC_DRAW=1) decoded, drawn, re-encoded."""
        while (job := self.q.get()) is not None:
            frame, det = job
            if not self.draw:
                self.rec.write(frame.tobytes() if frame.ndim != 3 else cv2.imencode('.jpg', frame)[1].tobytes())
                continue
            frame = self._colour(frame)                       # the recorder decodes its own colour copy, off the detector
            for i, (u, v, s, *_) in (det or {}).items():
                c = (int(frame.shape[1] / 2 + u), int(frame.shape[0] / 2 + v))
                cv2.circle(frame, c, int(s / 2), (0, 255, 0), 2)
                cv2.putText(frame, str(i), c, cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
            self.rec.write(frame)

    @staticmethod
    def _grey(b):
        """A frame as the capture returned it: raw JPEG bytes from the camera, or a decoded image from a file."""
        # a decoded image has three channels; anything else is the JPEG byte buffer, which
        # OpenCV hands over flat on some versions and as a 1 x N or N x 1 array on others
        return cv2.cvtColor(b, cv2.COLOR_BGR2GRAY) if b.ndim == 3 else cv2.imdecode(b.reshape(-1), cv2.IMREAD_GRAYSCALE)

    @staticmethod
    def _colour(b):
        return b if b.ndim == 3 else cv2.imdecode(b.reshape(-1), cv2.IMREAD_COLOR)

    def _loop(self):
        while not self.stop:
            ok, frame = self.cap.read()
            if not ok or frame is None or frame.size < 100:
                time.sleep(0.05); continue
            if self.paced:
                time.sleep(1 / 30)
            t = time.time()
            try:
                det = self.on_frame(self._grey(frame), t)
            except cv2.error as err:                           # one bad frame must not end the camera thread
                if not getattr(self, '_warned', False):
                    print(f'[camera] frame rejected: {str(err).splitlines()[-1][:80]}', flush=True); self._warned = True
                continue
            with self.lock:
                self.n_frames += 1
                if det:
                    self.det, self.det_t = det, t
            if os.environ.get('REC'):
                if self.rec is None:
                    self.draw, self.dropped = os.environ.get('REC_DRAW', '0') == '1', 0
                    if self.draw:
                        h, w = self._colour(frame).shape[:2]
                        self.rec = cv2.VideoWriter(os.environ['REC'], cv2.VideoWriter_fourcc(*'MJPG'), 15, (w, h))
                    else:
                        self.rec = open(os.environ['REC'], 'wb')
                    self.q = queue.Queue(maxsize=8 if self.draw else 64)   # 64 JPEG frames is ~6 MB, two seconds of a stalled disk
                    self.writer = threading.Thread(target=self._encode, daemon=True); self.writer.start()
                try:
                    self.q.put_nowait((frame, det))           # a full queue drops this frame from the video only
                except queue.Full:
                    self.dropped += 1

    def latest_detection(self):
        with self.lock:
            return self.det, self.det_t

    def sim_time(self):
        """Wall time: on hardware the clock the detections are stamped with."""
        return time.time()
