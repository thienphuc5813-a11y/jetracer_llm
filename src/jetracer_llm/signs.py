"""Traffic sign / light detector (YOLOv8 exported to ONNX, or a TensorRT engine built from it).

numpy + OpenCV, Python 3.6+. The network is trained on a laptop / Colab with tools/train_signs.py.
Runtime backends, tried in this order with backend='auto':
  trt  : TensorRT engine (.engine) - JetPack's tensorrt module, GPU buffers from torch
  ort  : onnxruntime (.onnx)
  cv2  : cv2.dnn (.onnx) - OpenCV >= ~4.5.4 for YOLOv8; CPU only, slow on the Nano
AsyncDetector runs the network in its own thread on the newest frame, so the control loop
never waits for it; every result carries the capture time of the frame it was computed on.
"""
from __future__ import division
import threading
import time
import numpy as np
import cv2

# class order MUST match the dataset yaml used for training (tools/signs.yaml)
CLASSES = ('stop', 'speed_limit', 'turn_left', 'turn_right', 'go_straight', 'no_entry', 'pedestrian',
           'light_red', 'light_yellow', 'light_green')


def letterbox(img, size):
    """Resize keeping the aspect ratio, pad to size x size with grey. Returns (img, scale, (pad_x, pad_y))."""
    h, w = img.shape[:2]
    s = min(size / h, size / w)
    nh, nw = int(round(h * s)), int(round(w * s))
    px, py = (size - nw) // 2, (size - nh) // 2
    out = np.full((size, size, 3), 114, np.uint8)
    out[py:py + nh, px:px + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return out, s, (px, py)


def nms(boxes, scores, iou):
    """Greedy non-maximum suppression; boxes Nx4 (x1, y1, x2, y2). Returns kept indices."""
    order = np.argsort(-scores)
    keep = []
    area = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    while order.size:
        i = order[0]
        keep.append(int(i))
        xx1 = np.maximum(boxes[i, 0], boxes[order[1:], 0])
        yy1 = np.maximum(boxes[i, 1], boxes[order[1:], 1])
        xx2 = np.minimum(boxes[i, 2], boxes[order[1:], 2])
        yy2 = np.minimum(boxes[i, 3], boxes[order[1:], 3])
        inter = np.maximum(0, xx2 - xx1) * np.maximum(0, yy2 - yy1)
        o = inter / np.maximum(1e-9, area[i] + area[order[1:]] - inter)
        order = order[1:][o <= iou]
    return keep


def decode(out, scale, pad, shape, conf=0.4, iou=0.5, names=CLASSES):
    """YOLOv8 head output (1, 4 + nc, N) or (1, N, 4 + nc) -> list of dict(name, cls, score, box).
    box = (x1, y1, x2, y2) in pixels of the ORIGINAL image of `shape` (h, w)."""
    a = np.asarray(out, dtype=np.float32)
    a = a.reshape(a.shape[-2], a.shape[-1]) if a.ndim == 3 else a
    nc = len(names)
    if a.shape[0] == 4 + nc and a.shape[1] != 4 + nc:
        a = a.T                                       # -> N x (4 + nc)
    if a.shape[1] != 4 + nc:
        raise ValueError('model output %s does not fit %d classes: wrong names list?' % (a.shape, nc))
    cls = a[:, 4:].argmax(1)
    sc = a[np.arange(len(a)), 4 + cls]
    m = sc >= conf
    a, cls, sc = a[m], cls[m], sc[m]
    if not len(a):
        return []
    cx, cy, w, h = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    b = np.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], 1)
    b[:, [0, 2]] = (b[:, [0, 2]] - pad[0]) / scale
    b[:, [1, 3]] = (b[:, [1, 3]] - pad[1]) / scale
    b[:, [0, 2]] = b[:, [0, 2]].clip(0, shape[1])
    b[:, [1, 3]] = b[:, [1, 3]].clip(0, shape[0])
    out = []
    for c in np.unique(cls):                          # per-class NMS: a light and a sign may overlap
        k = np.where(cls == c)[0]
        for i in nms(b[k], sc[k], iou):
            j = k[i]
            out.append(dict(name=names[int(c)], cls=int(c), score=float(sc[j]), box=tuple(float(v) for v in b[j])))
    return sorted(out, key=lambda d: -d['score'])


class _TRT(object):
    def __init__(self, path):
        import tensorrt as trt
        import torch
        self.torch = torch
        logger = trt.Logger(trt.Logger.WARNING)
        with open(path, 'rb') as f, trt.Runtime(logger) as rt:
            self.engine = rt.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError('cannot load %s: built with another TensorRT version? rebuild it ON this car' % path)
        self.ctx = self.engine.create_execution_context()
        self.bufs, self.inp, self.outs = [], None, []
        for i in range(self.engine.num_bindings):         # TensorRT 8.x (JetPack 4.6) API
            shape = tuple(self.engine.get_binding_shape(i))
            t = torch.empty(shape, dtype=torch.float32, device='cuda')
            self.bufs.append(t)
            if self.engine.binding_is_input(i):
                self.inp = t
            else:
                self.outs.append(t)

    def __call__(self, blob):
        self.inp.copy_(self.torch.from_numpy(blob))
        self.ctx.execute_v2([int(t.data_ptr()) for t in self.bufs])
        return self.outs[0].cpu().numpy()


class _ORT(object):
    def __init__(self, path):
        import onnxruntime as ort
        prov = [p for p in ('TensorrtExecutionProvider', 'CUDAExecutionProvider', 'CPUExecutionProvider')
                if p in ort.get_available_providers()]
        self.s = ort.InferenceSession(path, providers=prov)
        self.name = self.s.get_inputs()[0].name

    def __call__(self, blob):
        return self.s.run(None, {self.name: blob})[0]


class _CV(object):
    def __init__(self, path):
        self.net = cv2.dnn.readNetFromONNX(path)

    def __call__(self, blob):
        self.net.setInput(blob)
        return self.net.forward()


def load_backend(path, backend='auto'):
    order = {'auto': ('trt', 'ort', 'cv2') if path.endswith('.engine') else ('ort', 'cv2'),
             'trt': ('trt',), 'ort': ('ort',), 'cv2': ('cv2',)}[backend]
    errors = []
    for b in order:
        try:
            return b, {'trt': _TRT, 'ort': _ORT, 'cv2': _CV}[b](path)
        except Exception as e:
            errors.append('%s: %s' % (b, e))
    raise RuntimeError('no backend could load %s\n  ' % path + '\n  '.join(errors))


class Detector(object):
    """detect(bgr) -> list of detections. undistort: path of a remap_balance_*.npz from
    tools/calib_fisheye.py, applied before the network (signs at the image rim are strongly bent)."""

    def __init__(self, model, imgsz=320, conf=0.4, iou=0.5, names=CLASSES, backend='auto', undistort=None):
        self.kind, self.run = load_backend(model, backend)
        self.imgsz, self.conf, self.iou, self.names = imgsz, conf, iou, tuple(names)
        self.maps = None
        if undistort:
            z = np.load(undistort)
            self.maps = (z['map1'], z['map2'])

    def prepare(self, bgr):
        if self.maps is not None:
            if self.maps[0].shape[:2] != bgr.shape[:2]:
                raise ValueError('undistort maps are %s, frame is %s: calibrate at the capture size'
                                 % (self.maps[0].shape[:2], bgr.shape[:2]))
            bgr = cv2.remap(bgr, self.maps[0], self.maps[1], cv2.INTER_LINEAR)
        return bgr

    def detect(self, bgr):
        img = self.prepare(bgr)
        lb, s, pad = letterbox(img, self.imgsz)
        blob = np.ascontiguousarray(lb[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
        return decode(self.run(blob), s, pad, img.shape[:2], self.conf, self.iou, self.names)


class AsyncDetector(object):
    """Runs a Detector in a background thread on the newest submitted frame.
    latest() -> (detections, capture time of their frame, inference seconds) or None."""

    def __init__(self, detector):
        self.det = detector
        self.cond = threading.Condition()
        self.frame = self.result = None
        self.on = True
        self.n = 0
        self.th = threading.Thread(target=self._run)
        self.th.daemon = True
        self.th.start()

    def submit(self, bgr, t):
        with self.cond:
            self.frame = (bgr, t)                     # an older unprocessed frame is simply replaced
            self.cond.notify()

    def _run(self):
        while True:
            with self.cond:
                while self.on and self.frame is None:
                    self.cond.wait(0.5)
                if not self.on:
                    return
                (bgr, t), self.frame = self.frame, None
            t0 = time.monotonic()
            try:
                d = self.det.detect(bgr)
            except Exception as e:                    # never kill the thread silently
                d = [dict(name='ERROR', cls=-1, score=0.0, box=(0, 0, 0, 0), error=str(e))]
            with self.cond:
                self.result, self.n = (d, t, time.monotonic() - t0), self.n + 1

    def latest(self):
        with self.cond:
            return self.result

    def close(self):
        with self.cond:
            self.on = False
            self.cond.notify()
        self.th.join(1.0)
