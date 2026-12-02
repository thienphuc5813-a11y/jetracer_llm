#!/usr/bin/env python3
"""Collect training pictures for the sign / light detector. Camera only, motors are NEVER touched.

    env -u PYTHONPATH python3 tools/collect.py --out data/raw/s1_lab --hz 2 --seconds 300

Push the car by hand along the Smart City roads (or drive it with the lab notebook in ANOTHER
session - not at the same time: one camera, one owner). Saves full-width pictures (default 640x360
from the 1280x720 sensor, no squeeze), because signs at the rim are small and bent.
Vary: distance 0.3-1.5 m, left/centre/right of the road, light on/off, every sign and every
light colour, partly hidden signs, and pictures WITHOUT any sign (negatives).
"""
import argparse
import os
import sys
import threading
import time
os.environ.setdefault('OPENBLAS_CORETYPE', 'ARMV8')
import cv2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--hz', type=float, default=2.0, help='pictures per second (2 = little near-duplicates)')
    ap.add_argument('--seconds', type=float, default=300)
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=360)
    a = ap.parse_args()
    os.makedirs(a.out)                          # fails if it exists: never overwrite a session
    from jetcam.csi_camera import CSICamera
    cam = CSICamera(width=a.width, height=a.height, capture_width=1280, capture_height=720, capture_fps=30)
    lock, box = threading.Lock(), {}

    def on(change):
        with lock:
            box['f'] = change['new'].copy()
    cam.observe(on, names='value')
    cam.running = True
    n, t_end, nxt = 0, time.monotonic() + a.seconds, 0.0
    try:
        while time.monotonic() < t_end:
            now = time.monotonic()
            if now >= nxt:
                with lock:
                    f = box.get('f')
                if f is not None:
                    cv2.imwrite(os.path.join(a.out, '%s_%05d.jpg' % (os.path.basename(a.out), n)), f,
                                [int(cv2.IMWRITE_JPEG_QUALITY), 92])
                    n += 1
                    if n % 20 == 0:
                        print('%d pictures' % n)
                    nxt = now + 1.0 / a.hz
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        cam.running = False
        try:
            cam.cap.release()
        except Exception:
            pass
    print('saved %d pictures in %s' % (n, a.out))


if __name__ == '__main__':
    sys.exit(main())
