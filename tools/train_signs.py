#!/usr/bin/env python3
"""Train the sign / light detector on a laptop with a GPU or on Colab/Kaggle (NOT on the Nano).

    pip install ultralytics                     # Python >= 3.8, on the training machine only
    python tools/train_signs.py split  --labelled data/labelled --out data/yolo --val 0.2
    python tools/train_signs.py train  --data data/yolo/signs.yaml --epochs 120 --imgsz 320
    python tools/train_signs.py export --weights runs/detect/train/weights/best.pt --imgsz 320

`labelled` = pictures + YOLO txt labels with the same stem (Roboflow / CVAT / labelImg export
"YOLO"). Class ids MUST follow jetracer_llm.signs.CLASSES. split() groups pictures by collection
session (file name prefix before the last '_') so near-identical frames never sit on both sides
of the train/val split - otherwise the val score lies.
Then on the CAR (TensorRT must be built on the device that runs it):
    /usr/src/tensorrt/bin/trtexec --onnx=best.onnx --saveEngine=signs.engine --fp16
"""
from __future__ import print_function
import argparse
import os
import random
import shutil
import sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from jetracer_llm.signs import CLASSES


def split(a):
    pics = sorted(f for f in os.listdir(a.labelled) if f.lower().endswith(('.jpg', '.jpeg', '.png')))
    if not pics:
        raise SystemExit('no pictures in ' + a.labelled)
    groups = {}
    for f in pics:
        groups.setdefault(os.path.splitext(f)[0].rsplit('_', 1)[0], []).append(f)
    keys = sorted(groups)
    random.Random(a.seed).shuffle(keys)
    n_val = max(1, int(round(a.val * len(keys)))) if len(keys) > 1 else 0
    val_keys = set(keys[:n_val])
    counts = {'train': [0] * len(CLASSES), 'val': [0] * len(CLASSES)}
    missing = 0
    for k, files in groups.items():
        part = 'val' if k in val_keys else 'train'
        for f in files:
            for sub in ('images', 'labels'):
                os.makedirs(os.path.join(a.out, sub, part), exist_ok=True)
            shutil.copy2(os.path.join(a.labelled, f), os.path.join(a.out, 'images', part, f))
            lab = os.path.join(a.labelled, os.path.splitext(f)[0] + '.txt')
            dst = os.path.join(a.out, 'labels', part, os.path.splitext(f)[0] + '.txt')
            if os.path.exists(lab):
                shutil.copy2(lab, dst)
                for ln in open(lab):
                    if ln.strip():
                        c = int(ln.split()[0])
                        if not 0 <= c < len(CLASSES):
                            raise SystemExit('%s: class id %d outside 0..%d' % (lab, c, len(CLASSES) - 1))
                        counts[part][c] += 1
            else:
                open(dst, 'w').close()                # no label file = picture without signs
                missing += 1
    with open(os.path.join(a.out, 'signs.yaml'), 'w') as f:
        f.write('path: %s\ntrain: images/train\nval: images/val\nnames:\n' % os.path.abspath(a.out))
        for i, c in enumerate(CLASSES):
            f.write('  %d: %s\n' % (i, c))
    print('sessions: %d train, %d val; pictures without label file (negatives): %d' % (
        len(keys) - n_val, n_val, missing))
    print('%-14s %6s %6s' % ('class', 'train', 'val'))
    for i, c in enumerate(CLASSES):
        warn = '   <-- too few' if counts['train'][i] < 80 or counts['val'][i] < 15 else ''
        print('%-14s %6d %6d%s' % (c, counts['train'][i], counts['val'][i], warn))
    print('wrote', os.path.join(a.out, 'signs.yaml'))


def train(a):
    from ultralytics import YOLO
    m = YOLO(a.model)
    # augmentations kept mild on geometry: a mirrored 'turn_left' is a 'turn_right'!
    m.train(data=a.data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, fliplr=0.0, degrees=3.0,
            hsv_v=0.5, hsv_s=0.5, scale=0.4, translate=0.1, mosaic=1.0, patience=30, seed=a.seed)
    r = m.val(data=a.data, imgsz=a.imgsz)
    print('mAP50 %.3f  mAP50-95 %.3f' % (r.box.map50, r.box.map))


def export(a):
    from ultralytics import YOLO
    p = YOLO(a.weights).export(format='onnx', imgsz=a.imgsz, opset=12, simplify=True, dynamic=False)
    print('ONNX:', p)
    print('copy it to the car and build the engine THERE:\n  /usr/src/tensorrt/bin/trtexec --onnx=%s '
          '--saveEngine=signs.engine --fp16' % os.path.basename(str(p)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd')
    s = sub.add_parser('split')
    s.add_argument('--labelled', required=True)
    s.add_argument('--out', required=True)
    s.add_argument('--val', type=float, default=0.2)
    s.add_argument('--seed', type=int, default=0)
    t = sub.add_parser('train')
    t.add_argument('--data', required=True)
    t.add_argument('--model', default='yolov8n.pt')
    t.add_argument('--epochs', type=int, default=120)
    t.add_argument('--imgsz', type=int, default=320)
    t.add_argument('--batch', type=int, default=32)
    t.add_argument('--seed', type=int, default=0)
    e = sub.add_parser('export')
    e.add_argument('--weights', required=True)
    e.add_argument('--imgsz', type=int, default=320)
    a = ap.parse_args()
    if a.cmd is None:
        ap.error('choose split, train or export')
    {'split': split, 'train': train, 'export': export}[a.cmd](a)


if __name__ == '__main__':
    main()
