#!/usr/bin/env python
"""Fisheye (Kannala-Brandt / OpenCV) calibration + undistortion remap tables.

  python calib_fisheye.py --images 'calib/*.jpg' --cols 9 --rows 6 --square 0.025 \
      --out calib_out --balance 0 0.5 1

Writes calib_out/intrinsics.npz (K, D, size, rms, holdout_rms) and
remap_balance_<b>.npz (map1, map2, newK) for each balance value (conditions C1-C3).
Remap tables are computed once; at run time each frame needs one cv2.remap call.
"""
from __future__ import division, print_function
import argparse, glob, os
import numpy as np
import cv2

def _flag(name):
    # OpenCV 4.x: cv2.fisheye.CALIB_*; OpenCV 5.x: cv2.CALIB_*
    return getattr(cv2.fisheye, name, None) if hasattr(cv2.fisheye, name) else getattr(cv2, name)


FLAGS = (_flag('CALIB_RECOMPUTE_EXTRINSIC') | _flag('CALIB_CHECK_COND')
         | _flag('CALIB_FIX_SKEW'))
CRIT = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-8)


def board_points(cols, rows, square):
    obj = np.zeros((1, cols * rows, 3), np.float64)
    obj[0, :, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return obj


def find_corners(paths, cols, rows):
    obj, img, used, size = [], [], [], None
    for p in paths:
        g = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if g is None:
            continue
        size = g.shape[::-1]
        ok, c = cv2.findChessboardCorners(
            g, (cols, rows),
            cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
        if not ok:
            continue
        c = cv2.cornerSubPix(g, c, (3, 3), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        img.append(c.reshape(1, -1, 2).astype(np.float64))
        used.append(p)
    return img, used, size


def calibrate(objp, imgp, size):
    K, D = np.eye(3), np.zeros((4, 1))
    rms, K, D, rv, tv = cv2.fisheye.calibrate(
        [objp] * len(imgp), imgp, size, K, D, flags=FLAGS, criteria=CRIT)
    return rms, K, D


def reproj_rms(objp, imgp, K, D):
    """RMS reprojection error on views NOT used in the fit (held-out)."""
    errs = []
    for ip in imgp:
        und = cv2.fisheye.undistortPoints(ip, K, D)            # normalised coords
        ok, rvec, tvec = cv2.solvePnP(objp.reshape(-1, 3), und.reshape(-1, 2),
                                      np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        proj, _ = cv2.fisheye.projectPoints(objp, rvec, tvec, K, D)
        errs.append(np.sqrt(np.mean(np.sum((proj - ip) ** 2, axis=-1))))
    return float(np.mean(errs)) if errs else float('nan')


def build_remap(K, D, size, balance):
    newK = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
        K, D, size, np.eye(3), balance=balance)
    m1, m2 = cv2.fisheye.initUndistortRectifyMap(K, D, np.eye(3), newK, size, cv2.CV_16SC2)
    return m1, m2, newK


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--images', required=True)
    ap.add_argument('--cols', type=int, default=9)
    ap.add_argument('--rows', type=int, default=6)
    ap.add_argument('--square', type=float, default=0.025)
    ap.add_argument('--holdout', type=int, default=4, help='views kept out of the fit')
    ap.add_argument('--balance', type=float, nargs='+', default=[0.0, 0.5, 1.0])
    ap.add_argument('--out', default='calib_out')
    a = ap.parse_args()
    paths = sorted(glob.glob(a.images))
    imgp, used, size = find_corners(paths, a.cols, a.rows)
    if len(imgp) < a.holdout + 10:
        raise SystemExit('only %d usable views; need >= %d (cover rim and corners)'
                         % (len(imgp), a.holdout + 10))
    objp = board_points(a.cols, a.rows, a.square)
    fit, held = imgp[:-a.holdout], imgp[-a.holdout:]
    rms, K, D = calibrate(objp, fit, size)
    hold = reproj_rms(objp, held, K, D)
    print('views used: %d  fit RMS: %.3f px  held-out RMS: %.3f px' % (len(fit), rms, hold))
    print('K =\n', K, '\nD =', D.ravel())
    if not os.path.isdir(a.out):
        os.makedirs(a.out)
    np.savez(os.path.join(a.out, 'intrinsics.npz'), K=K, D=D, size=size, rms=rms, holdout_rms=hold)
    for b in a.balance:
        m1, m2, nk = build_remap(K, D, size, b)
        np.savez(os.path.join(a.out, 'remap_balance_%s.npz' % b), map1=m1, map2=m2, newK=nk)
        print('balance %.2f -> new fx=%.1f' % (b, nk[0, 0]))


if __name__ == '__main__':
    main()
