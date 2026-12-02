#!/usr/bin/env python
"""Tao anh ban co "gia lap" qua mot camera fisheye co thong so BIET TRUOC.

Muc dich: kiem tra tools/calib_fisheye.py chay duoc va cho ket qua dung,
khi chua co anh that tu camera IMX219 cua xe. Anh nay KHONG dung cho de tai.

  python make_sim_images.py --out calib --n 30

Tao ra:
  calib/sim_000.jpg ... sim_029.jpg   (anh ban co 9x6 goc trong, o rim co anh bi meo manh)
  calib/ground_truth.npz              (K, D that de so sanh voi ket qua hieu chuan)
"""
from __future__ import division, print_function
import argparse
import os
import numpy as np
import cv2

COLS, ROWS = 9, 6            # so goc trong (9x6 -> 10x7 o)
SQUARE = 0.025               # m
BORDER = 2                   # so o vien trang quanh ban co

W, H = 640, 480
# Camera gia lap: ~160 do theo chieu ngang (equidistant, r = f*theta)
F = 230.0
K_TRUE = np.array([[F, 0, W / 2.0], [0, F, H / 2.0], [0, 0, 1]])
D_TRUE = np.array([[0.02], [-0.01], [0.005], [-0.001]])


def board_texture(px_per_sq=40):
    """Anh ban co phang, tra ve (texture, kich thuoc that (m) cua tam ban)."""
    nx, ny = COLS + 1 + 2 * BORDER, ROWS + 1 + 2 * BORDER
    tex = np.full((ny * px_per_sq, nx * px_per_sq), 255, np.uint8)
    for j in range(ROWS + 1):
        for i in range(COLS + 1):
            if (i + j) % 2 == 0:
                y0, x0 = (j + BORDER) * px_per_sq, (i + BORDER) * px_per_sq
                tex[y0:y0 + px_per_sq, x0:x0 + px_per_sq] = 0
    return tex, (nx * SQUARE, ny * SQUARE), px_per_sq


def corner_points():
    obj = np.zeros((1, COLS * ROWS, 3), np.float64)
    obj[0, :, :2] = np.mgrid[0:COLS, 0:ROWS].T.reshape(-1, 2) * SQUARE
    return obj


def render(rvec, tvec, tex, board_size, ppsq, rng):
    """Dung anh: voi moi pixel, lan nguoc tia sang mat phang ban co (z=0 cua ban co)."""
    # goc toa do ban co = goc trai tren cua luoi goc trong
    R, _ = cv2.Rodrigues(rvec)
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    pts = np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2)
    xy = cv2.fisheye.undistortPoints(pts, K_TRUE, D_TRUE).reshape(-1, 2)   # x/z, y/z
    d = np.concatenate([xy, np.ones((xy.shape[0], 1))], 1)                  # tia trong khung camera
    n = R[:, 2]                                                             # phap tuyen ban co (khung camera)
    denom = d.dot(n)
    t = tvec.reshape(3)
    lam = np.where(np.abs(denom) > 1e-9, n.dot(t) / denom, -1.0)
    pc = d * lam[:, None]                                                   # diem giao (khung camera)
    pb = (pc - t).dot(R)                                                    # sang khung ban co (R^T (pc - t))
    # toa do trong texture: goc luoi goc trong lech BORDER+1 o so voi goc texture
    tx = (pb[:, 0] / SQUARE + BORDER + 1) * ppsq
    ty = (pb[:, 1] / SQUARE + BORDER + 1) * ppsq
    valid = (lam > 0) & (tx >= 0) & (ty >= 0) & (tx < tex.shape[1] - 1) & (ty < tex.shape[0] - 1)
    img = np.full(H * W, 90.0, np.float32)                                  # nen xam
    mx = tx.reshape(H, W).astype(np.float32)
    my = ty.reshape(H, W).astype(np.float32)
    sampled = cv2.remap(tex, mx, my, cv2.INTER_AREA if False else cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=90)
    out = np.where(valid.reshape(H, W), sampled, 90).astype(np.float32)
    out = cv2.GaussianBlur(out, (3, 3), 0.8)                                # lam mo nhe nhu anh that
    out += rng.normal(0, 3.0, out.shape)                                    # nhieu cam bien
    return np.clip(out, 0, 255).astype(np.uint8)


def random_pose(rng, edge_bias):
    """Chon tu the ban co; edge_bias>0 day ban co ve phia rim anh."""
    rvec = rng.uniform(-0.7, 0.7, 3)
    cx = (COLS - 1) * SQUARE / 2.0
    cy = (ROWS - 1) * SQUARE / 2.0
    z = rng.uniform(0.18, 0.40)
    # vi tri tam ban co trong khung camera
    ang = rng.uniform(0, 2 * np.pi)
    off = edge_bias * z * rng.uniform(0.9, 1.7)
    px, py = off * np.cos(ang), off * np.sin(ang) * 0.75
    c = np.array([px, py, z])
    R, _ = cv2.Rodrigues(rvec)
    tvec = c - R.dot(np.array([cx, cy, 0.0]))                               # de tam luoi nam o c
    return rvec, tvec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='calib')
    ap.add_argument('--n', type=int, default=30)
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    rng = np.random.RandomState(a.seed)
    if not os.path.isdir(a.out):
        os.makedirs(a.out)
    tex, bsize, ppsq = board_texture()
    objp = corner_points()
    saved, tries = 0, 0
    while saved < a.n and tries < 20000:
        tries += 1
        # nua so anh o giua, nua so anh gan rim
        bias = 0.0 if saved % 3 == 0 else (0.35 if saved % 3 == 1 else 0.8)
        rvec, tvec = random_pose(rng, bias)
        R, _ = cv2.Rodrigues(rvec)
        n_cam = R[:, 2]
        t3 = tvec.reshape(3)
        # khong qua xien so voi tia nhin toi ban co (>= ~70 do thi anh qua det)
        if abs(n_cam.dot(t3)) / np.linalg.norm(t3) < 0.35:
            continue
        p, _ = cv2.fisheye.projectPoints(objp, rvec, tvec.reshape(3, 1), K_TRUE, D_TRUE)
        p = p.reshape(-1, 2)
        m = 30
        # ca ban co (ke ca vien) phai nam trong anh de findChessboardCorners thay du goc
        if not ((p[:, 0] > m).all() and (p[:, 0] < W - m).all()
                and (p[:, 1] > m).all() and (p[:, 1] < H - m).all()):
            continue
        img = render(rvec, tvec, tex, bsize, ppsq, rng)
        cv2.imwrite(os.path.join(a.out, 'sim_%03d.jpg' % saved), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        saved += 1
    np.savez(os.path.join(a.out, 'ground_truth.npz'), K=K_TRUE, D=D_TRUE)
    print('da tao %d anh trong %s/ (thu %d tu the)' % (saved, a.out, tries))
    print('K that =\n', K_TRUE, '\nD that =', D_TRUE.ravel())


if __name__ == '__main__':
    main()
