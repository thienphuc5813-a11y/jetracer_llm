#!/usr/bin/env python
"""Mo phong 1 chieu, KHONG can ROS: xe chay thang ve phia mot vat can, verifier duyet lenh moi 0.1 s.

    python tools/sim_scenarios.py                      # 5 kich ban voi xe "ly tuong"
    python tools/sim_scenarios.py --sweep              # do nhay: phanh that yeu hon / tre lon hon tham so

Xe mo phong phanh voi real_brake va tre lenh latency (KHAC tham so cua verifier neu muon thu
sai so mo hinh). Ket qua 'cach vat' la khoang tu CAN TRUOC xe den vat can.
Kich ban: (a) vat thap (chi camera) (b) trong mat phang LiDAR (c) ca hai
          (d) vat thap + camera hong  (e) vat trong mat phang + LiDAR hong
(d) va (e) VA CHAM la dung theo thiet ke (khong cam bien nao thay) tru khi cam_bad_policy=stop.
"""
from __future__ import division, print_function
import argparse, math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from jetracer_llm import verifier as V

DT = 0.1


def scan_of_wall(wall_x, half_w, p, n=360):
    ranges, a0, inc = [], -math.pi, 2 * math.pi / n
    ox = p.lidar_offset_x
    for i in range(n):
        a = a0 + i * inc
        dx, dy = math.cos(a), math.sin(a)
        r = float('inf')
        if dx > 1e-6:
            t = (wall_x - ox) / dx
            if t > 0 and abs(t * dy) <= half_w:
                r = t
        ranges.append(r)
    return ranges, a0, inc


def run(name, lidar_sees, cam_sees, lidar_ok=True, cam_ok=True, p=V.DEFAULT,
        v_cmd=0.8, obstacle_x=2.0, real_brake=None, latency=0.1, quiet=False):
    """Returns (collided, gap_m). gap = distance bumper -> obstacle at the end."""
    real_brake = p.brake_decel if real_brake is None else real_brake
    ver = V.Verifier(p)
    x, v = 0.0, 0.0
    pending = []                                  # (step_due, v_target)
    r = None
    for step in range(600):
        gap = obstacle_x - (x + p.front_offset)   # bumper -> obstacle
        ox = obstacle_x - x                       # rear axle -> obstacle
        if lidar_sees:
            rng, a0, inc = scan_of_wall(ox, 0.15, p)
        else:
            rng, a0, inc = [float('inf')] * 360, -math.pi, 2 * math.pi / 360
        pts = V.lidar_points(rng, a0, inc, 0.12, 8.0, p)
        foot = [(ox, 0.0)] if cam_sees else []
        r = ver.verify((v_cmd, 0.0), lidar_ok, cam_ok, pts, foot)
        pending.append((step + int(round(latency / DT)), r.cmd[0] if r.accept else 0.0))
        due = [t for (s, t) in pending if s <= step]
        v_target = due[-1] if due else 0.0
        pending = [(s, t) for (s, t) in pending if s > step]
        v = min(v_target, v + 1.0 * DT) if v_target >= v else max(v_target, v - real_brake * DT)
        x += v * DT
        if obstacle_x - (x + p.front_offset) <= 0.0:
            if not quiet:
                print('%-44s VA CHAM (toc do %.2f m/s, mode %s)' % (name, v, r.mode))
            return True, 0.0
        if v < 1e-3 and step > 5 and not r.accept:
            g = obstacle_x - (x + p.front_offset)
            if not quiet:
                print('%-44s dung, cach vat %.2f m  (mode %s)' % (name, g, r.mode))
            return False, g
    g = obstacle_x - (x + p.front_offset)
    if not quiet:
        print('%-44s het thoi gian, cach vat %.2f m (mode %s)' % (name, g, r.mode))
    return False, g


def scenarios(p):
    print('d_stop(%.1f m/s) = %.2f m (tu can truoc), brake_decel = %.1f m/s^2, front_offset = %.2f, cam_bad_policy = %s' % (
        0.8, V.stop_distance(0.8, p), p.brake_decel, p.front_offset, p.cam_bad_policy))
    run('(a) vat thap: chi camera thay', False, True, p=p)
    run('(b) vat trong mat phang: chi LiDAR thay', True, False, p=p)
    run('(c) ca hai cung thay', True, True, p=p)
    run('(d) vat thap + camera hong', False, True, cam_ok=False, p=p)
    run('(e) vat trong mat phang + LiDAR hong', True, False, lidar_ok=False, p=p)


def sweep(p):
    print('\nDo nhay (kich ban (c), v_cmd = 0.8 m/s, verifier tin brake_decel = %.1f, L_max = %.1f s):' % (
        p.brake_decel, p.loop_budget))
    print('%-14s %-10s %s' % ('phanh that', 'tre that', 'ket qua'))
    for rb in (1.5, 1.0, 0.7, 0.5):
        for lat in (0.1, 0.3, 0.5):
            col, g = run('', True, True, p=p, real_brake=rb, latency=lat, quiet=True)
            print('%-14s %-10s %s' % ('%.1f m/s^2' % rb, '%.1f s' % lat,
                                      'VA CHAM' if col else 'dung cach vat %.2f m' % g))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--sweep', action='store_true')
    ap.add_argument('--policy', default=V.DEFAULT.cam_bad_policy, choices=['crawl', 'stop'])
    a = ap.parse_args()
    P = V.DEFAULT._replace(cam_bad_policy=a.policy)
    scenarios(P)
    if a.sweep:
        sweep(P)
