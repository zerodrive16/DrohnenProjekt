"""Simulierte Drohne fliegt mehrmals über den Tisch aus sim3d (1..2,6 x 1..1,8 m, 0,75 m hoch).
Schreibt ein Pi-Log (.bin) mit Scans + ATTITUDE + DISTANCE_SENSOR wie pi_streamer.py --mav.
Der Höhenmesser misst über dem Tisch entsprechend kürzer.
Aufruf: python sim_table.py OUT.bin [--start-tisch]   (Start mitten auf dem Tisch)
"""
import math
import sys

import numpy as np

import protocol as P
from sim_tilt import PTS, SCAN_HZ, raycast3d
from slam import level_points

TABLE = (1.0, 2.6, 1.0, 1.8, 0.75)       # x0, x1, y0, y1, Höhe


def make_traj(start_table=False):
    loop = [(5.0, 3.0), (5.0, 1.4), (0.6, 1.4), (0.6, 3.0), (5.0, 3.0)]
    if start_table:
        loop = [(1.8, 1.4), (0.6, 1.4), (0.6, 3.0), (5.0, 3.0), (5.0, 1.4), (1.8, 1.4)]
    pts = loop + loop[1:] + loop[1:]
    seg = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:])]
    v = 0.4
    cum = np.cumsum([0] + seg)
    T = cum[-1] / v

    def pose(t):
        s = min(t * v, cum[-1] - 1e-6)
        i = np.searchsorted(cum, s, side="right") - 1
        f = (s - cum[i]) / seg[i]
        (x0, y0), (x1, y1) = pts[i], pts[i + 1]
        yaw = 0.3 * math.sin(2 * math.pi * t / 40)        # Blick grob nach +x, langsames Gieren
        h = 1.25 + 0.15 * math.sin(2 * math.pi * t / 25)  # langsames Steigen/Sinken
        roll = 0.04 * math.sin(2 * math.pi * 0.3 * t)
        pitch = 0.04 * math.sin(2 * math.pi * 0.21 * t + 1.0)
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), yaw, h, roll, pitch

    return pose, T


def surface_below(x, y):
    x0, x1, y0, y1, h = TABLE
    return h if (x0 <= x <= x1 and y0 <= y <= y1) else 0.0


def main():
    out = sys.argv[1]
    rng = np.random.default_rng(3)
    pose, T = make_traj("--start-tisch" in sys.argv)
    msgs, gt = [], []
    for t in np.arange(0, T, 0.05):                       # Lage + Höhenmesser mit 20 Hz
        x, y, yaw, h, roll, pitch = pose(t)
        msgs.append((t, P.encode_pose(t, roll, pitch, -yaw, math.nan, math.nan, math.nan)))
        r = (h - surface_below(x, y)) / (math.cos(roll) * math.cos(pitch)) + rng.normal(0, 0.01)
        msgs.append((t, P.encode_range(t, r, 25)))
    dt = 1.0 / SCAN_HZ
    sid, t = 0, 0.0
    while t + dt < T:
        ts = t + np.arange(PTS) / PTS * dt
        a = np.arange(PTS) * 360.0 / PTS
        th = -np.radians(a)
        unit = np.column_stack((np.cos(th), np.sin(th)))
        D = np.empty(PTS)
        for k in range(0, PTS, 50):
            x, y, yaw, h, roll, pitch = pose(ts[k])
            lv, lz = level_points(unit[k:k + 50], roll, pitch)
            c, s = math.cos(yaw), math.sin(yaw)
            wd = np.column_stack((c * lv[:, 0] - s * lv[:, 1], s * lv[:, 0] + c * lv[:, 1], lz))
            D[k:k + 50] = raycast3d(x, y, h, wd)
        D = D + rng.normal(0, 0.015, PTS)
        ok = np.isfinite(D) & (D < 12) & (D > 0.05) & (rng.random(PTS) > 0.05)
        te = t + dt
        for m in P.encode_scan(sid, te, a[ok], np.round(D[ok] * 1000), np.full(ok.sum(), 120)):
            msgs.append((te, m))
        gt.append(pose(te)[:3])
        sid += 1
        t += dt
    msgs.sort(key=lambda m: m[0])
    with open(out, "wb") as f:
        for _, m in msgs:
            f.write(P.LEN.pack(len(m)) + m)
    np.save(out + ".gt.npy", np.array(gt))
    print(f"{sid} Scans, {T:.0f} s, 3x über den Tisch")


if __name__ == "__main__":
    main()
