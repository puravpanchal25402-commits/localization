#!/usr/bin/env python3
r"""
Measure the real noise of OptiTrack and the encoder from recorded bags.

  OptiTrack noise : car standing still -> std of x, y, theta around their mean
  Encoder noise   : car driving        -> compare encoder speed with the speed
                    calculated from OptiTrack: scale factor, bias, std

Works with or without ROS (reads the .db3 file directly).

Usage:
    python3 sensor_noise.py ~/bags_car5/static ~/bags_car5/circle --body 5
    python3 sensor_noise.py bag_static --body <rigid_body_name> --window 0:60

The measured values are what R should be (sigma_opt, sigma_enc).
"""

import argparse
import math
import os
import sqlite3
import struct

import numpy as np

POSE = "/pose_modelcars"
ENC = "/ackermann_drive_feedback"


class Cdr:
    def __init__(self, b):
        self.b, self.o = b, 4

    def _get(self, fmt, n):
        self.o += (-(self.o - 4)) % n
        v = struct.unpack_from("<" + fmt, self.b, self.o)[0]
        self.o += n
        return v

    def i8(self):
        v = struct.unpack_from("<b", self.b, self.o)[0]
        self.o += 1
        return v

    def u32(self): return self._get("I", 4)
    def i32(self): return self._get("i", 4)
    def f32(self): return self._get("f", 4)
    def f64(self): return self._get("d", 8)

    def string(self):
        n = self.u32()
        s = self.b[self.o:self.o + n - 1].decode("utf-8", "replace")
        self.o += n
        return s


def rigidbodies(data):
    r = Cdr(data)
    # header, frame_number
    r.i32()
    r.u32()
    r.string()
    r.u32()
    out = []
    for _ in range(r.u32()):
        name = r.string()
        for _ in range(r.u32()):                    # markers
            r.i8()
            r.i32()
            r.string()
            r.f64()
            r.f64()
            r.f64()
        x, y, z = r.f64(), r.f64(), r.f64()
        qx, qy, qz, qw = r.f64(), r.f64(), r.f64(), r.f64()
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        out.append((name, x, y, z, yaw))
    return out


def ackermann_speed(data):
    r = Cdr(data)
    r.f32()
    r.f32()
    return r.f32()


def read(bag, body):
    dbs = sorted(f for f in os.listdir(bag) if f.endswith(".db3"))
    if not dbs:
        raise SystemExit(f"No .db3 file in '{bag}' - pass the bag FOLDER.")
    opt, enc, names = [], [], set()
    for db in dbs:
        con = sqlite3.connect(os.path.join(bag, db))
        topics = dict(con.execute("SELECT id, name FROM topics"))
        for tid, t, data in con.execute(
                "SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp"):
            try:
                if topics.get(tid) == POSE:
                    for name, x, y, z, yaw in rigidbodies(bytes(data)):
                        names.add(name)
                        if name == body:
                            opt.append((t * 1e-9, x, y, z, yaw))
                elif topics.get(tid) == ENC:
                    enc.append((t * 1e-9, ackermann_speed(bytes(data))))
            except (struct.error, UnicodeDecodeError):
                pass
        con.close()
    if not opt:
        raise SystemExit(f"Body '{body}' not in {bag}. Bodies: {sorted(names)}")
    return np.array(opt), np.array(enc).reshape(-1, 2)


def smooth(x, n):
    if n <= 1:
        return x
    p = n // 2
    return np.convolve(np.pad(x, (p, n - 1 - p), mode="edge"), np.ones(n) / n, "valid")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="+", help="bag folders")
    ap.add_argument("--body", default="5")
    ap.add_argument("--window", default=None, metavar="START:END",
                    help="use only this time span (s) of every bag")
    a = ap.parse_args()

    for bag in a.bags:
        bag = os.path.expanduser(bag.rstrip("/\\"))
        opt, enc = read(bag, a.body)
        t0 = min(opt[0, 0], enc[0, 0] if len(enc) else opt[0, 0])
        opt[:, 0] -= t0
        if len(enc):
            enc[:, 0] -= t0
        if a.window:
            s, e = (float(v) for v in a.window.split(":"))
            opt = opt[(opt[:, 0] >= s) & (opt[:, 0] <= e)]
            enc = enc[(enc[:, 0] >= s) & (enc[:, 0] <= e)] if len(enc) else enc

        t, x, y, z, yaw = opt.T
        dur = t[-1] - t[0]
        lost = (x == 0) & (y == 0) & (z == 0)
        frozen = np.r_[False, (np.diff(x) == 0) & (np.diff(y) == 0)] & ~lost
        good = ~lost & ~frozen
        print(f"\n== {os.path.basename(bag)}  body '{a.body}'  {dur:.1f} s")
        print(f"   OptiTrack: {(len(t) - 1) / dur:.1f} Hz, "
              f"{lost.sum()} frames not tracked (all zero), "
              f"{frozen.sum()} frames repeated exactly (frozen)")

        if good.sum() < 30:
            print("   !! Almost every OptiTrack frame is identical (frozen) or zero.")
            print("   !! OptiTrack was NOT really tracking this car during the recording:")
            print("   !! real tracking always wobbles slightly. This bag can't be used for")
            print("   !! the OptiTrack noise (or as ground truth).")
            continue

        # ---- OptiTrack noise: frames where the car stands still
        n = max(1, int(round(0.3 * (len(t) - 1) / dur)))
        tg, xg, yg = t[good], x[good], y[good]
        v_opt = np.hypot(np.gradient(smooth(xg, n), tg), np.gradient(smooth(yg, n), tg))
        still = v_opt < 0.01
        if still.sum() > 30:
            # remove slow drift with a 1 s moving average, keep the fast noise
            k = max(3, int(round((len(t) - 1) / dur)))

            def noise(v):
                return float(np.std(v - smooth(v, k)))

            sx = noise(xg[still])
            sy = noise(yg[still])
            sth = noise(np.unwrap(yaw[good][still]))
            print(f"   OptiTrack noise (car still, {still.sum()} frames): "
                  f"x {sx*1000:.2f} mm, y {sy*1000:.2f} mm, "
                  f"theta {math.degrees(sth):.3f} deg ({sth:.5f} rad)")
        else:
            print("   OptiTrack noise: car never stands still in this bag - "
                  "use a static bag")

        # ---- encoder noise: compare with OptiTrack speed while driving
        if len(enc) < 10:
            print("   Encoder: no encoder messages in this bag")
            continue
        print(f"   Encoder: {(len(enc) - 1) / (enc[-1, 0] - enc[0, 0]):.1f} Hz")
        v_gt = np.interp(enc[:, 0], tg, v_opt)
        drive = (v_gt > 0.3) & (enc[:, 1] > 0.3)
        stop = (v_gt < 0.01)
        if stop.sum() > 10:
            print(f"   Encoder while stopped: mean {enc[stop, 1].mean():+.4f} m/s, "
                  f"std {enc[stop, 1].std():.4f} m/s")
        if drive.sum() > 10:
            scale = float(np.median(v_gt[drive] / enc[drive, 1]))
            resid = v_gt[drive] - scale * enc[drive, 1]
            raw = enc[drive, 1] - v_gt[drive]
            print(f"   Encoder while driving ({drive.sum()} msgs): "
                  f"scale factor {scale:.3f} (1.000 = correct), "
                  f"bias {raw.mean():+.3f} m/s, "
                  f"noise std after scale correction {resid.std():.3f} m/s")
        else:
            print("   Encoder while driving: car never drives steadily in this bag")

    print("\nUse these as R in ekf_math.py / --sigma-opt-xy, --sigma-opt-theta, "
          "--sigma-enc in evaluate_ekf.py.\nNote: the encoder 'noise' also contains "
          "the error of the OptiTrack-based speed, so it is an upper bound.")


if __name__ == "__main__":
    main()
