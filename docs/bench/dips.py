#!/usr/bin/env python3
"""
Speed dips on a long move (docs/PATHING-BENCHMARK-PLAN.md, section 5.5).

    python3 dips.py <log.csv> [more logs...]

For each Bench log it finds the places where the robot slowed down by at least DIP in/s and
then sped up again before the end of the move, and prints what was going on at the bottom of
each dip: the speed PathMaker 2 asked for, the power along the path (about 0 = it was braking
on purpose), the turn power, the largest loop time and the battery voltage. No libraries needed.
"""
import csv
import math
import sys

DIP = 4.0           # in/s, as SpeedDips in BenchOpMode
BRAKE_POWER = 0.05  # power along the path below this counts as braking


def num(v):
    return float(v) if v not in ("", None) else math.nan


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        for k, v in r.items():
            if k not in ("engine", "test"):
                r[k] = num(v)
    return [r for r in rows if r["busy"] == 1]


def along(r):
    """Power along the path, from robot-relative powers and the direction to the target."""
    ex, ey = r["target_x"] - r["pose_x"], r["target_y"] - r["pose_y"]
    d = math.hypot(ex, ey)
    if d < 1e-6:
        return math.nan
    h = math.radians(r["pose_h_deg"])
    uf = (ex * math.cos(h) + ey * math.sin(h)) / d
    ul = (-ex * math.sin(h) + ey * math.cos(h)) / d
    return r["power_fwd"] * uf + r["power_str"] * ul


def dips(rows):
    """(start index, bottom index, end index) of each dip."""
    out, peak, peak_i, falling, trough_i = [], 0.0, 0, False, 0
    speed = [math.hypot(r["vel_x"], r["vel_y"]) for r in rows]
    for i, s in enumerate(speed):
        if not falling:
            if s > peak:
                peak, peak_i = s, i
            if s < peak - DIP:
                falling, trough_i = True, i
        else:
            if s < speed[trough_i]:
                trough_i = i
            if s > speed[trough_i] + DIP:
                out.append((peak_i, trough_i, i))
                falling, peak, peak_i = False, s, i
    return out, speed


def cause(rows, a, b):
    seg = rows[a:b + 1]
    if any(abs(along(r)) < BRAKE_POWER for r in seg if not math.isnan(along(r))):
        return "braking (power along path cut)"
    if max(r["loop_ms"] for r in seg) > 60:
        return "slow loop"
    big_turn = max(abs(r["power_turn"]) for r in seg)
    if big_turn > 0.2:
        return "turning takes wheel power"
    return "?"


def report(path):
    rows = load(path)
    if not rows:
        print(f"{path}: no rows while busy")
        return
    found, speed = dips(rows)
    t0 = rows[0]["t_s"]
    print(f"\n{path}")
    print(f"  {rows[0]['test']} {rows[0]['engine']}: top speed {max(speed):.1f} in/s, "
          f"move took {rows[-1]['t_s'] - t0:.2f} s, {len(found)} dip(s)")
    if not found:
        return
    print("     t_s  from  to   cmd_speed  v_along  p_along  p_turn  max_loop_ms  battery  cause")
    for a, b, c in found:
        r = rows[b]
        print(f"  {r['t_s'] - t0:6.2f} {speed[a]:5.1f} {speed[b]:5.1f} {r['cmd_speed']:9.1f} {r['v_along']:8.1f}"
              f" {along(r):8.2f} {r['power_turn']:7.2f} {max(x['loop_ms'] for x in rows[a:c + 1]):11.0f}"
              f" {r['battery_v']:8.2f}  {cause(rows, a, b)}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    for p in sys.argv[1:]:
        report(p)
