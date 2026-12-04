"""Recompute the motion system's key figures from an rv_alivedump CSV.

Usage: python -I judge_alive.py FILE.csv
"""
import csv, math, sys

sys.stdout.reconfigure(encoding="utf-8")
rows = list(csv.DictReader(open(sys.argv[1], encoding="utf-8", newline="")))
n = len(rows)
t = [float(r["time"]) for r in rows]
dt = t[1] - t[0]


def col(name):
    return [float(r[name]) if r[name] != "" else float("nan") for r in rows]


print("%d rows, %.2f s, step %.5f s" % (n, t[-1], dt))

# planted feet: largest move of the ball of the foot within one planting
for side in "LR":
    pl = [int(float(r["planted" + side])) for r in rows]
    x, y, z = col("ball%s_x" % side), col("ball%s_y" % side), col("ball%s_z" % side)
    worst, runs, i = 0.0, 0, 0
    while i < n:
        if pl[i]:
            j = i
            while j < n and pl[j]:
                worst = max(worst, math.dist((x[j], y[j], z[j]), (x[i], y[i], z[i])))
                j += 1
            runs += 1
            i = j
        else:
            i += 1
    print("foot %s: %d plantings, largest move while planted %.5f units" % (side, runs, worst))

m = col("com_margin")
both = [i for i in range(n) if int(float(rows[i]["plantedL"])) and int(float(rows[i]["plantedR"])) and m[i] == m[i]]
print("centre of mass margin with both feet planted: min %.3f, mean %.3f over %d steps; steps outside: %d" % (
    min(m[i] for i in both), sum(m[i] for i in both) / len(both), len(both), sum(1 for i in both if m[i] < 0)))

air = [int(float(r["air"])) for r in rows]
h = col("height")
print("in the air %.2f s in %d flights; highest %.2f units" % (sum(air) * dt, sum(1 for i in range(1, n) if air[i] and not air[i - 1]), max(h)))

# actions with their durations
acts, i = [], 0
while i < n:
    a = rows[i]["action"]
    j = i
    while j < n and rows[j]["action"] == a:
        j += 1
    acts.append((a, t[i], t[j - 1] - t[i] + dt))
    i = j
named = [a for a in acts if a[0] not in ("", "none", "idle", "0")]
count = {}
for a in named:
    count.setdefault(a[0], []).append(a[2])
print("actions: %d; " % len(named) + ", ".join("%s x%d (%.1f-%.1f s)" % (k, len(v), min(v), max(v)) for k, v in sorted(count.items())))
print("order: " + " ".join("%s@%.1f" % (a[0], a[1]) for a in named))

# turning speed of the body
yaw = col("body_yaw")
rate = [0.0]
for i in range(1, n):
    d = (yaw[i] - yaw[i - 1] + 180.0) % 360.0 - 180.0
    rate.append(abs(d) / dt)
print("fastest body turn: %.0f deg/s (%.2f turns per second)" % (max(rate), max(rate) / 360.0))

b = col("blink")
blinks = sum(1 for i in range(1, n) if b[i] >= 0.5 > b[i - 1])
print("blinks: %d (%.1f per minute)" % (blinks, blinks * 60.0 / t[-1]))

v = sorted(col("phys_vmax"))
print("fastest simulated body per step (units/s): median %.2f, 99%% %.1f, max %.1f; steps above 150: %d" % (
    v[n // 2], v[(99 * n) // 100], v[-1], sum(1 for q in v if q > 150)))
