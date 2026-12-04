"""What Robin did in a viewer run: her state, behaviours and reactions, read from an rv_alivedump CSV.

Usage: python -I judge_persona.py FILE.csv [FILE.viewer.txt]

The CSV must carry the columns VIEWER_FORMAT.md adds. Given the viewer script as well, this also
times her answer to each request and to each like or dislike. It prints facts; the expectations
they are held against are listed per script in the round's brief.
"""
import csv, math, sys

sys.stdout.reconfigure(encoding="utf-8")
rows = list(csv.DictReader(open(sys.argv[1], encoding="utf-8", newline="")))
n = len(rows)
t = [float(r["time"]) for r in rows]
dt = t[1] - t[0]
need = ["rapport", "mood_bright", "mood_energy", "mood_settled", "register", "behaviour", "reaction", "view_present",
        "view_distance", "view_azimuth", "view_elevation", "view_speed", "still_time", "feedback"]
missing = [c for c in need if c not in rows[0]]
if missing:
    sys.exit("missing columns: " + ", ".join(missing))


def col(name):
    return [float(r[name]) if r[name] != "" else float("nan") for r in rows]


def episodes(name):
    """Runs of one non-empty value in a text column: (value, first row, last row + 1)."""
    out, i = [], 0
    while i < n:
        v = rows[i][name]
        j = i
        while j < n and rows[j][name] == v:
            j += 1
        if v not in ("", "none", "0"):
            out.append((v, i, j))
        i = j
    return out


def listing(eps, limit=40):
    s = " ".join("%s@%.1f(%.1fs)" % (v, t[i], (j - i) * dt) for v, i, j in eps[:limit])
    return s + (" ... %d more" % (len(eps) - limit) if len(eps) > limit else "")


length = t[-1] + dt
print("%d rows, %.1f s" % (n, length))

rap = col("rapport")
print("rapport: %.3f -> %.3f (min %.3f, max %.3f)" % (rap[0], rap[-1], min(rap), max(rap)))
for k in ("mood_bright", "mood_energy", "mood_settled"):
    c = col(k)
    print("%-12s start %.2f, end %.2f, min %.2f at %.1f s, max %.2f at %.1f s" % (
        k, c[0], c[-1], min(c), t[c.index(min(c))], max(c), t[c.index(max(c))]))

reg = {}
for r in rows:
    reg[r["register"]] = reg.get(r["register"], 0) + 1
print("register: " + ", ".join("%s %.0f %%" % (k, 100.0 * v / n) for k, v in sorted(reg.items(), key=lambda kv: -kv[1])))

beh = episodes("behaviour")
count = {}
for v, i, j in beh:
    count.setdefault(v, []).append((j - i) * dt)
print("behaviours: %d; " % len(beh) + ", ".join(
    "%s x%d (%.1f-%.1f s, %.2f per minute)" % (k, len(d), min(d), max(d), len(d) * 60.0 / length) for k, d in sorted(count.items())))
print("  order: " + listing(beh))
idle = sum(1 for r in rows if r["behaviour"] in ("", "none")) * dt
print("  simply attending: %.1f s (%.0f %%)" % (idle, 100.0 * idle / length))

rea = episodes("reaction")
print("reactions: %d; %s" % (len(rea), listing(rea)))

# the viewer as she saw them
pres = [int(float(r["view_present"])) for r in rows]
dist, az, el, sp, still = col("view_distance"), col("view_azimuth"), col("view_elevation"), col("view_speed"), col("still_time")
away = list(zip([i for i in range(n) if not pres[i] and (i == 0 or pres[i - 1])],
                [i + 1 for i in range(n) if not pres[i] and (i == n - 1 or pres[i + 1])]))
print("viewer: distance %.1f to %.1f units; fastest %.1f units/s at %.1f s; longest still %.1f s; away %s" % (
    min(dist), max(dist), max(sp), t[sp.index(max(sp))], max(still),
    ", ".join("%.1f-%.1f s" % (t[i], t[j - 1] + dt) for i, j in away) or "never"))
here = [i for i in range(n) if pres[i]]
if here:
    front = sum(1 for i in here if abs(az[i]) <= 60.0)
    worst = max(here, key=lambda i: abs(az[i]))
    print("  viewer within 60 deg of her front %.0f %% of the time present; furthest round %.0f deg at %.1f s" % (
        100.0 * front / len(here), az[worst], t[worst]))
    low = [i for i in here if el[i] < -20.0]
    if low:
        print("  camera more than 20 deg below her hips from %.1f s (%.1f s in all)" % (t[low[0]], len(low) * dt))

fb = col("feedback")
likes, dislikes = [t[i] for i in range(n) if fb[i] > 0], [t[i] for i in range(n) if fb[i] < 0]
print("feedback: %d likes, %d dislikes" % (len(likes), len(dislikes)))


def first_after(eps, name, when, window):
    for v, i, j in eps:
        if v == name and when - 1e-9 <= t[i] <= when + window:
            return t[i] - when
    return None


def fmt(d):
    return "none" if d is None else "%.2f s" % d


# particular reactions, timed against what set them off
greets = [(i, j) for v, i, j in rea if v == "greet"]
print("greet: %d; %s" % (len(greets), ", ".join("at %.1f s" % t[i] for i, j in greets) or "none"))
if away:
    for i, j in away:
        back = t[j - 1] + dt
        print("  after the return at %.1f s: greet %s" % (back, fmt(first_after(rea, "greet", back, 10.0))))
        inward = [v for v, a, b in beh if t[i] <= t[a] < back]
        print("  while away: behaviours %s; reactions %s" % (
            ", ".join(inward) or "none", ", ".join(v for v, a, b in rea if t[i] + 1.0 <= t[a] < back) or "none"))

rush = next((i for i in range(n) if sp[i] > 20.0), None)
for v, i, j in rea:
    if v == "startle":
        feet = [0.5 * (float(rows[k]["footL_z"]) + float(rows[k]["footR_z"])) for k in range(i, min(n, j + 1))]
        print("startle at %.2f s for %.2f s%s; mood_settled lowest %.2f; feet moved back %.2f units" % (
            t[i], (j - i) * dt, "" if rush is None else " (%.2f s after the camera passed 20 units/s)" % (t[i] - t[rush]),
            min(col("mood_settled")[i:min(n, j + int(3.0 / dt))]), max(feet) - feet[0]))
        expr = sorted({rows[k]["expression"] for k in range(i, min(n, j + int(2.0 / dt)))})
        print("  expressions during and just after: " + ", ".join(expr))
for v, i, j in rea:
    if v == "guard":
        low0 = next((k for k in range(n) if pres[k] and el[k] < -20.0), None)
        print("guard at %.2f s for %.2f s%s" % (
            t[i], (j - i) * dt, "" if low0 is None else " (%.2f s after the camera went low)" % (t[i] - t[low0])))
drifts = [(i, j) for v, i, j in beh if v == "drift"]
if drifts:
    print("drift: " + ", ".join("at %.1f s (viewer still %.0f s, distance %.1f, present %d)" % (
        t[i], still[i], dist[i], pres[i]) for i, j in drifts))

# humming by thirds of the run, for the learning scripts
hums = [t[i] for v, i, j in beh if v == "hum"]
third = length / 3.0
print("hum per minute by thirds: " + ", ".join(
    "%.2f" % (sum(1 for h in hums if k * third <= h < (k + 1) * third) * 60.0 / third) for k in range(3)))

b = col("blink")
half = n // 2
for label, lo, hi in (("first half", 1, half), ("second half", half, n)):
    k = sum(1 for i in range(lo, hi) if b[i] >= 0.5 > b[i - 1])
    print("blinks %s: %.1f per minute" % (label, k * 60.0 / ((hi - lo) * dt)))

chest = col("chest_pitch")
print("chest pitch: %.1f to %.1f deg (a slump shows as a large steady forward lean)" % (min(chest), max(chest)))

# how big her movement is, by how near the viewer is
bands = (("close (under 12)", 0.0, 12.0), ("talking (12 to 30)", 12.0, 30.0), ("far (over 30)", 30.0, 1e9))
acts = episodes("action")
for label, lo, hi in bands:
    idx = [i for i in range(n) if pres[i] and lo <= dist[i] < hi]
    if not idx:
        continue
    names = sorted({v for v, i, j in acts if lo <= dist[i] < hi and pres[i]})
    elev = max(max(float(rows[i]["L_shoulder_elev"]), float(rows[i]["R_shoulder_elev"])) for i in idx)
    air = sum(int(float(rows[i]["air"])) for i in idx) * dt
    print("viewer %-18s %6.1f s: actions %s; highest arm %.0f deg; in the air %.2f s" % (
        label, len(idx) * dt, ", ".join(names) or "none", elev, air))

if len(sys.argv) > 2:
    req = []
    for line in open(sys.argv[2], encoding="utf-8"):
        f = line.rstrip("\n").split("\t")
        if f[0] == "request":
            req.append((float(f[1]), f[2]))
    for when, name in req:
        ack = first_after(rea, "acknowledge", when, 4.0)
        did = next(((v, t[i] - when, (j - i) * dt) for v, i, j in acts if when - 1e-9 <= t[i] <= when + 6.0), None)
        other = [v for v, i, j in rea if v in ("amused", "own_choice") and when - 1e-9 <= t[i] <= when + 4.0]
        print("request %s at %.1f s: acknowledge after %s; then %s%s" % (
            name, when, fmt(ack), "nothing" if did is None else "%s after %.2f s, lasting %.2f s" % did,
            "; " + ", ".join(other) if other else ""))
    given = sorted(likes + dislikes)
    if len(given) > 12:
        print("(first 12 of %d likes and dislikes)" % len(given))
    for when in given[:12]:
        kind = "liked" if when in likes else "disliked"
        doing = rows[min(n - 1, int(round(when / dt)))]["behaviour"] or rows[min(n - 1, int(round(when / dt)))]["action"]
        print("%s at %.1f s (she was doing: %s): reaction %s after %s" % (
            "like" if kind == "liked" else "dislike", when, doing or "nothing", kind, fmt(first_after(rea, kind, when, 3.0))))
