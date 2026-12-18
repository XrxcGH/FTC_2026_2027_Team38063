#!/usr/bin/env python3
"""Compare the two pose filters from pulled hub logs (the "PoseCmp" lines).

Ours (TeleOp: FieldPoseEstimator; AUTO: the odometry with its shooting-stop reset) runs next to Kinetic's
(KineticShadow). Both get the same odometry and camera. Each run's first line says where it ran and which filter
steered (AutoAimSettings.Positioning.POSE_FILTER).

TeleOp, POSE_FILTER = CURRENT (the main test, both filters side by side):
  at each AprilTag reset (robot standing to shoot): how far each was from the camera average as the robot stopped,
  before that stop's images. Lower = it knew where it was.
AUTO, POSE_FILTER = CURRENT: the same numbers, for information only. Kinetic used camera images on the drive in;
  the odometry never does between stops, so Kinetic is ahead by design.
AUTO, CURRENT runs vs KINETIC runs: how far the odometry was from the camera as the robot stopped at each shooting
  stop. That shows whether resetting the odometry to Kinetic's pose (instead of the camera average) helps.
Also: distance to every 2+ tag image, wobble while standing still (TeleOp), and why Kinetic refused images.

Use (Python 3, nothing to install):
  python tools/compare-pose-logs.py <log file or folder> [more ...]
A folder is searched for *.txt and *.log files (matchlogs, logcat, rclog). Distances in inches.
To swap in Kinetic: AutoAimSettings.Positioning.POSE_FILTER = KINETIC, then test on the field.
"""

import math
import os
import re
import sys

LINE = re.compile(r"PoseCmp\s*:\s*(-?\d+(?:\.\d+)?) s (\w+)\s*(.*)$")
FIELD = re.compile(r"(\w+)=(\S+)")
STILL_SPEED_IN_S = 1.0     # standing still: slower than this (in/s)
STILL_TURN_DEG_S = 5.0     # and turning slower than this (deg/s)
BETTER_BY_IN = 0.5         # Kinetic must be this much better (median, in) to recommend it
MIN_STOPS = 5              # want at least this many stops before a verdict


def pose(text):
    """'x,y,deg' -> (x, y, deg); None for '?' or bad text."""
    try:
        x, y, h = (float(v) for v in text.split(","))
        return (x, y, h)
    except (ValueError, AttributeError):
        return None


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def files(args):
    for a in args:
        if os.path.isdir(a):
            for root, _, names in os.walk(a):
                for n in sorted(names):
                    if n.endswith((".txt", ".log")):
                        yield os.path.join(root, n)
        elif os.path.isfile(a):
            yield a
        else:
            print("not found: " + a, file=sys.stderr)


def read_runs(paths):
    """Runs of PoseCmp entries. A new run starts at a MODE line or when the time goes back (a new OpMode)."""
    runs = []
    seen = set()
    for path in paths:
        cur = None
        last_t = None
        with open(path, encoding="utf-8", errors="replace") as f:
            for raw in f:
                m = LINE.search(raw)
                if not m:
                    continue
                key = m.group(0)
                if key in seen:      # the same line in logcat and matchlog: count it once
                    continue
                seen.add(key)
                t = float(m.group(1))
                kind = m.group(2)
                fields = dict(FIELD.findall(m.group(3)))
                new_run = cur is None or last_t is None or t < last_t - 0.5
                if kind == "MODE" and cur is not None and any(k == "MODE" for _, k, _ in cur["entries"]):
                    new_run = True
                if new_run:
                    cur = {"file": os.path.basename(path), "entries": []}
                    runs.append(cur)
                last_t = t
                cur["entries"].append((t, kind, fields))
    return [r for r in runs if r["entries"]]


def run_kind(entries):
    """(where, filter) of a run: from its MODE line, else its RESET lines; ('?', 'CURRENT') if neither says."""
    where, flt = "?", None
    for _, kind, f in entries:
        if kind == "MODE":
            where = f.get("where", where)
            flt = f.get("filter", flt)
        elif kind == "RESET":
            if where == "?":
                where = f.get("where", where)
            if flt is None:
                flt = f.get("filter")
    return where, (flt or "CURRENT")


def stats(values):
    if not values:
        return None
    v = sorted(values)
    n = len(v)
    return {
        "n": n,
        "median": v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2]),
        "p90": v[min(n - 1, int(math.ceil(0.9 * n)) - 1)],
        "rms": math.sqrt(sum(x * x for x in v) / n),
        "max": v[-1],
    }


def fmt(s):
    if s is None:
        return "   (none)"
    return "n=%3d  median %5.2f  p90 %5.2f  rms %5.2f  max %5.2f" % (s["n"], s["median"], s["p90"], s["rms"], s["max"])


KEYS = ("reset_cur", "reset_kin", "reset_steer", "fix_cur", "fix_kin", "still_cur", "still_kin", "resets")


def analyze(entries, where):
    out = {k: [] for k in KEYS}
    out["decisions"] = {}
    prev_still = None
    for t, kind, f in entries:
        if kind == "RESET":
            cam = pose(f.get("cam"))
            cur = pose(f.get("curAtStill"))
            kin = pose(f.get("shadowAtStill"))
            out["resets"].append((t, f.get("where", "?"), f.get("applied", "?"), cam, cur, kin))
            if cam and cur:
                out["reset_steer"].append(dist(cur, cam))   # the filter that steered, alone
            if cam and cur and kin:      # only stops both filters had a pose for: a fair pair
                out["reset_cur"].append(dist(cur, cam))
                out["reset_kin"].append(dist(kin, cam))
            if f.get("applied") in ("camera", "kinetic"):
                prev_still = None        # our pose jumped on purpose: not wobble
        elif kind == "FIX":
            d = f.get("kin", "?")
            out["decisions"][d] = out["decisions"].get(d, 0) + 1
            cam = pose(f.get("cam"))
            cur = pose(f.get("cur"))
            kin = pose(f.get("shadow"))
            try:
                tags = int(f.get("tags", "0"))
            except ValueError:
                tags = 0
            if cam and cur and kin and tags >= 2 and f.get("own") == "yes":
                out["fix_cur"].append(dist(cur, cam))
                out["fix_kin"].append(dist(kin, cam))
        elif kind == "TICK":
            if where != "teleop":
                continue                 # AUTO: ours is the bare odometry, so its wobble is 0 by definition
            try:
                still = abs(float(f.get("speed", "nan"))) < STILL_SPEED_IN_S and abs(float(f.get("turn", "nan"))) < STILL_TURN_DEG_S
            except ValueError:
                still = False
            cur = pose(f.get("cur"))
            kin = pose(f.get("shadow"))
            odom = pose(f.get("odom"))
            if still and cur and kin and odom:
                if prev_still is not None:
                    pc, pk, po = prev_still
                    moved = dist(odom, po)       # the odometry's own drift between the lines
                    out["still_cur"].append(max(0.0, dist(cur, pc) - moved))
                    out["still_kin"].append(max(0.0, dist(kin, pk) - moved))
                prev_still = (cur, kin, odom)
            else:
                prev_still = None
        elif kind in ("START", "ODOM_SET", "HEADING", "MODE"):
            prev_still = None
    return out


def merge(parts):
    total = {k: [] for k in KEYS}
    total["decisions"] = {}
    for p in parts:
        for k in KEYS:
            total[k] += p[k]
        for d, n in p["decisions"].items():
            total["decisions"][d] = total["decisions"].get(d, 0) + n
    return total


def report(a, title, details, paired=True):
    print("== " + title)
    if paired:
        print("  At each AprilTag reset, distance to the camera as the robot stopped (in):")
        print("    ours    " + fmt(stats(a["reset_cur"])))
        print("    Kinetic " + fmt(stats(a["reset_kin"])))
        print("  Every 2+ tag camera image, distance to it (in):")
        print("    ours    " + fmt(stats(a["fix_cur"])))
        print("    Kinetic " + fmt(stats(a["fix_kin"])))
        if a["still_cur"] or a["still_kin"]:
            print("  Standing still, wobble per log line (in):")
            print("    ours    " + fmt(stats(a["still_cur"])))
            print("    Kinetic " + fmt(stats(a["still_kin"])))
    else:
        print("  Steered by Kinetic: the two are not independent. At each AprilTag reset, distance to the camera (in):")
        print("    steering " + fmt(stats(a["reset_steer"])))
    if a["decisions"]:
        total = sum(a["decisions"].values())
        parts = ", ".join("%s %d" % (k, v) for k, v in sorted(a["decisions"].items(), key=lambda kv: -kv[1]))
        print("  Kinetic camera decisions (%d images): %s" % (total, parts))
    if details and a["resets"]:
        print("  Resets (time s, where, applied, ours off, Kinetic off):")
        for t, where, applied, cam, cur, kin in a["resets"]:
            co = "%.2f" % dist(cur, cam) if cam and cur else "?"
            ko = "%.2f" % dist(kin, cam) if cam and kin else "?"
            print("    %7.2f  %-6s %-16s ours %6s  Kinetic %6s" % (t, where, applied, co, ko))
    print()


def teleop_verdict(a):
    cur = stats(a["reset_cur"])
    kin = stats(a["reset_kin"])
    n = min(cur["n"] if cur else 0, kin["n"] if kin else 0)
    if n < MIN_STOPS:
        return "NOT ENOUGH DATA: %d TeleOp shooting stops with both filters (want %d+). Do more RT stops in front of the tags." % (n, MIN_STOPS)
    if kin["median"] <= cur["median"] - BETTER_BY_IN and kin["p90"] <= cur["p90"]:
        return ("KINETIC IS BETTER: median %.2f vs ours %.2f in, p90 %.2f vs %.2f in. Try POSE_FILTER = KINETIC on the field."
                % (kin["median"], cur["median"], kin["p90"], cur["p90"]))
    if cur["median"] <= kin["median"]:
        return "KEEP OURS: median %.2f vs Kinetic %.2f in." % (cur["median"], kin["median"])
    return ("ABOUT THE SAME: median ours %.2f vs Kinetic %.2f in (Kinetic must be %.1f in better and no worse at p90). Keep ours."
            % (cur["median"], kin["median"], BETTER_BY_IN))


def auto_verdict(cur_runs, kin_runs):
    cur = stats(cur_runs["reset_steer"]) if cur_runs else None
    kin = stats(kin_runs["reset_steer"]) if kin_runs else None
    if not kin:
        return "NO KINETIC AUTO RUNS: run some AUTO routes with POSE_FILTER = KINETIC to compare the odometry at each stop."
    if not cur:
        return "NO CURRENT AUTO RUNS to compare with."
    if min(cur["n"], kin["n"]) < MIN_STOPS:
        return "NOT ENOUGH DATA: %d CURRENT and %d KINETIC AUTO stops (want %d+ each)." % (cur["n"], kin["n"], MIN_STOPS)
    if kin["median"] <= cur["median"] - BETTER_BY_IN and kin["p90"] <= cur["p90"]:
        return ("KINETIC RESETS ARE BETTER: the odometry arrives %.2f in off (median) vs %.2f in with the camera reset."
                % (kin["median"], cur["median"]))
    return ("KEEP THE CAMERA RESET: the odometry arrives %.2f in off (median) with it vs %.2f in with Kinetic resets."
            % (cur["median"], kin["median"]))


def main(argv):
    if len(argv) < 2 or argv[1] in ("-h", "--help"):
        print(__doc__)
        return 1
    runs = read_runs(list(files(argv[1:])))
    if not runs:
        print("No PoseCmp lines found. Pull the logs after running the new APK (TeleOp or AUTO).")
        return 1
    groups = {}
    for i, r in enumerate(runs, 1):
        where, flt = run_kind(r["entries"])
        a = analyze(r["entries"], where)
        groups.setdefault((where, flt), []).append(a)
        span = r["entries"][-1][0] - r["entries"][0][0]
        report(a, "Run %d (%s, %.0f s, %s, %s)" % (i, r["file"], span, where, flt), True, paired=(flt == "CURRENT"))
    teleop = merge(groups.get(("teleop", "CURRENT"), []))
    auto_cur = merge(groups.get(("auto", "CURRENT"), []))
    auto_kin = merge(groups.get(("auto", "KINETIC"), []))
    if groups.get(("teleop", "CURRENT")):
        report(teleop, "ALL TELEOP RUNS, ours steering (%d)" % len(groups[("teleop", "CURRENT")]), False)
    if groups.get(("teleop", "KINETIC")):
        report(merge(groups[("teleop", "KINETIC")]), "ALL TELEOP RUNS, Kinetic steering (%d)" % len(groups[("teleop", "KINETIC")]),
               False, paired=False)
    if groups.get(("auto", "CURRENT")):
        report(auto_cur, "ALL AUTO RUNS, camera resets (%d) - for information: Kinetic used images on the drive in"
               % len(groups[("auto", "CURRENT")]), False)
    if groups.get(("auto", "KINETIC")):
        report(auto_kin, "ALL AUTO RUNS, Kinetic resets (%d)" % len(groups[("auto", "KINETIC")]), False, paired=False)
    other = [k for k in groups if k[0] not in ("teleop", "auto")]
    if other:
        print("Runs with no MODE line and no resets (not in the verdicts): %d" % sum(len(groups[k]) for k in other))
    print("TeleOp verdict: " + teleop_verdict(teleop))
    print("AUTO verdict:   " + auto_verdict(auto_cur if groups.get(("auto", "CURRENT")) else None,
                                            auto_kin if groups.get(("auto", "KINETIC")) else None))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
