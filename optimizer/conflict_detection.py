"""
conflict_detection.py
=====================
Separation / overlap conflict detection and resolution.

* `find_conflicts` samples every drone's position along its route over time and
  reports pairs that come closer than MIN_SEP.
* `resolve_conflicts` de-conflicts the plan by holding (delaying) the
  lower-priority drone of each conflicting pair.
"""

from optimizer.route_planning import point_at_dist, cumulative_lengths

MIN_SEP = 7.0      # minimum allowed separation distance (world units)
SAMPLE_STEP = 1.0  # seconds between position samples
HOLD_STEP = 2.5    # seconds added each time a drone is held
MAX_DELAY = 25.0   # cap on accumulated hold time


def find_conflicts(route_info):
    """Return {'count': int, 'list': [...]} of separation conflicts."""
    active = [r for r in route_info
              if r["feasible"] and r["poly"] and len(r["poly"]) > 1 and r["tasks_local"]]

    if not active:
        return {"count": 0, "list": []}

    info = [{"r": r, "cum": cumulative_lengths(r["poly"])} for r in active]

    tmax = max(o["r"]["time"] + o["r"].get("delay", 0.0) for o in info)

    seen, out = set(), []
    t = 1.0   # skip t=0: every drone shares the depot at launch (not a route conflict)
    while t <= tmax + 1e-9:
        pos = []
        for o in info:
            local = t - o["r"].get("delay", 0.0)
            if local < 0 or local > o["r"]["time"]:
                pos.append(None)
            else:
                pos.append(point_at_dist(o["r"]["poly"], o["cum"],
                                         local * o["r"]["drone"]["speed"]))

        for a in range(len(info)):
            for b in range(a + 1, len(info)):
                pa, pb = pos[a], pos[b]
                if pa is None or pb is None:
                    continue
                dist = ((pa[0] - pb[0]) ** 2 + (pa[1] - pb[1]) ** 2) ** 0.5
                if dist < MIN_SEP:
                    key = (info[a]["r"]["drone"]["name"], info[b]["r"]["drone"]["name"])
                    if key not in seen:
                        seen.add(key)
                        out.append({
                            "a": key[0], "b": key[1],
                            "time": round(t, 1), "dist": round(dist, 1),
                            "x": (pa[0] + pb[0]) / 2.0, "y": (pa[1] + pb[1]) / 2.0,
                        })
        t += SAMPLE_STEP

    return {"count": len(out), "list": out}


def resolve_conflicts(route_info):
    """Delay the lower-priority drone in each conflicting pair until clear.

    Returns {'route_info', 'before', 'after', 'applied'}.
    """
    info = [dict(r, delay=0.0) for r in route_info]
    before = find_conflicts(info)
    applied = []

    for _ in range(10):
        cf = find_conflicts(info)
        if cf["count"] == 0:
            break
        for c in cf["list"]:
            ra = next((x for x in info if x["drone"]["name"] == c["a"]), None)
            rb = next((x for x in info if x["drone"]["name"] == c["b"]), None)
            if ra is None or rb is None:
                continue
            victim = ra if ra["prio"] <= rb["prio"] else rb
            if victim["delay"] < MAX_DELAY:
                victim["delay"] = round(victim["delay"] + HOLD_STEP, 1)
                applied.append({"drone": victim["drone"]["name"], "delay": victim["delay"]})

    after = find_conflicts(info)
    return {"route_info": info, "before": before, "after": after, "applied": applied}
