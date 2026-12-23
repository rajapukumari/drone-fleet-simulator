"""
app.py
======
Flask entry point for the Multi-Objective Autonomous Drone Fleet Mission
Planning Simulator.

The heavy lifting (path finding, assignment, routing, de-conflicting) lives in
the `optimizer` package; this file only wires it to a small JSON API and serves
the single-page front-end.

Run:
    pip install -r requirements.txt
    python app.py
    -> open http://127.0.0.1:5000
"""

import json
import math
import os

from flask import Flask, jsonify, render_template, request

from optimizer.route_planning import build_blocked, build_matrices, point_in_any_zone, CLEARANCE
from optimizer.task_assignment import plan_greedy
from optimizer.genetic_algorithm import plan_optimized, evaluate
from optimizer.conflict_detection import resolve_conflicts

app = Flask(__name__)

DATA_FILE = os.path.join(os.path.dirname(__file__), "data", "sample_data.json")

# ----------------------------------------------------------------------------
# In-memory world state
# ----------------------------------------------------------------------------
STATE = {
    "world": None,
    "result": None,      # last computed plan (raw, internal representation)
    "blocked": None,     # rasterised no-fly grid
    "zone_sig": None,    # signature of the zone layout (cache invalidation)
    "path_cache": {},    # A* path cache shared across re-plans
    "task_seq": 0,       # incrementing id counter for new tasks
}


def load_world():
    with open(DATA_FILE, "r", encoding="utf-8") as fh:
        return json.load(fh)


def init_state():
    STATE["world"] = load_world()
    STATE["result"] = None
    STATE["blocked"] = None
    STATE["zone_sig"] = None
    STATE["path_cache"] = {}
    STATE["task_seq"] = len(STATE["world"]["tasks"])


# ----------------------------------------------------------------------------
# Planning orchestration
# ----------------------------------------------------------------------------
def update_ranges(world):
    """Effective range scales with the remaining battery."""
    for d in world["drones"]:
        d["range"] = d["baseRange"] * (d["battery"] / 100.0)


def build_ctx(world):
    """Assemble everything the planner needs (nodes, distance/poly matrices)."""
    update_ranges(world)

    sig = json.dumps(world["zones"], sort_keys=True)
    if STATE["blocked"] is None or STATE["zone_sig"] != sig:
        STATE["blocked"] = build_blocked(world["zones"])
        STATE["path_cache"] = {}
        STATE["zone_sig"] = sig

    nodes = [{"x": world["depot"]["x"], "y": world["depot"]["y"]}]
    nodes += [{"x": t["x"], "y": t["y"]} for t in world["tasks"]]

    D, P = build_matrices(nodes, STATE["blocked"], world["zones"], STATE["path_cache"])
    return {"nodes": nodes, "D": D, "P": P,
            "tasks": world["tasks"], "drones": world["drones"]}


def run_plan(world):
    """Baseline + optimised plan + conflict resolution."""
    ctx = build_ctx(world)

    greedy_assign = plan_greedy(ctx)
    greedy_metrics = evaluate(greedy_assign, ctx)

    opt = plan_optimized(ctx, time_budget_ms=320.0)
    opt_metrics = opt["metrics"]

    resolved = resolve_conflicts(opt_metrics["route_info"])

    return {
        "baseline": {"assignment": greedy_assign, "metrics": greedy_metrics},
        "optimized": {"assignment": opt["assignment"], "metrics": opt_metrics,
                      "runtime": opt["runtime"], "generations": opt["generations"],
                      "population": opt["population"]},
        "resolved": resolved,
    }


# ----------------------------------------------------------------------------
# Serialisation helpers
# ----------------------------------------------------------------------------
def _num(v, digits=2):
    return None if not math.isfinite(v) else round(v, digits)


def metric_json(m):
    return {
        "coverage": round(m["coverage"], 4),
        "makespan": _num(m["makespan"]),
        "energy": _num(m["energy"]),
        "violations": m["violations"],
        "conflicts": m["conflicts"],
        "covNum": m["cov_num"],
        "covDen": m["cov_den"],
        "conflictList": m["conflict_list"],
    }


def routes_json(routes, tasks):
    out = []
    for r in routes:
        out.append({
            "drone": r["drone"]["name"],
            "color": r["drone"]["color"],
            "sensor": r["drone"]["sensor"],
            "speed": r["drone"]["speed"],
            "poly": [[round(p[0], 2), round(p[1], 2)] for p in (r["poly"] or [])],
            "time": _num(r["time"]),
            "length": _num(r["length"]),
            "energy": _num(r["energy"]),
            "feasible": bool(r["feasible"]),
            "taskIds": [tasks[i]["id"] for i in r["tasks_local"]],
            "prio": r["prio"],
            "delay": round(r.get("delay", 0.0), 2),
        })
    return out


def assignment_json(assignment, tasks, drones):
    return {tasks[i]["id"]: (drones[a]["name"] if a >= 0 else None)
            for i, a in enumerate(assignment)}


def serialize(world, result, scenario=None):
    b, o, res = result["baseline"], result["optimized"], result["resolved"]
    payload = {
        "world": {
            "depot": world["depot"],
            "minSep": world.get("minSep", 7),
            "drones": world["drones"],
            "tasks": world["tasks"],
            "zones": world["zones"],
        },
        "result": {
            "baseline": {"metrics": metric_json(b["metrics"]),
                         "routes": routes_json(b["metrics"]["route_info"], world["tasks"])},
            "optimized": {"metrics": metric_json(o["metrics"]),
                          "routes": routes_json(o["metrics"]["route_info"], world["tasks"]),
                          "runtime": round(o["runtime"], 1),
                          "generations": o["generations"],
                          "population": o["population"]},
            "resolved": {"routes": routes_json(res["route_info"], world["tasks"]),
                         "before": res["before"], "after": res["after"],
                         "applied": res["applied"]},
            "assignment": assignment_json(o["assignment"], world["tasks"], world["drones"]),
        },
    }
    if scenario is not None:
        payload["scenario"] = scenario
    return payload


def replan_payload(scenario=None):
    STATE["result"] = run_plan(STATE["world"])
    return serialize(STATE["world"], STATE["result"], scenario)


def ensure_plan():
    if STATE["result"] is None:
        STATE["result"] = run_plan(STATE["world"])


# ----------------------------------------------------------------------------
# Routes
# ----------------------------------------------------------------------------
@app.route("/")
def index():
    return render_template("index.html")


@app.get("/api/state")
def api_state():
    ensure_plan()
    return jsonify(serialize(STATE["world"], STATE["result"]))


@app.post("/api/replan")
def api_replan():
    return jsonify(replan_payload())


@app.post("/api/reset")
def api_reset():
    init_state()
    return jsonify(replan_payload())


@app.post("/api/task")
def api_task():
    data = request.get_json(force=True)
    x, y = float(data["x"]), float(data["y"])
    if point_in_any_zone(x, y, STATE["world"]["zones"], CLEARANCE):
        return jsonify({"error": "Cannot place a task inside a no-fly zone."}), 400

    STATE["task_seq"] += 1
    task = {
        "id": "T" + str(STATE["task_seq"]),
        "x": round(x),
        "y": round(y),
        "priority": int(data.get("priority", 3)),
        "sensor": data.get("sensor", "any"),
    }
    STATE["world"]["tasks"].append(task)
    return jsonify(replan_payload())


@app.post("/api/task/delete")
def api_delete_task():
    """Delete one task and immediately rebuild assignments and routes."""
    data = request.get_json(force=True) or {}
    task_id = str(data.get("id", "")).strip()
    if not task_id:
        return jsonify({"error": "Task id is required."}), 400

    tasks = STATE["world"]["tasks"]
    original_count = len(tasks)
    STATE["world"]["tasks"] = [task for task in tasks if task["id"] != task_id]

    if len(STATE["world"]["tasks"]) == original_count:
        return jsonify({"error": f"Task {task_id} was not found."}), 404

    return jsonify(replan_payload())


@app.post("/api/priority")
def api_priority():
    data = request.get_json(force=True)
    for t in STATE["world"]["tasks"]:
        if t["id"] == data["id"]:
            t["priority"] = int(data["priority"])
            break
    return jsonify(replan_payload())


@app.post("/api/zone")
def api_zone():
    data = request.get_json(force=True)
    STATE["world"]["zones"].append(data)
    return jsonify(replan_payload())


@app.post("/api/battery")
def api_battery():
    data = request.get_json(force=True)
    for d in STATE["world"]["drones"]:
        if d["name"] == data["name"]:
            d["battery"] = float(data["battery"])
            break
    return jsonify(replan_payload())


@app.post("/api/scenario")
def api_scenario():
    """Judge demo: add an urgent inspection point AND block a route, then re-plan."""
    ensure_plan()
    before = STATE["result"]["optimized"]["metrics"]
    before_snap = {
        "coverage": round(before["coverage"], 4),
        "makespan": _num(before["makespan"]),
        "energy": _num(before["energy"]),
        "violations": before["violations"],
        "conflicts": before["conflicts"],
    }

    STATE["task_seq"] += 1
    STATE["world"]["tasks"].append({
        "id": "T" + str(STATE["task_seq"]),
        "x": 62, "y": 92, "priority": 5, "sensor": "any",
    })
    STATE["world"]["zones"].append({"type": "rect", "x": 58, "y": 40, "w": 10, "h": 24})

    payload = replan_payload()
    payload["scenario"] = {"before": before_snap}
    return jsonify(payload)


# ----------------------------------------------------------------------------
if __name__ == "__main__":
    init_state()
    app.run(host="127.0.0.1", port=5000, debug=True)
