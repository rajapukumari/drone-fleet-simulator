"""
task_assignment.py
==================
Task-to-drone assignment logic.

Contains:
* Sensor compatibility rules (a task written for a sensor type can only be
  flown by a drone carrying that sensor; "any" tasks are flyable by all).
* `plan_greedy` - the simple baseline: assign tasks in decreasing priority
  order, each to the compatible drone with the smallest insertion cost.
"""

import math

from optimizer.route_planning import solve_route


def sensor_ok(drone, task):
    """Can this drone satisfy the task's sensor requirement?"""
    return task["sensor"] == "any" or drone["sensor"] == task["sensor"]


def compatible_drones(task, drones):
    """Indices of drones able to fly the given task."""
    return [i for i, d in enumerate(drones) if sensor_ok(d, task)]


def plan_greedy(ctx):
    """Greedy nearest-task baseline.

    Returns a list `assignment` where assignment[i] is the drone index for
    task i (or -1 if the task could not be assigned within constraints).
    """
    tasks, drones, D = ctx["tasks"], ctx["drones"], ctx["D"]
    n = len(tasks)
    assignment = [-1] * n
    routes = [[] for _ in drones]

    # highest priority first
    order = sorted(range(n), key=lambda i: -tasks[i]["priority"])

    for i in order:
        best_d, best_delta = -1, math.inf
        for d in range(len(drones)):
            if not sensor_ok(drones[d], tasks[i]):
                continue
            cur = solve_route(0, [x + 1 for x in routes[d]], D)["length"]
            trial = solve_route(0, [x + 1 for x in routes[d] + [i]], D)["length"]
            if not math.isfinite(trial):
                continue
            if trial > drones[d]["range"] + 1e-6:      # battery / range constraint
                continue
            delta = trial - cur
            if delta < best_delta:
                best_delta, best_d = delta, d
        if best_d >= 0:
            assignment[i] = best_d
            routes[best_d].append(i)

    return assignment
