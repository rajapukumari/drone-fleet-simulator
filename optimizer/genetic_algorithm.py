"""
genetic_algorithm.py
====================
Multi-objective mission planner.

The chromosome is a task -> drone assignment vector (encoded as a list of drone
indices, -1 = unassigned). Routing is solved deterministically per drone with
the nearest-neighbour + 2-opt heuristic in route_planning, so the search only
has to optimise the assignment.

Objectives (combined into a single weighted cost):
    * priority-weighted coverage      (maximised)
    * makespan / completion time      (minimised)
    * total energy use                (minimised)
    * constraint violations           (minimised)
    * separation conflicts            (minimised)
"""

import math
import random
import time

from optimizer.route_planning import solve_route
from optimizer.task_assignment import plan_greedy, sensor_ok, compatible_drones
from optimizer.conflict_detection import find_conflicts

# objective weights: coverage dominates, then time/energy, then constraint terms
W_COV, W_TIME, W_ENERGY, W_VIOL, W_SEP = 3000, 1.2, 0.15, 300, 120


def evaluate(assignment, ctx):
    """Score a full assignment: metrics + per-drone route info."""
    nodes, D, P = ctx["nodes"], ctx["D"], ctx["P"]
    tasks, drones = ctx["tasks"], ctx["drones"]

    routes = [[] for _ in drones]
    cov_den = 0
    violations = 0

    for i, t in enumerate(tasks):
        cov_den += t["priority"]
        dr = assignment[i]
        if dr >= 0:
            if sensor_ok(drones[dr], t):
                routes[dr].append(i)
            else:
                violations += 1                      # sensor mismatch

    route_info = []
    makespan = 0.0
    energy = 0.0
    total_time = 0.0
    cov_num = 0

    for d, dr in enumerate(drones):
        node_idxs = [i + 1 for i in routes[d]]
        solved = solve_route(0, node_idxs, D)
        length = solved["length"]
        finite = math.isfinite(length)

        feasible = True
        if (not finite) or length > dr["range"] + 1e-6:
            feasible = False
            violations += 1

        time_s = length / dr["speed"] if finite else math.inf
        e_use = length * dr["energyRate"] if finite else math.inf
        if finite:
            makespan = max(makespan, time_s)
            energy += e_use
            total_time += time_s

        poly = None
        if finite:
            poly = [(nodes[0]["x"], nodes[0]["y"])]
            for k in range(1, len(solved["order"])):
                seg = P[solved["order"][k - 1]][solved["order"][k]]
                if seg:
                    poly.extend(seg[1:])

        prio = sum(tasks[i]["priority"] for i in routes[d])

        # tasks only count as covered if the drone can actually complete its route
        if feasible:
            for i in routes[d]:
                cov_num += tasks[i]["priority"]

        route_info.append({
            "drone": dr,
            "order": solved["order"],
            "length": length if finite else math.inf,
            "time": time_s,
            "energy": e_use,
            "feasible": feasible,
            "poly": poly,
            "tasks_local": routes[d],
            "prio": prio,
            "delay": 0.0,
        })

    coverage = cov_num / cov_den if cov_den > 0 else 1.0
    conf = find_conflicts(route_info)

    return {
        "assignment": list(assignment),
        "route_info": route_info,
        "makespan": makespan,
        "energy": energy,
        "total_time": total_time,
        "coverage": coverage,
        "violations": violations,
        "conflicts": conf["count"],
        "conflict_list": conf["list"],
        "cov_num": cov_num,
        "cov_den": cov_den,
    }


def cost_of(m):
    """Scalarised multi-objective cost (lower is better)."""
    return (W_COV * (1.0 - m["coverage"]) + W_TIME * m["makespan"] +
            W_ENERGY * m["energy"] + W_VIOL * m["violations"] + W_SEP * m["conflicts"])


# ----------------------------------------------------------------------------
# Genetic operators
# ----------------------------------------------------------------------------
def mutate_array(a, ctx):
    b = list(a)
    n = len(b)
    if n == 0:
        return b
    r = random.random()
    if r < 0.5:                                       # relocate a task
        i = random.randrange(n)
        comp = compatible_drones(ctx["tasks"][i], ctx["drones"])
        if comp:
            b[i] = random.choice(comp)
    elif r < 0.8:                                     # assign / unassign
        i = random.randrange(n)
        if b[i] >= 0 and random.random() < 0.5:
            b[i] = -1
        else:
            comp = compatible_drones(ctx["tasks"][i], ctx["drones"])
            if comp:
                b[i] = random.choice(comp)
    else:                                             # swap two tasks
        i, j = random.randrange(n), random.randrange(n)
        b[i], b[j] = b[j], b[i]
    return b


def repair(a, ctx):
    """Remove any sensor-incompatible assignments created by crossover/swap."""
    for i in range(len(a)):
        if a[i] >= 0 and not sensor_ok(ctx["drones"][a[i]], ctx["tasks"][i]):
            a[i] = -1
    return a


def crossover(p1, p2):
    return [p1[i] if random.random() < 0.5 else p2[i] for i in range(len(p1))]


def plan_optimized(ctx, time_budget_ms=320.0):
    """Multi-objective evolutionary search with a fixed wall-clock budget."""
    t0 = time.time() * 1000.0
    greedy = plan_greedy(ctx)

    POP, ELITE = 24, 6
    pop = [{"a": list(greedy), "m": evaluate(greedy, ctx)}]
    while len(pop) < POP:
        a = repair(mutate_array(greedy, ctx), ctx)
        pop.append({"a": a, "m": evaluate(a, ctx)})
    pop.sort(key=lambda x: cost_of(x["m"]))

    best = {"a": list(pop[0]["a"]), "m": pop[0]["m"]}
    gen = 0

    while (time.time() * 1000.0 - t0) < time_budget_ms and gen < 400:
        gen += 1
        elites = pop[:ELITE]
        nxt = [{"a": list(e["a"]), "m": e["m"]} for e in elites]
        while len(nxt) < POP:
            p1 = random.choice(elites)["a"]
            p2 = random.choice(elites)["a"]
            child = repair(mutate_array(crossover(p1, p2), ctx), ctx)
            nxt.append({"a": child, "m": evaluate(child, ctx)})
        pop = nxt
        pop.sort(key=lambda x: cost_of(x["m"]))
        if cost_of(pop[0]["m"]) < cost_of(best["m"]):
            best = {"a": list(pop[0]["a"]), "m": pop[0]["m"]}

    runtime = time.time() * 1000.0 - t0
    return {
        "assignment": best["a"],
        "metrics": best["m"],
        "runtime": runtime,
        "generations": gen,
        "population": POP,
    }
