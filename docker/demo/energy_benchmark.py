#!/usr/bin/env python3
"""
OSRR replication benchmark for the PDRA paper (IROS 2020), Table I proxy.

Builds PUFFER scenarios with the upstream generator
(mosaic_schedulers.common.examples.PUFFER: the software network of Fig. 3 of the
paper: housekeeping chain image -> VO localization -> plan path -> drive command
on every robot, optional science chain take -> analyze -> store sample on robots in
a science zone, plus a powerful base station), turns them into MOSAIC JSON problems
with the upstream MILPProblemGenerator, and compares three allocations:

  * PDRA/MOSAIC: the time-invariant MILP task allocator (Problem (2) of the paper,
    mosaic_schedulers.schedulers.ti_milp) solved with open solvers (SCIP 9 via
    pyscipopt and GLPK via pyglpk; CPLEX/Gurobi are NOT used);
  * selfish: same MILP, but every computational task may only run on its own robot
    (except store_sample, which runs on the base station, as in the paper);
  * naive: every robot executes all of its tasks on board (store on base station).

CPU time [s per planning period] = sum of ComputationTime of the assigned tasks,
energy [model units] = sum of EnergyCost of the assigned tasks (the generator sets
EnergyCost = ComputationTime / horizon; link energy costs are 0 in the generator).
This is an analytic, per-period evaluation of the allocations, NOT the paper's
6-minute agent-based simulation (that simulator is not in the repository).
"""
import argparse
import copy
import json
import random
import sys
import time
import warnings

warnings.filterwarnings("ignore")

from mosaic_schedulers.common.examples.PUFFER import ScenarioGenerator as SG
from mosaic_schedulers.common.examples.PUFFER.MILPProblemGenerator import MOSAICProblem
from mosaic_schedulers.schedulers import ti_milp

BIG_LOAD = 1e3  # makes an assignment infeasible (load > MaxComputationLoad = 1)


def owner(task):
    return task.split(':')[0]


def make_problem(seed, n_puffers, p_science):
    random.seed(seed)
    sc = json.loads(SG.create_scenario(num_puffers=n_puffers, base_station=True,
                                       science_zone_probability=p_science,
                                       science_samples_per_puffer=1))
    # Hybrid cost: science reward (10/20 per task) dominates, energy breaks ties.
    sc["CostFunction"] = {"energy": 1.0, "total_task_reward": 1.0, "total_time": 0.0}
    J = json.loads(MOSAICProblem(json.dumps(sc), minBandwidth=0.).createJSON())
    J["Options"]["CostFunction"] = sc["CostFunction"]
    return sc, J


def selfish(J):
    S = copy.deepcopy(J)
    load = S["AgentCapabilities"]["ComputationLoad"]
    for task, per_agent in load.items():
        for agent in per_agent:
            allowed = (agent == owner(task)) or (
                'store_sample' in task and agent == 'base_station')
            if not allowed:
                per_agent[agent] = BIG_LOAD
    return S


def naive_alloc(J):
    alloc = {}
    for task in J["Tasks"]["OptionalTasks"]:
        alloc[task] = 'base_station' if 'store_sample' in task else owner(task)
    return alloc


def metrics(J, alloc, transfers=0.0):
    ct = J["AgentCapabilities"]["ComputationTime"]
    ec = J["AgentCapabilities"]["EnergyCost"]
    step = J["Time"]["TimeStep"]
    cpu = sum(float(ct[t][a]) * step for t, a in alloc.items())
    en = sum(float(ec[t][a]) for t, a in alloc.items())
    cnt = {k: sum(1 for t in alloc if k in t) for k in ('take_sample', 'analyze_sample', 'store_sample')}
    offl = sum(1 for t, a in alloc.items() if a != owner(t) and 'store_sample' not in t)
    return {"cpu_s": cpu, "energy": en, "taken": cnt['take_sample'], "analyzed": cnt['analyze_sample'],
            "stored": cnt['store_sample'], "offloaded": offl, "data_Mb": transfers}


def solve(J, solver, tlimit):
    t0 = time.time()
    out = ti_milp.JSONSolver(json.dumps(J), solver=solver, TimeLimit=tlimit).schedule()
    dt = time.time() - t0
    if out is None:
        return None, dt
    tasks = json.loads(out)["tasks"]
    alloc = {t["id"]: t["params"]["agent"] for t in tasks if t["id"] != "transfer_data"}
    thor = J["Time"]["Thor"]
    data = sum(t["params"]["bandwidth"] * thor for t in tasks
               if t["id"] == "transfer_data" and t["params"]["transmitter"] != t["params"]["receiver"])
    return metrics(J, alloc, data), dt


def fmt(name, m):
    return "{:<14s} CPU {:7.1f} s  energy {:6.3f}  samples taken/analyzed/stored {:2d}/{:2d}/{:2d}  offloaded {:2d}  data {:6.1f} Mb".format(
        name, m["cpu_s"], m["energy"], m["taken"], m["analyzed"], m["stored"], m["offloaded"], m["data_Mb"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5])
    ap.add_argument("--puffers", type=int, default=9)
    ap.add_argument("--p-science", type=float, default=0.5)
    ap.add_argument("--time-limit", type=float, default=60.)
    ap.add_argument("--solvers", nargs="+", default=["SCIP", "GLPK"])
    a = ap.parse_args()

    tot = {k: {"cpu_s": 0., "energy": 0.} for k in ("mosaic", "selfish", "naive")}
    ok = True
    for seed in a.seeds:
        sc, J = make_problem(seed, a.puffers, a.p_science)
        nsci = sum(1 for s in sc["AgentStates"].values() if s.get("in_science_zone"))
        print("=== seed {}: {} robots + base station, {} in science zone, {} tasks".format(
            seed, a.puffers, nsci, len(J["Tasks"]["OptionalTasks"])))
        res = {}
        for solver in a.solvers:
            m, dt = solve(J, solver, a.time_limit)
            if m is None:
                print("  MOSAIC/{}: infeasible or failed ({:.2f}s)".format(solver, dt)); ok = False; continue
            print("  " + fmt("MOSAIC/" + solver, m) + "  solve {:.2f}s".format(dt))
            res[solver] = m
        if len(res) == 2:
            a1, a2 = list(res.values())
            same = abs(a1["energy"] - a2["energy"]) < 1e-6 and abs(a1["cpu_s"] - a2["cpu_s"]) < 1e-6
            print("  SCIP vs GLPK: identical energy/CPU of optimal allocation: {}".format(same))
        ms, dts = solve(selfish(J), a.solvers[0], a.time_limit)
        print("  " + fmt("selfish/" + a.solvers[0], ms) + "  solve {:.2f}s".format(dts))
        mn = metrics(J, naive_alloc(J))
        print("  " + fmt("naive", mn))
        mm = res[a.solvers[0]]
        for k, m in (("mosaic", mm), ("selfish", ms), ("naive", mn)):
            tot[k]["cpu_s"] += m["cpu_s"]; tot[k]["energy"] += m["energy"]
        print("  reduction vs naive: energy {:.1f}%  CPU {:.1f}%".format(
            100 * (1 - mm["energy"] / mn["energy"]), 100 * (1 - mm["cpu_s"] / mn["cpu_s"])))

    e_red = 100 * (1 - tot["mosaic"]["energy"] / tot["naive"]["energy"])
    c_red = 100 * (1 - tot["mosaic"]["cpu_s"] / tot["naive"]["cpu_s"])
    e_red_s = 100 * (1 - tot["mosaic"]["energy"] / tot["selfish"]["energy"])
    c_red_s = 100 * (1 - tot["mosaic"]["cpu_s"] / tot["selfish"]["cpu_s"])
    print("=== TOTAL over {} scenarios: MOSAIC vs naive: energy -{:.1f}%, CPU -{:.1f}%; MOSAIC vs selfish: energy -{:.1f}%, CPU -{:.1f}%".format(
        len(a.seeds), e_red, c_red, e_red_s, c_red_s))
    print("    (paper Table I, stationary scenario: PDRA vs naive energy -59% (6042 vs 14750 J), CPU -49% (1022 vs 2004 s))")
    passed = ok and e_red > 0 and c_red > 0
    print("[bench] RESULT: {}".format("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
