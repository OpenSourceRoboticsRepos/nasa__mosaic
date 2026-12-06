#!/usr/bin/env python3
"""OSRR replication: resource-allocation (RAC) node for the PDRA demo.

Publishes the task -> executing-agent map on /<agent>/distware/rac/output for
every agent (the topic the upstream TestDispatcher listens to).

  mode=naive : every robot runs all of its own activities on board
               (store on the base station), the paper's naive baseline;
  mode=mosaic: the map is the optimal solution of the MOSAIC time-invariant MILP
               task allocator (mosaic_schedulers.schedulers.ti_milp, Problem (2)
               of the paper), solved with the open-source SCIP solver.

Upstream rac.py (img_nav_drive_resource_allocation_matcher) imports
mosaic_schedulers.common.examples.nav_plan_drive, which is not in the
repository, so this node builds the MILP problem itself for the activity plan
published by the upstream tests/test_activity_planner.py.
"""
import json
import rospy
from std_msgs.msg import String

ROBOTS = ['node_91', 'node_92']
BASE = 'base_station'
AGENTS = ROBOTS + [BASE]
# activity -> (time on robot [s], time on base [s] or None, product size [Mb],
#              prerequisite, may run on another robot)
ACT = {
    'img':     (3.0, None, 8.0, None, False),    # needs the robot's camera
    'nav':     (10.0, 1.0, 0.1, 'img', True),    # VO localization + path planning
    'drive':   (0.1, None, 0.1, 'nav', False),   # needs the robot's wheels
    'process': (10.0, 1.0, 1.0, None, True),     # sample analysis
    'store':   (None, 0.1, 0.1, 'process', False),  # archive on base station
}
THOR = 60.0


def allowed_time(act, robot, agent):
    t_r, t_b, _, _, movable = ACT[act]
    if agent == BASE:
        return t_b
    if agent == robot:
        return t_r
    return t_r if movable else None


def naive():
    return {'{}:{}'.format(r, a): (BASE if a == 'store' else r) for r in ROBOTS for a in ACT}


def mosaic(bandwidth):
    from mosaic_schedulers.schedulers import ti_milp
    tasks = ['{}:{}'.format(r, a) for r in ROBOTS for a in ACT]
    CT, CL, EC = {}, {}, {}
    for t in tasks:
        r, a = t.split(':')
        CT[t], CL[t], EC[t] = {}, {}, {}
        for ag in AGENTS:
            tt = allowed_time(a, r, ag)
            CT[t][ag] = tt if tt is not None else THOR
            CL[t][ag] = 1.0 if tt is not None else 1e3   # load > 1: not allowed
            EC[t][ag] = (tt if tt is not None else THOR) / THOR
    dep = {t: ([[t.split(':')[0] + ':' + ACT[t.split(':')[1]][3]]] if ACT[t.split(':')[1]][3] else [[]])
           for t in tasks}
    J = {
        "Tasks": {"OptionalTasks": {t: False for t in tasks},
                  "TaskReward": {t: 0. for t in tasks},
                  "ProductsSize": {t: ACT[t.split(':')[1]][2] for t in tasks},
                  "DependencyList": dep, "IncompatibleTasks": [],
                  "MaxLatency": {t: ({d[0]: 999. for d in dep[t] if d}) for t in tasks}},
        "AgentCapabilities": {"ComputationTime": CT, "ComputationLoad": CL, "EnergyCost": EC,
                              "MaxComputationLoad": {a: 1. for a in AGENTS},
                              "LinkComputationalLoadIn": {a: {b: 0.02 for b in AGENTS} for a in AGENTS},
                              "LinkComputationalLoadOut": {a: {b: 0.02 for b in AGENTS} for a in AGENTS}},
        "CommunicationNetwork": [{"origin": a, "destination": b, "bandwidth": (11. if a == b else bandwidth),
                                  "energy_cost": 0.0, "latency": 0.001, "time_start": 0.,
                                  "time_end": 1e300} for a in AGENTS for b in AGENTS],
        "Time": {"Thor": THOR, "TimeStep": 1},
        "Options": {"CostFunction": {"energy": 1.0, "total_task_reward": 0.0, "total_time": 0.0}},
    }
    out = ti_milp.JSONSolver(json.dumps(J), solver='SCIP', TimeLimit=30).schedule()
    sched = json.loads(out)['tasks']
    return {t['id']: t['params']['agent'] for t in sched if t['id'] != 'transfer_data'}


if __name__ == '__main__':
    rospy.init_node('osrr_rac')
    mode = rospy.get_param('~mode', 'mosaic')
    bw = float(rospy.get_param('~bandwidth', 5.5))
    alloc = naive() if mode == 'naive' else mosaic(bw)
    rospy.loginfo('[osrr_rac] mode=%s allocation=%s', mode, json.dumps(alloc, sort_keys=True))
    print('[osrr-alloc] mode={} {}'.format(mode, json.dumps(alloc, sort_keys=True)), flush=True)
    pubs = [rospy.Publisher('/{}/distware/rac/output'.format(a), String, queue_size=1, latch=True)
            for a in AGENTS]
    rate = rospy.Rate(1)
    while not rospy.is_shutdown():
        for p in pubs:
            p.publish(json.dumps(alloc))
        rate.sleep()
