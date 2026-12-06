#!/usr/bin/env python3
"""OSRR replication: simulated computational resource for the PDRA demo.

Same action interface as upstream src/tests/test_resource.py, but
 * the execution time depends on the executing agent (PUFFER vs. base station,
   numbers from Fig. 3 of the PDRA paper), and
 * the result is the JSON document {"result": ..., "statistics": {...}} that the
   upstream tests/rhandlers.py:TestResourceHandler.log_request_done expects
   (upstream test_resource.py returns the bare string 'Succeeded', which makes
   the resource handler crash with a JSONDecodeError).
Every execution prints one '[osrr-stat]' line used by run_demo.bash.
"""
import json
import time

import actionlib
import rospy
from pdra.msg import RequestResourceAction, RequestResourceResult


class SimResource(object):
    def __init__(self, name, agent_id, duration, power):
        self.name, self.agent_id, self.duration, self.power = name, agent_id, duration, power
        self.server = actionlib.SimpleActionServer(
            name, RequestResourceAction, execute_cb=self.execute, auto_start=False)
        self.server.start()

    def execute(self, goal):
        t0 = time.time()
        cpu0 = time.process_time()
        end = t0 + self.duration
        while time.time() < end and not rospy.is_shutdown():
            if self.server.is_preempt_requested():
                self.server.set_preempted(RequestResourceResult(result=json.dumps(
                    {"result": "Preempted", "statistics": {}})))
                return
            time.sleep(min(0.05, max(0.0, end - time.time())))
        stats = {"agent": self.agent_id, "resource": self.name,
                 "sim_cpu_s": self.duration, "energy_J": self.duration * self.power,
                 "wall_s": time.time() - t0, "host_cpu_s": time.process_time() - cpu0}
        print("[osrr-stat] executor={} resource={} sim_cpu_s={:.2f} energy_J={:.2f}".format(
            self.agent_id, self.name, self.duration, self.duration * self.power), flush=True)
        self.server.set_succeeded(RequestResourceResult(result=json.dumps(
            {"result": "Succeeded", "statistics": stats})))


if __name__ == '__main__':
    rospy.init_node('resource')
    rid = rospy.get_param('~resource_id')
    aid = rospy.get_param('~agent_id')
    dur = float(rospy.get_param('~duration', 1.0))
    pw = float(rospy.get_param('~power', 1.0))
    SimResource(rid, aid, dur, pw)
    rospy.spin()
