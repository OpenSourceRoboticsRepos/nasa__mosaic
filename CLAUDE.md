# CLAUDE.md

## What this is

NASA/JPL **MOSAIC** repository: MILP schedulers / task allocators for sharing computational
tasks in heterogeneous multi-robot networks, plus the **Pluggable Distributed Resource
Allocator (PDRA)**, a ROS 1 middleware that intercepts an executive's action requests and
routes them to local or remote resources according to a resource-allocation map
(Rossi, Vaquero et al., "The Pluggable Distributed Resource Allocator (PDRA): a Middleware for
Distributed Computing in Mobile Robotic Networks", IROS 2020, arXiv:2003.13813).

- `schedulers/` - Python package `mosaic_schedulers` (pip-installable, `setup.py`).
  - `schedulers/ti_milp` - time-invariant MILP task allocator (Problem (2) of the PDRA paper); back-ends GLPK (pyglpk), SCIP (pyscipopt), CPLEX.
  - `schedulers/tv_milp` - time-varying MILP scheduler (ICAPS 2019); back-ends GLPK, SCIP, CPLEX, PuLP (CBC).
  - `schedulers/heft`, `schedulers/ti_milp_heft` - HEFT and TI-MILP+HEFT.
  - `common/examples/PUFFER` - PUFFER scenario generator and problem generators (software network of Fig. 3 of the paper).
  - `common/utilities/MOSAIC_server.py` - Flask JSON service (used by the upstream Dockerfile).
- `distributed_resource_allocator/` - catkin package `pdra` (ROS 1, Python 2 era).
  - `src/pdra/` - core: `dispatcher.py` (Dispatcher, `where_to_process`), `obligation_handlers.py`, `resource_handlers.py`, `comm_handlers.py`, `core.py` (Obligation/Result dispatchables), `rac.py` (resource allocation matchers).
  - `src/tests/` - test nodes: activity planner, autonomy brain, dispatcher, resources, world state monitor, DTN simulators (need an external `mosaic_routers` package that is not public).
  - `launch/` - `single_agent.launch`, `test_network.launch` (3 agents), `ion_single_agent.launch` (ION DTN, not available).
  - `msg/`, `action/` - `CommData`, `RequestResource`, `RequestChain`.
- `examples/` - `static_demo.py`, `example_scenarios.ipynb` (ICAPS 2019 static demo).

## Build / run (native)

```bash
pip3 install ./schedulers                 # plus numpy, pulp, networkx<2.4, matplotlib, glpk, pyscipopt
# ROS 1: put distributed_resource_allocator in a catkin workspace as package `pdra`, catkin_make
roslaunch pdra test_network.launch
```
The PDRA code is Python 2 (`iteritems`, `Queue`, implicit relative imports); ROS Noetic needs a 2to3 pass.

## Docker (replication)

Upstream `schedulers/Dockerfile` + `Dockerfile_requirements` are kept untouched but cannot be built:
they run `schedulers/docker_resources/install_scripts/*.sh`, which are not in the repository, and expect a
manually downloaded SCIP 6.0.1 source tree.

`docker/Dockerfile.demo` (ROS Noetic, Python 3, CPU only):
- installs `mosaic_schedulers` with open solvers only: GLPK (`glpk==0.4.8` pyglpk), SCIP 9 (`pyscipopt==5.1.1` wheel), CBC (PuLP); no CPLEX/Gurobi;
  pins `networkx==2.3` (code uses `G.node`) and `numpy==1.23.5` (networkx 2.3 uses `np.int`);
- copies `distributed_resource_allocator` into `/catkin_ws/src/pdra`, converts the copy with 2to3, `catkin_make -j3`;
- adds the OSRR demo nodes from `docker/demo/pdra_demo/` to the image copy of the package:
  `osrr_resource.py` (simulated resource with agent-dependent execution time, returns the JSON
  statistics that `tests/rhandlers.py` expects), `osrr_rac.py` (RAC node: `naive` all-on-board
  allocation or MOSAIC `ti_milp` allocation solved with SCIP), `osrr_network.launch` (3 agents).

```bash
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/nasa__mosaic:demo .
docker run --rm --cpus=3 --name osrr_mosaic -e ROS_DOMAIN_ID=318 osrr/nasa__mosaic:demo     # all parts
docker run --rm --cpus=3 osrr/nasa__mosaic:demo /demo/run_demo.bash tests|bench|pdra
```
`docker/demo/run_demo.bash` runs (1) the ti_milp/tv_milp unit tests, (2) `energy_benchmark.py`
(5 seeded 9-robot + base-station PUFFER scenarios: MOSAIC MILP vs selfish vs naive CPU/energy,
SCIP vs GLPK), (3) the PDRA ROS network twice (naive, MOSAIC) and compares the CPU/energy of the
executed resources; prints `[demo] RESULT: PASS|FAIL`. ROS master port = 11300+ROS_DOMAIN_ID.
