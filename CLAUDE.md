# CLAUDE.md

## What this is

`tuw_multi_robot` (TU Wien) — ROS 1 packages for multi-robot route planning, the code of
B. Binder, F. Beck, F. König, M. Bader, "Multi Robot Route Planning (MRRP): Extended
Spatial-Temporal Prioritized Planning", IROS 2019. A pixel map is converted to a Voronoi
search graph (`tuw_voronoi_graph`), and `tuw_multi_robot_router` plans synchronized routes
for many robots with prioritized planning extended by a collision resolver (backtracking /
avoidance), a priority rescheduler and a speed rescheduler. Upstream branch `master` targets
ROS Noetic (README also mentions kinetic/melodic branches).

## Packages

- `tuw_voronoi_graph` — map -> Voronoi graph (`/segments`, `tuw_multi_robot_msgs/Graph`); also dxf/segment file loaders. Graph cached in `graph_cache_path`.
- `tuw_multi_robot_router` — the MRRP (`tuw_multi_robot_router_node`). Inputs: `/map`, `/segments`, `/robot_info` (RobotInfo: name, pose, circle radius), `/goals` (RobotGoalsArray; if a robot has >1 destination, destinations[0] is used as start). Outputs: per-robot `/<robot>/route` (with preconditions) and `/<robot>/path`, and `/planner_status` (RouterStatus: success, duration ms, path lengths, rescheduling attempts). Dynamic reconfigure (`cfg/router.cfg`): `collision_resolver` 0 none / 1 backtracking / 2 avoidance, `priority_rescheduling`, `speed_rescheduling`, `router_time_limit_s`, `router_type`. Core: `src/router.cpp` (`makePlan`), `multi_robot_router.cpp`, `priority_scheduler.cpp`, `speed_scheduler.cpp`, `avoidance_resolution.cpp`, `backtracking_resolution.cpp`. Note: the node spins at 1 Hz.
- `tuw_multi_robot_goal_generator` — random goals (`goals_random`), save/replay goal files (`goals_server`).
- `tuw_multi_robot_local_behavior_controller`, `tuw_multi_robot_ctrl` — execute routes (stage demo).
- `tuw_multi_robot_demo` — launch/config: maps (cave, warehouse008/032/200, ...), stage worlds, bundled goal sets (`cfg/goals/warehouse200/goals_NNN_robots_KKK.txt`, 10–200 robots × 100).
- `tuw_multi_robot_rviz` — RViz plugins (GUI; skipped in Docker). `tuw_order_planner`, `tuw_rqt_ordermanager`, `tuw_station_manager` are `CATKIN_IGNORE`d upstream.
- External deps: `tuw_geometry`, `tuw_msgs` (`tuw_multi_robot_msgs`) — noetic branches; `libdxflib-dev`.

## Build (native)

```
catkin build   # in a workspace with tuw_geometry + tuw_msgs (noetic) cloned next to this repo
roslaunch tuw_multi_robot_demo demo.launch room:=warehouse200 nr_of_robots:=50   # stage + rviz
```

## Docker (replication)

Files added (untracked): `Dockerfile`, `docker/entrypoint.sh`, `docker/bench.launch`,
`docker/benchmark.py`, `docker/run_benchmark.sh`, `docker/summarize.py`.

```
docker build --progress=plain -t osrr/tuw-robotics__tuw_multi_robot:demo .
docker run --rm --cpus=3 --name osrr_tuwmrr -e ROS_DOMAIN_ID=276 -v $PWD/out:/results \
    osrr/tuw-robotics__tuw_multi_robot:demo
```

- Image: `ros:noetic-ros-base-focal`, catkin workspace in `/catkin_ws`, rviz plugin skipped, CPU only.
- `entrypoint.sh` puts the ROS master on port `11300+ROS_DOMAIN_ID`.
- `run_benchmark.sh` (default CMD), headless, no stage/RViz: for each map it launches
  `map_server` + `tuw_voronoi_graph_node` + router (`bench.launch`) and runs `benchmark.py`,
  which publishes RobotInfo for all robots, then sends identical problems to the router for
  each variant (switched via dynamic_reconfigure) and records `/planner_status`:
  - `warehouse`, `warehouse_hard` (router `cfg/maps`, the thesis' environments one/two):
    random start/goal pairs, 4/8/14/18/24 robots, radius 0.45 m.
  - `warehouse200` (demo map): bundled goal files, starts from `stage.world`, radius 0.3 m.
  - Variants: `pp_none` (simple PP), `pp_bt` (PP + waiting/backtracking), `srrp` (avoidance
    resolver), `pp_pr` (simple PP + priority rescheduling), `nosr`, `full` (MRRP).
- Env vars: `TRIALS`, `ROBOTS`, `VARIANTS`, `W200_ROBOTS`, `W200_TRIALS`, `W200_VARIANTS`,
  `TIME_LIMIT`, `SUITES`. Output: `/results/results.csv` + summary table + `[demo] RESULT: PASS|FAIL`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/tuw-robotics__tuw_multi_robot:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/tuw-robotics__tuw_multi_robot:demo osrr/tuw-robotics__tuw_multi_robot:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
