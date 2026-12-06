---
venue: IROS
year: 2019
repo: tuw-robotics__tuw_multi_robot
url: https://github.com/tuw-robotics/tuw_multi_robot
commit: 6863bf4
paper: "Multi Robot Route Planning (MRRP): Extended Spatial-Temporal Prioritized Planning"
languages: C++, Python (cfg)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/entrypoint.sh, docker/bench.launch, docker/benchmark.py, docker/run_benchmark.sh, docker/summarize.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (router cfg/maps warehouse + warehouse_hard; demo map warehouse200 with bundled goal sets and stage.world start poses); random start/goal problems generated with a fixed seed
demo: headless map_server + voronoi graph + router; identical problems sent to 5 router variants (simple PP, PP+waiting, SRRP, PP+priority rescheduling, full MRRP) via dynamic_reconfigure; success and planning time read from /planner_status
run_command: docker build --progress=plain -t osrr/tuw-robotics__tuw_multi_robot:demo . && docker run --rm --cpus=3 --name osrr_tuwmrr -e ROS_DOMAIN_ID=276 -v $PWD/out:/results osrr/tuw-robotics__tuw_multi_robot:demo
result: success
result_detail: "full MRRP solved 150/150 (warehouse, 4-24 robots), 150/150 (warehouse_hard) and 40/40 (warehouse200, 10-100 robots, bundled goal sets); baselines on warehouse_hard: simple PP 54/150, PP+waiting 107, SRRP 131, PP+priority resched. 135; MRRP mean 4-26 ms (4-24 robots) and 36-464 ms (10-100 robots); same trends as thesis Figs 5.8-5.14"
fixes: none in upstream code; deps tuw_geometry/tuw_msgs cloned at pinned noetic commits; rviz plugin skipped via CATKIN_IGNORE in the image (headless); catkin build -p1 -j3; own headless benchmark driver (RobotInfo publisher + goal sender + dynamic_reconfigure variant switching) instead of stage/RViz
image_size: 3.46 GB
build_minutes: 3
work_minutes: 55
date: "2026-12-06"
---

## Summary

`tuw_multi_robot` is the ROS 1 implementation of the MRRP (IROS 2019). A Voronoi search graph is
built from a pixel map, and the router plans synchronized routes for many robots with prioritized
planning. It adds a collision resolver (backtracking / avoidance), a priority rescheduler and a
speed rescheduler. The workspace (with `tuw_geometry` and `tuw_msgs`) built on ROS Noetic on the
first attempt. Instead of the stage + RViz demo, a headless benchmark was written. It starts
`map_server`, the Voronoi graph generator and the router. It then sends the same random or bundled
multi-robot problems to the router for each variant (switched with dynamic_reconfigure) and reads
success and planning time from `/planner_status`. The full MRRP solved every problem: 340/340 across
three maps and 4–100 robots. The baselines degrade with the robot count in the same order as in the
author's thesis, which is the precursor of the paper and whose evaluation the paper builds on.

## Repository

- `tuw_voronoi_graph`: map -> Voronoi segment graph (`/segments`).
- `tuw_multi_robot_router`: the MRRP (`router.cpp`, `multi_robot_router.cpp`, `priority_scheduler.cpp`,
  `speed_scheduler.cpp`, `avoidance_resolution.cpp`, `backtracking_resolution.cpp`). Dynamic reconfigure:
  `collision_resolver` (0 none / 1 backtracking / 2 avoidance), `priority_rescheduling`,
  `speed_rescheduling`, `router_time_limit_s`. It publishes `RouterStatus` (success, duration ms, path lengths).
  The node spins at 1 Hz.
- `tuw_multi_robot_demo`: maps, stage worlds, bundled goal sets (`cfg/goals/warehouse200`: 10–200 robots × ~100 sets).
- `tuw_multi_robot_router/cfg/maps/warehouse{,_hard}` with planner configs `warehouse4/8/14/18/24`
  (radius 0.45 m). These match the thesis' "environment one/two" with 4/8/14/18/24 robots.
- Controllers (`tuw_multi_robot_ctrl`, `local_behavior_controller`), goal generator, rviz plugins.

## Steps

1. Read the README/INSTALL: Noetic, `libdxflib-dev`, `tuw_geometry` + `tuw_msgs` (noetic branches).
   The `master` HEAD (2022) targets Noetic.
2. Dockerfile on `ros:noetic-ros-base-focal`: apt deps, clone `tuw_geometry`@b3d1c25 and
   `tuw_msgs`@2f2f96b (noetic), `rosdep install` skipping stage/rviz, `CATKIN_IGNORE` on
   `tuw_multi_robot_rviz` (in the image copy only), `catkin build -p1 -j3`. All 19 packages built
   (102 s) on the first attempt.
3. Paper figures: the IROS PDF is paywalled and could not be retrieved. B. Binder's 2017 master thesis
   (TU Wien, cited in the README as [2]) is open access. Its §5.2 evaluates exactly the variants the
   router supports: simple planner, simple + waiting steps, SRRP, simple + priority rescheduling, MRRP.
   It uses random start/goal sets for 4/8/14/18/24 robots on two warehouse environments. Its numbers
   are used as reference below.
4. Headless benchmark (`docker/benchmark.py`):
   - Publishes `RobotInfo` (name, circle radius) for every robot. It waits for two `/segments`
     messages, because segment widths depend on the max robot radius and the graph hash includes the
     width.
   - Random mode: start/goal poses sampled in free space (clearance radius+0.15 m, separation
     2r+0.3 m, seed 1). The start is passed as `destinations[0]` (the router supports this).
   - Goal-file mode: bundled `goals_NNN_robots_KKK.txt`, with starts parsed from `stage.world`.
   - Variants are set via `dynamic_reconfigure.client`. For each problem it publishes `/goals` and
     waits for `/planner_status`. The router's own `duration` (ms, whole `makePlan`) is the timing
     measure. Wall time is ≥0.5 s because of the node's 1 Hz spin.
5. Smoke test (2 trials) passed. The full run used 30 trials on each warehouse map and 5 bundled goal
   sets per robot count on warehouse200: 1659 planning requests in about 28 min, with no timeouts. The
   container used about 3–12 % CPU (single-threaded router).

## Result

Host load: 7.48 before the run, 14.40 after (`uptime`, shared host). `--cpus=3`, CPU only.

```
[demo] map warehouse: solved % (mean router ms over solved)
  robots                 pp_none                 pp_bt                  srrp                 pp_pr                  full
  4            93.3% (     2 ms)    100.0% (     2 ms)    100.0% (     2 ms)    100.0% (     2 ms)    100.0% (     3 ms)
  8            73.3% (     5 ms)    100.0% (     5 ms)    100.0% (     5 ms)    100.0% (     6 ms)    100.0% (     5 ms)
  14           26.7% (     8 ms)     86.7% (     8 ms)    100.0% (     9 ms)    100.0% (    11 ms)    100.0% (    10 ms)
  18           16.7% (    11 ms)     90.0% (    11 ms)     96.7% (    12 ms)     93.3% (    16 ms)    100.0% (    12 ms)
  24            0.0% (   nan ms)     70.0% (    15 ms)     96.7% (    15 ms)     96.7% (    21 ms)    100.0% (    16 ms)
  total                   63/150               134/150               148/150               147/150               150/150

[demo] map warehouse_hard: solved % (mean router ms over solved)
  robots                 pp_none                 pp_bt                  srrp                 pp_pr                  full
  4            90.0% (     3 ms)    100.0% (     3 ms)    100.0% (     4 ms)    100.0% (     5 ms)    100.0% (     4 ms)
  8            66.7% (     5 ms)     96.7% (     6 ms)    100.0% (     8 ms)    100.0% (     9 ms)    100.0% (     9 ms)
  14           20.0% (     9 ms)     63.3% (    10 ms)     90.0% (    11 ms)     93.3% (    15 ms)    100.0% (    14 ms)
  18            3.3% (    12 ms)     56.7% (    13 ms)     90.0% (    17 ms)     90.0% (    27 ms)    100.0% (    18 ms)
  24            0.0% (   nan ms)     40.0% (    20 ms)     56.7% (    24 ms)     66.7% (   152 ms)    100.0% (    26 ms)
  total                   54/150               107/150               131/150               135/150               150/150

[demo] map warehouse200: solved % (mean router ms over solved)
  robots                 pp_none                  srrp                 pp_pr                  full
  10           80.0% (    43 ms)    100.0% (    44 ms)    100.0% (    44 ms)    100.0% (    36 ms)
  20           20.0% (    76 ms)    100.0% (    84 ms)    100.0% (    88 ms)    100.0% (    65 ms)
  30            0.0% (   nan ms)    100.0% (   175 ms)    100.0% (   303 ms)    100.0% (   124 ms)
  40            0.0% (   nan ms)    100.0% (   166 ms)    100.0% (   224 ms)    100.0% (   123 ms)
  50            0.0% (   nan ms)    100.0% (   193 ms)     80.0% (   578 ms)    100.0% (   169 ms)
  60            0.0% (   nan ms)    100.0% (   208 ms)     60.0% (   637 ms)    100.0% (   240 ms)
  80            0.0% (   nan ms)    100.0% (   265 ms)     60.0% (   831 ms)    100.0% (   329 ms)
  100           0.0% (   nan ms)     80.0% (   387 ms)     40.0% (  2162 ms)    100.0% (   464 ms)
  total                     5/40                 39/40                 32/40                 40/40

[demo] RESULT: PASS
```

Comparison with the reference (thesis §5.2, Figs 5.8–5.14; values read from the extracted figure labels, so
assigning them to series is approximate; robots 4/8/14/18/24):
- Env. one, solved %: the simple planner drops steeply with the robot count (to about 28 % at 24) and
  waiting steps add "about 60 %" more solved cases. Here: 0 % and 70 % at 24. SRRP, PP + priority
  rescheduling and MRRP are all ≥ 96 % in the thesis (here 96.7 / 96.7 / 100 % at 24). MRRP is 100 %.
- Env. two (walls added), solved %: the simple planner is about 1 % at 24 robots (here 0 %). SRRP and
  PP + priority rescheduling are 62–76 % at 24 (here 56.7 / 66.7 %). MRRP is 100 % for all counts (here 100 %).
- Computation time: MRRP is 7→28 ms (env. one) for 4→24 robots in the thesis; here 3→16 ms. In env. two
  it ends at 60–90 ms at 24 robots, inflated by a few rescheduling-heavy cases (about 35 ms without
  them); here 4→26 ms. PP + priority rescheduling becomes the slowest variant at high robot counts in
  both (here 152 ms mean at 24 robots in warehouse_hard). The ranking and trends are reproduced.
- warehouse200 (bundled goal sets; the paper's large-scale scenario with up to 200 robots; no reference
  numbers available): MRRP solved all sets up to 100 robots in < 0.5 s on average.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/tuw-robotics__tuw_multi_robot.git
cd tuw-robotics__tuw_multi_robot
docker build --progress=plain -t osrr/tuw-robotics__tuw_multi_robot:demo .
docker run --rm --cpus=3 --name osrr_tuwmrr -e ROS_DOMAIN_ID=276 -v $PWD/out:/results \
    osrr/tuw-robotics__tuw_multi_robot:demo          # ~30 min, prints [demo] RESULT: PASS|FAIL
# quick: -e SUITES=warehouse -e TRIALS=2 -e ROBOTS="4 14"
# bigger: -e SUITES=warehouse200 -e W200_ROBOTS="100 150 200" -e W200_TRIALS=10
```
Per-problem CSV: `out/results.csv`, with columns map, variant, robots, trial, success, router_ms, wall_ms,
path lengths and rescheduling attempts. Router logs: `out/launch_<map>.log`.
The logs from this run are in `/data/ecervera/replication_scratch/tuw-robotics__tuw_multi_robot/` (`out/`, `run_full.log`, `build.log`).

## Limitations / notes

- The IROS paper PDF was not accessible (IEEE paywall). The comparison uses the author's open-access
  master thesis (same code, same variants, same warehouse environments and robot counts). The exact
  problem sets differ (new random problems, 30 per robot count; the thesis count is unknown), so only
  trends are comparable. The simple planner fails somewhat more often here. This may come from the
  start/goal sampling (clearance 0.6 m) or from graph parameters.
- The graph used the demo's `cfg/graph/default.yaml` settings. For warehouse/warehouse_hard the router's
  bundled `vmap.info/voronoi` caches were not used; the graph was regenerated.
- Robot radius: 0.45 m on the warehouse maps (router planner configs), 0.3 m on warehouse200 (demo
  local controller default).
- Only a few robot counts on warehouse200 (5 sets each, ≤100 robots) because of the time box. 150 and 200
  robots are available via `W200_ROBOTS`.
- Stage simulation, route execution (local controllers) and the RViz goal plugin were not run, and the
  rviz plugin package is not built in the image. Everything is CPU only; the router is single-threaded.
- Timing measured on a busy shared host (load 7–14), so absolute times are indicative only.
