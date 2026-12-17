---
venue: ICRA
year: 2021
repo: unl-nimbus-lab__Freyja
url: https://github.com/unl-nimbus-lab/Freyja
commit: fbd8af3
paper: "Freyja: A Full Multirotor System for Agile & Precise Outdoor Flights"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/freyja_sim.py, docker/demo.launch, docker/run_demo.sh, docker/package.xml, docker/CMakeLists.txt
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: synthetic
demo: "upstream freyja_controller.launch (state_manager + lqg_control + example trajectory / waypoint_manager) in closed loop with an added point-mass multirotor sim; hover, circle, 10 m waypoint climb, 1 m/s^2 wind with bias compensation off/on"
run_command: docker build -t osrr/unl-nimbus-lab__freyja:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/unl-nimbus-lab__freyja:demo
result: partial
result_detail: "all packages built (incl. mavros handler); simulated closed loop: hover RMS 3.6 mm, circle1 RMS 0.109 m, waypoint climb to 10 m final error 3 mm, wind 1 m/s^2 error 0.895 m without vs 0.048 m with bias compensation (-95%); RESULT: PASS; paper's outdoor flight results need real vehicles"
fixes: no simulator in repo, wrote docker/freyja_sim.py (Vicon-like pose in, rpyt command out); python-is-python3 for waypoint_provider.py (#!/usr/bin/python); autopilot:=sim to skip mavros/serial handlers
image_size: 2.41 GB
build_minutes: 2
work_minutes: 40
date: "2026-12-17"
---

## Summary

Freyja is a ROS 1 flight stack (state manager, LQR controller with Kalman bias estimator, waypoint
manager, autopilot handlers). It builds unchanged on ROS Noetic, including the mavros-based ArduPilot
handler. The repository has no simulator and the paper's results are outdoor flights on real
multirotors, so I added a small multirotor model that plays the role of Vicon + autopilot and ran the
upstream launch file in closed loop. Hover, circle tracking, the waypoint manager and the bias
compensation (the paper's key element for flying in wind) all behave as designed. With a constant
1 m/s^2 wind, the steady-state error falls from 0.895 m (bias compensation off) to 0.048 m (on).
The result is `partial` because the paper's own numbers come from hardware flights and could not be checked.

## Repository

- Packages: `state_manager`, `lqg_controller` (catkin name `lqg_control`), `waypoint_manager`,
  `autopilot_handler/apm_handler` (mavros), `freyja_examples`, `freyja_msgs`, `freyja_configfiles`;
  `freyja_controller.launch` at the root.
- No tests, no datasets, no Docker files, no simulator. LQR gains are hard-coded (computed in Matlab
  offline; no Matlab code in the repo).
- HEAD fbd8af3 (2022-03-20).

## Steps

1. Read the README, launch files and node sources. Topics: Vicon `TransformStamped` (ENU) ->
   `state_manager` -> `/current_state` -> `lqg_control_node` (+ `/reference_state`) -> `/rpyt_command`
   (roll, pitch, yaw-rate, thrust in N). The handler for ArduPilot translates that into mavros.
2. `Dockerfile` on `ros:noetic-ros-base-focal` with `ros-noetic-mavros`, `cmake_modules`, `tf`, Eigen,
   `python-is-python3` (the upstream `waypoint_provider.py` has `#!/usr/bin/python`).
   `catkin_make -j3` built all 7 targets, including `apm_handler_node`, with no source changes
   (~15 s apt + 15 s compile).
3. Wrote `docker/freyja_sim.py`: translational dynamics a = g e3 - (T/m) R e3 - c v + F_wind/m with a
   first-order (tau 0.08 s) attitude lag, ground contact, 200 Hz integration, 100 Hz pose output with
   2 mm noise, using the same ENU/NED and yaw conventions as `state_manager`'s Vicon callback.
   It records true position vs `/reference_state` and writes CSV traces and a METRICS line.
4. `docker/demo.launch` includes the upstream `freyja_controller.launch` with `autopilot:=sim`
   (neither `asctec` nor `arducopter`, so no serial/mavros node is started), `vicon_topic:=/vicon/SIM/SIM`,
   and the upstream examples (`example_number` 0 = hover, 1 = circle1) or `use_waypoint_handler:=true`
   plus the upstream `waypoint_provider.py`. `docker/run_demo.sh` runs 5 scenarios and checks thresholds.
5. First run (hover only) passed; full run passed at the first attempt. Ran with `--cpus=3`, build with
   `make -j3`; the container runs as non-root user `freyja`.

## Result

```
[sim] METRICS scenario=hover samples=3001 rms=0.0036 max=0.0058 final=0.0013 ... alt=0.750
[sim] METRICS scenario=circle samples=5001 rms=0.1087 max=0.1309 final=0.1121 ... alt=1.001
[sim] METRICS scenario=waypoint samples=5999 rms=0.0975 max=0.5000 final=0.0030 ... alt=10.002
[sim] METRICS scenario=wind_off samples=3002 rms=0.8948 max=0.8996 final=0.8938 mean_err_ned=0.8948,0.0003,-0.0000
[sim] METRICS scenario=wind_on samples=3002 rms=0.0481 max=0.0604 final=0.0486 mean_err_ned=0.0460,0.0008,0.0008
[demo] hover     rms=0.0036 m (limit 0.05) ok
[demo] circle    rms=0.1087 m (limit 0.20) ok
[demo] waypoint  final=0.0030 m (limit 0.10) ok
[demo] wind_off  rms=0.8948 m (reference: no bias compensation)
[demo] wind_on   rms=0.0481 m (limit 0.10) ok
[demo] bias compensation reduces wind error 0.895 -> 0.048 m (95%) ok
[demo] RESULT: PASS
```

The numbers match the controller's analysis: without bias compensation the steady-state offset is
a/K_p = 1.0/1.118 = 0.894 m; the circle1 reference (A = 0.5 m, w = 0.5 rad/s) has 0.125 m/s^2
centripetal acceleration that the example provider does not feed forward, giving 0.125/1.118 = 0.11 m lag.
The 5 % residual with bias compensation on is the estimator's `input_shaping` of 0.95.
The waypoint RMS includes the initial 0.5 m take-off step (max 0.5 m).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/unl-nimbus-lab__Freyja.git
cd unl-nimbus-lab__Freyja
docker build --progress=plain -t freyja:demo .
docker run --rm --cpus=3 freyja:demo                                   # ~3 min, ends with [demo] RESULT: PASS
docker run --rm -e DEMO_OUT=/out -v "$PWD/out":/out freyja:demo        # keep CSV traces + per-scenario logs
docker run --rm freyja:demo /freyja/docker/run_demo.sh wind_off wind_on
```

## Limitations / notes

- The paper's results (agile and precise outdoor flights with RTK GPS, wind) need real vehicles and are
  not reproduced; the simulator is ours and idealised (no rotor dynamics, perfect attitude tracking up to a
  first-order lag), so absolute errors are much smaller than real flight errors.
- The mavros/ArduPilot and AscTec handlers are built but not exercised (no autopilot/SITL in the loop).
- Observation: `freyja_controller.launch` starts the velocity-only controller with `pkg="lqr_control"`, but
  the package is named `lqg_control`, so `use_velctrl_only:=true` would fail to launch (not used in the demo).
- CPU only; no GPU needed. ROS 1: each container has its own roscore, so `ROS_DOMAIN_ID` (44) is irrelevant.

## Reviewer note (2026-12-17)

Partial stands. The full Freyja stack runs in closed loop, but only against our own point-mass simulator (`docker/freyja_sim.py`), with our own scenarios and metrics. The paper's results come from outdoor flights with RTK GPS and were not compared. The launch-file package name mismatch was checked against the code: `freyja_controller.launch` line 44 has `pkg="lqg_control" type="lqg_control_node"` and line 56 has `pkg="lqr_control" type="lqr_vel_ctrl_node"`, while `lqg_controller/package.xml` names the package `lqg_control`, which also builds `lqr_vel_ctrl_node`.
