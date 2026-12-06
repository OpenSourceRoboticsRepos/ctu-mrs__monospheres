---
venue: RAL
year: 2026
repo: ctu-mrs__monospheres
url: https://github.com/ctu-mrs/monospheres
commit: a3c2ac9
paper: "MonoSpheres: Large-Scale Monocular SLAM-Based UAV Exploration Through Perception-Coupled Mapping and Planning"
languages: Python
ros: ROS 2 Jazzy (MRS UAV System 2.0.0); paper version ROS 1 Noetic under tag ros1 (not in clone)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_synthetic.bash, docker/synthetic_world.py, docker/demo_monitor.py, docker/run_demo.bash, docker/wait_takeoff.py
base_image: ros:jazzy-ros-base-noble
gpu_required: optional (the FlightForge path needs a GPU; the default synthetic closed-loop demo is CPU only)
data: synthetic (procedural forest generated at runtime); FlightForge 0.11.2 lite + forest maps (~2.2 GB deb) installed in the image but not usable
demo: unmodified MonoSpheres node (flightforge.yaml) exploring a synthetic 90x90 m forest in closed loop with a kinematic UAV and OpenVINS-like SLAM points, 300 s, explored volume/distance/collisions
run_command: docker build --progress=plain -t osrr/ctu-mrs__monospheres:demo . && docker run --rm --name osrr_monospheres -e ROS_DOMAIN_ID=129 -e DEMO_DURATION=300 -v /tmp/ms_out:/out osrr/ctu-mrs__monospheres:demo
result: partial
result_detail: "synthetic closed loop, 300 s: 37 paths planned, 277.5 m flown, 482 free-space spheres, 12077 m3 explored, 0 collisions, no crashes; FlightForge sim path failed (bridge/simulator version skew), then the GPU went down"
fixes: FlightForge from MRS public apt repo (mrs-flightforge-lite/maps-forest 0.11.2); run as non-root user (Unreal refuses root), chown only the FlightForge Saved dir; tmux session replaced by a background-process script; source ROS setup before set -u; synthetic world + goto_fcu emulation to replace FlightForge/MRS/OpenVINS on CPU
image_size: 12.3 GB
build_minutes: 35
work_minutes: 150
date: "2026-12-05"
---

## Summary

MonoSpheres (ROS 2 Jazzy port, HEAD a3c2ac9, 2026-11-23) builds in Docker: the MRS UAV System 2.0.0 from
ppa2-stable, the FlightForge 0.11.2 binary from the MRS public apt repository, the pip-only dependencies
in a venv, and a colcon workspace. FlightForge starts headless with `-RenderOffscreen` on the RTX 3090.
The full FlightForge exploration session does not run. The FlightForge ROS bridge in the PPA
(ros-jazzy-mrs-uav-flightforge-simulator 2.0.0) was ported to the FlightForge 1.x protocol on 2026-11-25,
two days after the MonoSpheres README was written. Against FlightForge 0.11.2 it fails with "failed to
spawn uav1 / Error connecting to drone controller" and the bridge process dies. The bridge commit that
matches the session configs (17747de) no longer compiles against MRS hw_api 2.0.0. FlightForge 1.8.0
would need the new sensor schema, which the repo's session configs do not use. While this was being
investigated the host GPU dropped out (nvidia-smi "Unknown Error"), which ruled out any further simulator
work.

The fallback is a CPU-only closed loop. The unmodified MonoSpheres node is launched with its own launch
file and `flightforge.yaml`. It is driven by a synthetic world: a procedural forest, a kinematic UAV that
follows the paths MonoSpheres sends to the MRS trajectory generator, OpenVINS-like SLAM points, camera
images and TF. The node maps, samples exploration goals, plans and sends 37 paths, and the UAV explores
277 m in 300 s without collisions or crashes. The result is logged as `partial` because the paper's
simulator, monocular VIO and MRS control stack were replaced by a synthetic substitute.

## Repository

- `monospheres/` is a single ament_python package. `scripts/ov_extension.py` is the main node.
  `src/monospheres/{fire_slam,submap_builder,local_navigator,global_navigator}_module.py` contain
  the SphereMap mapping (spheres, obstacle surfels, frontiers, OFS virtual depth points) and the
  frontier-viewpoint exploration with sphere-graph A*.
- `tmux_scripts/flightforge_monospheres/` is the full session: FlightForge, zenoh router, FlightForge
  bridge and hw_api, OpenVINS, vins_republisher, MRS core, autostart, takeoff, waitForVio, goforward
  4 m, `setstate_exploring`, then a switch of the estimator to open_vins.
- No exploration metric is logged by the node. `scripts/draw_exploration_progress_graph.py` plots CSVs
  produced elsewhere. The replication computes the explored volume itself, as the voxelized union of
  the spheres published on `/spheremap_freespace`.
- The ROS 1 tag `ros1` exists upstream (650a2f3) but is not in this clone. It was not used.

## Steps

1. Read the README, session.yml, launch and config files. Found FlightForge in the MRS public apt
   repository (`nasmrs.fel.cvut.cz:777`, packages `mrs-flightforge-lite` 0.11.2 (1.9 GB) / 1.8.0 (5.1 GB)
   and the map packages). The MRS ROS 2 system comes from `ctu-mrs.github.io/ppa2-stable`.
2. Dockerfile: ros:jazzy-ros-base-noble, ppa2-stable, then `ros-jazzy-mrs-uav-system-full
   ros-jazzy-mrs-uav-flightforge-simulator ros-jazzy-mrs-open-vins-core ros-jazzy-rmw-zenoh-cpp`
   (about 10 min), FlightForge 0.11.2 lite + maps-forest (about 18 min download), the venv from
   requirements.txt (open3d, numba 0.60, trimesh 3.23.5, ...), and `colcon build`. The first build
   succeeded.
3. Unreal refuses to run as root, so the image switched to `USER ubuntu`. A recursive chown of
   /opt/flightforge duplicated a 4.7 GB layer; this was replaced by a chown of the top directories and
   `Saved/` only (12.3 GB image).
4. `docker/run_demo.bash` reproduces session.yml without tmux. The first run failed with
   `AMENT_TRACE_SETUP_FILES: unbound variable` because of `set -u` before sourcing ROS; this was fixed.
5. FlightForge started with `-RenderOffscreen` on the GPU and opened its ports 8551/1985. The bridge
   then failed:
   `[flightforge_simulator]: SetWeather error` / `SOCKET-CLIENT serialization crashed` /
   `uav1 - Error connecting to drone controller, connect_result was 0` /
   `terminate called ... could not create publisher: rcl node's context is invalid` (container died).
   With `world_name: valley` the result was the same (`failed to spawn uav1`). The bridge's git
   history shows the port to the FlightForge 1.x wire protocol (port 8600, `n_sensors` camera schema)
   merged into ros2 on 2026-11-25 (d7c4690). The PPA only carries that build.
6. Tried an overlay build of the bridge at 17747de (the last pre-1.x ros2 commit), with its
   gitman-locked connector 033ad32. It fails against current MRS: `hw_api_plugin.cpp:166: error:
   ... CommonHandlers_t ...` and `HwApiCapabilities` API changes. The overlay was removed. Switching to
   FlightForge 1.8.0 was started, but the MonoSpheres session configs (old `rgb: enabled` schema,
   `/uav1/rgb/image_raw`, OpenVINS calibration) would also need porting.
7. The host GPU then failed (`Unable to determine the device handle for GPU0: Unknown Error`). On the
   coordinator's instruction, simulator work stopped and the CPU fallback followed.
8. Wrote `docker/synthetic_world.py`:
   - 110 trunks (r 0.3–0.7 m) in 90x90 m, 60 landmarks per trunk plus ground points.
   - Publishes `/uav1/open_vins/points_slam` (up to 150 visible, non-occluded landmarks within 20 m and
     a 90° FOV, 3 cm noise) and `/uav1/open_vins/odomimu`.
   - Renders 640x480 images with camera_info.
   - TF `uav1/global->uav1/fcu->uav1/cam0`.
   - Publishes the predicted-trajectory PoseArray.
   - Kinematic UAV (1 m/s, 0.6 rad/s yaw) following `/uav1/trajectory_generation/path` (frame
     uav1/fcu).
   - Implements `/uav1/control_manager/goto_fcu`, so the repo's `goforward5m.sh` works unchanged.
9. First synthetic run: the map built (32 spheres), but the planner reported "EXPLORATION VP SAMPLING -
   n_viable_found: 0" and the UAV did not move. The UAV was not yet inside the mapped free space. Adding
   the session's 4 m goforward step fixed it: in a 180 s run the UAV flew 159 m, with 10 628 m3
   explored and 0 collisions.
10. Final run from the baked image with the default CMD, 300 s (below).

## Result

```
[demo] goforward 4 m (monospheres/scripts/goforward5m.sh, as in the tmux session)
[demo] start exploration
[demo] exploring for 300s
[monitor] FINAL spheremap_msgs=1640 spheres=482 explored_volume_m3=12077.1 max_explored_volume_m3=12077.1 obstacle_pts=1994 frontiers=292
[monitor] FINAL odom /uav1/hw_api/ground_truth msgs=16219 distance_flown_m=277.54 net_displacement_m=19.27 last_pos=[15.71, 11.08, 1.62]
[synth] FINAL collisions=0 min_clearance_to_trunk_surface_m=0.67 paths_received=36 final_pos=[15.71, 11.08, 1.62]
[demo] paths sent by MonoSpheres: 37; python tracebacks in monospheres log: 0
[demo] SUMMARY explored_volume_m3=12077.1 distance_flown_m=277.54 paths=37 collisions=0 min_clearance_m=0.67 crashed=[] duration=300s
[demo] RESULT: PASS
```

Exploration progress (exploration_progress.csv):

| t [s] | explored volume [m3] | spheres | obstacle pts | frontiers | distance [m] |
|---|---|---|---|---|---|
| 10 | 556 | 28 | 130 | 86 | 0 |
| 70 | 4663 | 186 | 798 | 120 | 51 |
| 130 | 6909 | 260 | 1198 | 147 | 102 |
| 190 | 8253 | 318 | 1453 | 196 | 152 |
| 250 | 9428 | 379 | 1619 | 248 | 210 |
| 310 | 11901 | 477 | 1986 | 285 | 262 |

The whole run took 5 min 40 s wall time on CPU. The SphereMap update took about 30–50 ms per iteration.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ctu-mrs__monospheres.git
cd ctu-mrs__monospheres
docker build --progress=plain -t osrr/ctu-mrs__monospheres:demo .
docker run --rm --name osrr_monospheres -e ROS_DOMAIN_ID=129 -e DEMO_DURATION=300 \
  -v /tmp/ms_out:/out osrr/ctu-mrs__monospheres:demo
# FlightForge path (GPU; currently fails at the bridge, see above):
docker run --rm --name osrr_monospheres --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e ROS_DOMAIN_ID=129 \
  -v /tmp/ms_out:/out osrr/ctu-mrs__monospheres:demo /ws/docker/run_demo.bash
```

Build logs and run outputs are in `/data/ecervera/replication_scratch/ctu-mrs__monospheres/`
(build*.log, run1/, syn1/, syn2/, final/, final.log).

## Limitations / notes

- Not the paper's setup. The synthetic world replaces the FlightForge rendering, OpenVINS monocular VIO
  (perfect odometry, ideal triangulated landmarks with 3 cm noise) and the MRS MPC tracker (a
  kinematic point follower). It exercises MonoSpheres' mapping, frontier and goal sampling and
  path-planning code in closed loop. It does not exercise the monocular-perception challenges the paper
  targets: VIO drift, sparse and noisy points, OFS virtual depth from real optical flow.
- The explored volume is the replication's own metric: the union of the published spheres at 0.5 m
  voxels. It is not comparable to the paper's numbers.
- The minimum clearance from a trunk surface was 0.67 m, below the configured uav_radius of 0.8 m. The
  synthetic UAV has no tracking lag, and the collision check counts contact within 0.4 m.
- The FlightForge path is blocked by version skew in the MRS packages, not by MonoSpheres:
  - The PPA ships only the bridge rebuilt for FlightForge 1.x.
  - The repo's session configs (2026-11-23) target 0.11.2 and the pre-1.x bridge, which does not build
    against MRS 2.0.0.
  - Making it work would need FlightForge 1.8.0 plus a port of `config/simulator.yaml` (new
    `sensors.rgb.n_sensors` schema; topics `/uav1/rgb_0/...`) and the OpenVINS calibration.
- The GPU outage (RTX 3090 dropped off the bus during the session) prevented further GPU or simulator
  attempts. FlightForge itself had started headless (`-RenderOffscreen`) before the outage.
- The ROS 1 Noetic + Gazebo (tag `ros1`) path was not attempted, because of the time box.
- The image is 12.3 GB: the MRS full system (about 6 GB) plus FlightForge (about 4.5 GB). The
  synthetic demo needs neither the FlightForge binary nor the MRS core.
