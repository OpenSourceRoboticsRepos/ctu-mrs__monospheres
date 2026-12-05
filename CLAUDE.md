# CLAUDE.md

## What this is

MonoSpheres (RA-L 2026): monocular-camera-only UAV exploration. A sparse SLAM front-end (OpenVINS
SLAM points + "virtual" optical-flow depth points) feeds a sphere-based free-space map (SphereMap),
obstacle surfels and frontier points; a local/global navigator samples exploration viewpoints and
plans safe heading-aware paths through the spheres, sending them to the MRS UAV System trajectory
tracker. This branch is the ROS 2 Jazzy port running in the FlightForge (Unreal Engine) simulator;
the ROS 1 Noetic + Gazebo version used in the paper is under the upstream git tag `ros1` (not in this
clone's history).

## Layout

- `monospheres/` -- single ament_python package
  - `scripts/ov_extension.py` -- the main node (`ov_extension_node`): wires the modules together
  - `src/monospheres/fire_slam_module.py` -- feature tracking, virtual depth (OFS) points
  - `src/monospheres/submap_builder_module.py` -- SphereMap construction (spheres, surfels, frontiers), publishes `/spheremap_freespace`, `/spheres`
  - `src/monospheres/local_navigator_module.py` -- exploration goal sampling + A* in sphere graph, services `/navigation/setstate_{exploring,idle,homing}`
  - `src/monospheres/global_navigator_module.py`, `common_spatial.py`, `ros_utils.py`
  - `config/flightforge.yaml` -- parameters (FlightForge); `mrs_sim.yaml`/`mrs_real.yaml` legacy
  - `launch/monospheres.launch.py`, `launch/rviz.launch.py`
  - `tmux_scripts/flightforge_monospheres/` -- full simulation session (FlightForge, MRS core, OpenVINS, MonoSpheres)
  - `requirements.txt` + `create_python_env.sh` -- pip deps in a venv with system site packages

## Build (native)

ROS 2 Jazzy + `ros-jazzy-mrs-uav-system-full ros-jazzy-mrs-uav-flightforge-simulator ros-jazzy-mrs-open-vins-core ros-jazzy-rmw-zenoh-cpp`
(MRS ppa2-stable), FlightForge binary v0.11.2, then `colcon build --symlink-install` and the venv.

## Run (native)

`monospheres/tmux_scripts/flightforge_monospheres/start.sh` (tmux session; takeoff, wait for VIO,
fly 4 m forward, `setstate_exploring`, switch estimator to `open_vins`).

## Docker (replication)

- `Dockerfile` (root): `ros:jazzy-ros-base-noble` + MRS ppa2-stable packages (mrs-uav-system-full,
  flightforge bridge, open-vins-core, rmw-zenoh) + FlightForge `mrs-flightforge-lite` /
  `mrs-flightforge-maps-forest` 0.11.2 from the MRS public apt repository + venv `/opt/monospheres-venv`
  (requirements.txt) + colcon workspace `/ws`. Runs as user `ubuntu` (Unreal refuses root).
- Default CMD `docker/run_synthetic.bash` (CPU only): closed-loop exploration with the unmodified
  MonoSpheres node driven by `docker/synthetic_world.py` (procedural forest, kinematic UAV following
  `/uav1/trajectory_generation/path`, OpenVINS-like `/uav1/open_vins/points_slam` + `odomimu`, camera
  images/info, TF `uav1/global->uav1/fcu->uav1/cam0`, `goto_fcu` service for goforward5m.sh).
- `docker/demo_monitor.py` -- explored free-space volume (union of `/spheremap_freespace` spheres,
  0.5 m voxels), obstacle/frontier counts, distance flown; writes `exploration_progress.csv`.
- `docker/run_demo.bash` -- the full FlightForge session without tmux (GPU, `-RenderOffscreen`).
  Currently broken: the PPA bridge (2.0.0) speaks FlightForge 1.x, the session configs are for
  0.11.2 / the pre-1.x bridge, which no longer compiles against MRS 2.0.0.
- `docker/wait_takeoff.py` -- helper for run_demo.bash.

```
docker build --progress=plain -t osrr/ctu-mrs__monospheres:demo .
docker run --rm --name osrr_monospheres -e ROS_DOMAIN_ID=129 -e DEMO_DURATION=300 \
  -v /tmp/monospheres_out:/out osrr/ctu-mrs__monospheres:demo
```
