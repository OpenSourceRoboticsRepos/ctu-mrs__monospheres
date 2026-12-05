# MonoSpheres (RA-L 2026) -- ROS 2 Jazzy + MRS UAV System + FlightForge (Unreal) + OpenVINS
#
# Build (from the repository root):
#   docker build --progress=plain -t osrr/ctu-mrs__monospheres:demo .
#
# Default demo (CPU only, no GPU needed): closed-loop MonoSpheres exploration in a synthetic forest.
#   docker run --rm --name osrr_monospheres -e ROS_DOMAIN_ID=129 -e DEMO_DURATION=300 \
#     -v /tmp/monospheres_out:/out osrr/ctu-mrs__monospheres:demo
#   docker/run_synthetic.bash starts docker/synthetic_world.py (replaces FlightForge + MRS + OpenVINS: kinematic
#   UAV following the paths MonoSpheres sends to /uav1/trajectory_generation/path, OpenVINS-like SLAM points,
#   rendered camera images, TF, goto_fcu service), the unmodified MonoSpheres node
#   (ros2 launch monospheres monospheres.launch.py config:=flightforge.yaml use_sim_time:=false),
#   docker/demo_monitor.py, runs goforward5m.sh + setstate_exploring and explores DEMO_DURATION s.
#   Prints explored free-space volume (union of SphereMap spheres), distance flown, collisions and
#   `[demo] RESULT: PASS|FAIL`. Logs + exploration_progress.csv go to /out.
#
# Full simulator path (GPU, FlightForge -RenderOffscreen, MRS core, OpenVINS) -- currently NOT working,
# see the note below and the replication log:
#   docker run --rm --name osrr_monospheres --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e ROS_DOMAIN_ID=129 \
#     -v /tmp/monospheres_out:/out osrr/ctu-mrs__monospheres:demo /ws/docker/run_demo.bash
#
FROM ros:jazzy-ros-base-noble

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      curl gpg dpkg-dev ca-certificates python3-venv python3-pip python3-dev \
      tmux procps psmisc iproute2 bc libvulkan1 vulkan-tools libxext6 xdg-user-dirs \
      libgl1 libglvnd0 libegl1 libx11-6 libxrandr2 libxcursor1 libxi6 libxinerama1 \
    && rm -rf /var/lib/apt/lists/*

# MRS ROS 2 stable PPA (same steps as https://ctu-mrs.github.io/ppa2-stable/add_ppa.sh, without sudo)
RUN curl -s --compressed --retry 4 https://ctu-mrs.github.io/ppa2-stable/ctu-mrs.gpg | gpg --dearmor > /etc/apt/trusted.gpg.d/ctu-mrs.gpg \
 && curl -s --compressed --retry 4 -o /etc/apt/sources.list.d/ctu-mrs-stable.list https://ctu-mrs.github.io/ppa2-stable/ctu-mrs-apt.list \
 && curl -s --compressed --retry 4 -o /etc/apt/preferences.d/ctu-mrs-stable-preferences https://ctu-mrs.github.io/ppa2-stable/ctu-mrs-ppa-preferences.txt \
 && mkdir -p /etc/ros/rosdep/sources.list.d \
 && curl -s --compressed --retry 4 -o /etc/ros/rosdep/sources.list.d/ctu-mrs-stable.list "https://ctu-mrs.github.io/ppa2-stable/ctu-mrs-amd64.list"

RUN apt-get update && apt-get install -y \
      ros-jazzy-mrs-uav-system-full ros-jazzy-mrs-uav-flightforge-simulator \
      ros-jazzy-mrs-open-vins-core ros-jazzy-rmw-zenoh-cpp \
    && rm -rf /var/lib/apt/lists/*

# FlightForge binary v0.11.2 (as tested in the README) from the MRS public apt repository:
# "lite" = engine + Valley; maps-forest provides the forest worlds (infinite_forest used by the session).
ARG FF_VERSION=0.11.2-0noble
RUN mkdir -p /etc/apt/keyrings \
 && curl -s --compressed --retry 4 https://nasmrs.fel.cvut.cz:777/public.key | gpg --dearmor -o /etc/apt/keyrings/mrs-ppa-public.gpg \
 && echo "deb [signed-by=/etc/apt/keyrings/mrs-ppa-public.gpg] https://nasmrs.fel.cvut.cz:777/ noble main" > /etc/apt/sources.list.d/ctu-mrs-public.list \
 && apt-get update && apt-get install -y --no-install-recommends \
      mrs-flightforge-lite=${FF_VERSION} mrs-flightforge-maps-forest=${FF_VERSION} \
    && rm -rf /var/lib/apt/lists/*

# NOTE (FlightForge path, docker/run_demo.bash): the FlightForge ROS bridge in the PPA
# (ros-jazzy-mrs-uav-flightforge-simulator 2.0.0, rebuilt after 2026-11-25) speaks the new FlightForge 1.x
# protocol (port 8600, new sensor schema) and fails against FlightForge 0.11.2 ("failed to spawn uav1 /
# Error connecting to drone controller"); the bridge commit matching the MonoSpheres session (17747de,
# 2026-11-21) no longer compiles against MRS hw_api 2.0.0. See the replication log.

# Python venv with the pip-only dependencies (equivalent of monospheres/create_python_env.sh)
COPY monospheres/requirements.txt /tmp/requirements.txt
RUN python3 -m venv --system-site-packages /opt/monospheres-venv \
 && /opt/monospheres-venv/bin/pip install --no-cache-dir -r /tmp/requirements.txt

# colcon workspace
COPY monospheres /ws/src/monospheres
RUN source /opt/ros/jazzy/setup.bash && cd /ws \
 && (colcon init 2>/dev/null || true) \
 && colcon build --symlink-install

COPY docker /ws/docker
RUN chmod +x /ws/docker/*.bash /ws/docker/*.py 2>/dev/null || true

# Unreal Engine refuses to run as root: run the demo as the base image's non-root user `ubuntu`.
# /ws must be writable (MonoSpheres writes into its share directory).
RUN chown -R ubuntu:ubuntu /ws \
 && mkdir -p /opt/flightforge/mrs_flight_forge/Saved \
 && chown ubuntu:ubuntu /opt/flightforge /opt/flightforge/mrs_flight_forge /opt/flightforge/mrs_flight_forge/Saved
USER ubuntu
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp UAV_NAME=uav1 USE_SIM_TIME=true
WORKDIR /ws
CMD ["/ws/docker/run_synthetic.bash"]
