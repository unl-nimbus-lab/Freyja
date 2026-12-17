# Freyja (ICRA 2021) -- ROS 1 Noetic image with a headless closed-loop demo.
#
# Freyja is a flight stack (state_manager -> lqg_control -> autopilot handler).
# The repository has no simulator, so the demo closes the loop with a small
# multirotor model (docker/freyja_sim.py): it consumes Freyja's /rpyt_command
# (roll, pitch, yaw-rate, thrust in N), integrates translational dynamics with a
# first-order attitude lag and an optional constant wind force, and publishes a
# motion-capture pose (geometry_msgs/TransformStamped, ENU) that Freyja's
# state_manager consumes exactly as it would consume Vicon on the real vehicle.
#
# Build:   docker build --progress=plain -t freyja:demo .
#
# Run all scenarios (hover, circle, waypoint manager, wind with bias compensation
# off/on); prints per-scenario metrics and "[demo] RESULT: PASS|FAIL":
#          docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void freyja:demo
#
# One scenario only:
#          docker run --rm freyja:demo /freyja/docker/run_demo.sh circle
#          (scenarios: hover circle waypoint wind_off wind_on)
#
# Results (CSV traces + summary) go to $DEMO_OUT (default: a fresh temporary dir);
# mount a host directory to keep them:
#          docker run --rm -e DEMO_OUT=/out -v "$PWD/out":/out freyja:demo
#
# Interactive shell with the workspace sourced:
#          docker run --rm -it freyja:demo bash

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive

# mavros is needed by autopilot_handler/apm_handler (Pixhawk interface);
# python-is-python3 because freyja_examples/src/waypoint_provider.py uses #!/usr/bin/python.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential libeigen3-dev python-is-python3 python3-numpy \
        ros-noetic-cmake-modules ros-noetic-tf ros-noetic-mavros ros-noetic-mavros-msgs \
        ros-noetic-geometry-msgs ros-noetic-nav-msgs ros-noetic-sensor-msgs ros-noetic-std-srvs \
        ros-noetic-rosbag \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/Freyja
RUN ln -s /catkin_ws/src/Freyja /freyja

WORKDIR /catkin_ws
RUN . /opt/ros/noetic/setup.sh \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release \
    && true

RUN useradd -m -s /bin/bash freyja \
    && echo ". /catkin_ws/devel/setup.bash" >> /home/freyja/.bashrc
USER freyja
ENV HOME=/home/freyja ROS_HOME=/home/freyja/.ros

CMD ["/freyja/docker/run_demo.sh"]
