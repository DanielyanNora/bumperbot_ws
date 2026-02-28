# ============================================================
# Stage 1: base — build the workspace (multi-arch: amd64 + arm64)
# ============================================================
FROM ros:humble-ros-base AS base

# Avoid interactive prompts during apt installs
ENV DEBIAN_FRONTEND=noninteractive

# Install build tools and ROS package dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    python3-colcon-common-extensions \
    python3-rosdep \
    # Core ROS2 C++ / Python client libraries
    ros-humble-rclcpp \
    ros-humble-rclcpp-action \
    ros-humble-rclcpp-components \
    ros-humble-rclcpp-lifecycle \
    # Message / interface packages
    ros-humble-std-msgs \
    ros-humble-geometry-msgs \
    ros-humble-nav-msgs \
    ros-humble-sensor-msgs \
    ros-humble-visualization-msgs \
    ros-humble-twist-mux-msgs \
    # TF2
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    # Robot description / state
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher-gui \
    # Control
    ros-humble-controller-manager \
    ros-humble-ros2-control \
    ros-humble-ign-ros2-control \
    ros-humble-twist-mux \
    # Joystick
    ros-humble-joy \
    ros-humble-joy-teleop \
    # Localization / navigation
    ros-humble-robot-localization \
    ros-humble-nav2-map-server \
    ros-humble-nav2-lifecycle-manager \
    ros-humble-nav2-amcl \
    ros-humble-slam-toolbox \
    # Python utilities
    python3-tf-transformations \
    # C++ linear algebra
    libeigen3-dev \
  && rm -rf /var/lib/apt/lists/*

# Re-initialise rosdep (base image may already have done this, but be safe)
RUN rosdep init 2>/dev/null || true && rosdep update

# Copy only source tree — build/ install/ log/ are excluded by .dockerignore
WORKDIR /ws
COPY src/ src/

# Resolve any remaining rosdep dependencies declared in package.xml files
RUN . /opt/ros/humble/setup.sh && \
    rosdep install --from-paths src --ignore-src -r -y

# Build the workspace
RUN . /opt/ros/humble/setup.sh && \
    colcon build --symlink-install \
      --cmake-args -DCMAKE_BUILD_TYPE=Release \
      --event-handlers console_cohesion+

# Make the workspace available to child stages / runtime shells
ENV WS_DIR=/ws

# ============================================================
# Stage 2: robot — lightweight, no Gazebo (amd64 + arm64)
# ============================================================
FROM base AS robot

# Entrypoint sources both the ROS2 underlay and the workspace overlay,
# then hands control to the command supplied at `docker run` / compose.
COPY <<'EOF' /ros_entrypoint.sh
#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
exec "$@"
EOF
RUN chmod +x /ros_entrypoint.sh

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]

# ============================================================
# Stage 3: simulation — adds Gazebo Fortress (amd64 only)
# ============================================================
FROM base AS simulation

# Install Gazebo Fortress and the ROS–Gazebo bridge
RUN apt-get update && apt-get install -y --no-install-recommends \
    ignition-fortress \
    ros-humble-ros-gz-sim \
    ros-humble-ros-gz-bridge \
  && rm -rf /var/lib/apt/lists/*

# X11 display forwarding (set at runtime via -e DISPLAY or compose env)
ENV DISPLAY=:0

COPY <<'EOF' /ros_entrypoint.sh
#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
exec "$@"
EOF
RUN chmod +x /ros_entrypoint.sh

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
