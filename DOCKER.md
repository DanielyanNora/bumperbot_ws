# BumperBot Docker Support

This workspace ships with a multi-stage `Dockerfile`, a `docker-compose.yml`, and a `.dockerignore` that together let you build and run BumperBot on both development machines and real robot hardware — without installing ROS2 locally.

---

## Image Targets

| Target | Base | Platforms | Purpose |
|--------|------|-----------|---------|
| `robot` | `ros:humble-ros-base` | `linux/amd64`, `linux/arm64` | Headless ROS2, runs on Raspberry Pi 4/5, Jetson, or any amd64 machine |
| `simulation` | `base` (above) | `linux/amd64` only | Full Gazebo Fortress stack for desktop simulation |

Both targets share a common `base` stage that installs all dependencies and builds the workspace, so the heavy compilation work is not duplicated.

---

## Prerequisites

- **Docker 24+** with the [Buildx plugin](https://docs.docker.com/buildx/working-with-buildx/) (included in Docker Desktop)
- For multi-arch builds on amd64: QEMU emulation
  ```bash
  docker run --privileged --rm tonistiigi/binfmt --install all
  ```
- For the simulation image: an X server running on the host (`$DISPLAY` set)

---

## Building

### Robot image (amd64 + arm64)

```bash
docker buildx build --platform linux/amd64,linux/arm64 \
  --target robot -t bumperbot:robot .
```

### Simulation image (amd64 only)

```bash
docker buildx build --platform linux/amd64 \
  --target simulation -t bumperbot:simulation .
```

> **Tip:** Add `--push` to push both tags to a registry, or `--load` to load a single-arch image into the local Docker daemon.

---

## Running

### With Docker Compose (recommended)

```bash
# Start the simulation container (Gazebo GUI forwarded to your screen)
docker compose up simulation

# Start the robot container (for use on hardware or headless testing)
docker compose up robot
```

Both services use `network_mode: host` so ROS2 DDS discovery works transparently between the container and the host (or other machines on the same LAN).

### With `docker run`

```bash
# Simulation — forward X11 display
docker run -it --rm \
  --network host \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  bumperbot:simulation

# Robot — mount hardware devices
docker run -it --rm \
  --network host \
  --privileged \
  -v /dev:/dev \
  bumperbot:robot
```

---

## Using the Images

Once inside a container the workspace is already sourced. You can run any ROS2 command immediately:

```bash
# List bumperbot packages
ros2 pkg list | grep bumperbot

# Launch Gazebo + robot (simulation image)
ros2 launch bumperbot_description gazebo.launch.py world_name:=small_house

# Launch controllers
ros2 launch bumperbot_controller controller.launch.py

# Keyboard teleoperation
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r /cmd_vel:=/key_vel

# Mapping
ros2 run bumperbot_mapping mapping_with_known_poses \
  --ros-args -p use_sim_time:=true
```

---

## Image Architecture

```
ros:humble-ros-base  (multi-arch)
        │
        ▼
    ┌─────────────────────────────────────────────────┐
    │  base                                           │
    │  • apt deps (ROS2 pkgs, Eigen, rosdep, colcon)  │
    │  • rosdep install (resolves package.xml deps)   │
    │  • colcon build --symlink-install               │
    └──────────────┬──────────────────────────────────┘
                   │
          ┌────────┴────────┐
          ▼                 ▼
      ┌────────┐     ┌────────────────────────┐
      │ robot  │     │      simulation         │
      │        │     │  + ignition-fortress    │
      │ amd64  │     │  + ros-gz-sim           │
      │ arm64  │     │  + ros-gz-bridge        │
      └────────┘     │  DISPLAY env + X11      │
                     └────────────────────────┘
```

---

## X11 / GUI Forwarding (simulation)

The simulation service mounts the host's X11 socket and passes `$DISPLAY` into the container. On most Linux desktops this works out of the box. If Gazebo fails to open:

```bash
# Allow the container (running as root) to connect to your X server
xhost +local:docker
docker compose up simulation
```

On macOS use [XQuartz](https://www.xquartz.org/) and set `DISPLAY=host.docker.internal:0`.

---

## Hardware Access (robot)

The `robot` service mounts `/dev` and runs with `privileged: true` so the container can reach:

- Serial ports (`/dev/ttyUSB*`, `/dev/ttyACM*`) — motor controllers, Arduino
- USB devices — cameras, IMUs
- GPIO / I2C / SPI — Raspberry Pi peripherals

---

## Key Design Decisions

| Decision | Choice | Reason |
|----------|--------|--------|
| Base image | `ros:humble-ros-base` | Official multi-arch (amd64 + arm64), minimal footprint |
| Dependency install | `rosdep install` + explicit `apt` | Catches both declared and transitive deps |
| Build system | `colcon build --symlink-install` | Standard ROS2 build tool; symlinks avoid copies |
| Gazebo separation | `simulation` stage only | Gazebo Fortress apt packages are amd64-only on Humble |
| Network mode | `host` | Required for ROS2 DDS multicast discovery |
| X11 forwarding | `/tmp/.X11-unix` volume | Standard approach for GUI apps in Docker |

---

## Troubleshooting

**`colcon build` fails during `docker build`**
Ensure the `src/` directory is present and intact. Run `docker build --no-cache` to rule out a stale layer.

**ROS2 nodes cannot discover each other across containers**
Both containers must share the same `ROS_DOMAIN_ID`. Set it consistently:
```bash
docker run -e ROS_DOMAIN_ID=42 ... bumperbot:robot
```

**Gazebo window does not appear**
Run `xhost +local:docker` on the host before starting the container, and confirm `echo $DISPLAY` is non-empty.

**arm64 build is very slow on an amd64 machine**
This is QEMU emulation. Use a native arm64 builder (e.g. a Raspberry Pi 5 or a cloud arm64 instance) and push to a registry, or use `docker buildx` with a remote arm64 node.
