# TWA Vision-to-Motion

Real-time object detection driving a 7-DoF Franka Panda arm via ROS 2 and MoveIt 2.

A depth camera streams RGB + depth, YOLO locates a target object, its pixel is
back-projected into 3-D using the camera intrinsics, transformed into the robot
base frame, and published as a goal. A MoveIt 2 controller plans and executes
the motion.

## Screenshots

| Live detection + debug overlay | RViz — Panda arm following target |
|---|---|
| ![Live detection](../../docs/WK_1.png) | ![RViz motion](../../docs/WK_2.png) |

---

## Problem statement

Classical pick-and-place and visual-servoing demos usually require tightly-coupled
vendor stacks or one-off scripts. This project shows a clean, minimal,
**ROS 2-native** pipeline that combines:

- modern real-time detection (Ultralytics YOLO, CUDA-accelerated),
- a real USB depth camera (Orbbec Gemini 335Lg) over the open pyorbbecsdk,
- MoveIt 2 motion planning,
- standard ROS 2 topics/TF/launch files,

into a single launchable demo that anyone with the same hardware can reproduce.

**Objective**: take a live camera feed, detect one user-specified COCO class,
and drive a simulated Panda arm to the object's 3-D location in its own base
frame.

---

## Key features

- Live YOLO detection filtered to a configurable class (e.g. `mouse`, `bottle`,
  `cup`), so only the target object is reported.
- Aligned color + depth from the Orbbec Gemini 335Lg using `AlignFilter`.
- Pinhole back-projection using the camera's true intrinsics (fx, fy, cx, cy
  queried from the SDK).
- tf2 lookup from `camera_link` → `panda_link0`, with a hard-coded fallback for
  demo mode.
- Rolling-mean smoothing (5 frames) + workspace clamping to keep targets safe.
- Non-blocking MoveIt controller with cooldown, min-move, and workspace-bounds
  throttling so the arm never replans on jitter.
- Live OpenCV debug window with bounding boxes, depth readouts, and a miniature
  depth colormap.
- Single launch file starts the static TF, vision node, and MoveIt controller
  together.

---

## System architecture

```
 +-------------------+       RGB + Depth        +-----------------+
 | Orbbec Gemini 335 | -----------------------> |  vision_node.py |
 +-------------------+                          |   (Python)      |
                                                |                 |
                                                | YOLO detection  |
                                                | Depth sample    |
                                                | Pinhole unproj  |
                                                | tf2 transform   |
                                                | Smoothing+clamp |
                                                +---+------+------+
                                                    |      |
                                   /target_pose     |      |  /twa/vision_image
                            (PointStamped)          |      |  (sensor_msgs/Image)
                                                    v      v
                                        +-----------+------+
                                        | moveit_controller|
                                        |    (C++)         |
                                        |                  |
                                        | Throttle         |
                                        | Plan (RRTConnect)|
                                        | Execute          |
                                        +---------+--------+
                                                  |
                                                  v
                                        +------------------+
                                        | MoveIt 2         |
                                        | move_group       |
                                        | panda_arm group  |
                                        +------------------+
```

- `vision_node.py` — Python; owns camera, YOLO, TF, and publishing.
- `moveit_controller` — C++; owns MoveIt 2 interaction. (C++ used because the
  MoveIt 2 Python binding is less complete.)

---

## Tech stack

| Layer | Technology |
|---|---|
| Middleware | ROS 2 Jazzy (rclpy + rclcpp) |
| Motion planning | MoveIt 2, OMPL (RRTConnect) |
| Vision | Ultralytics YOLO26, OpenCV |
| ML backend | PyTorch (CUDA 13) |
| Camera SDK | Orbbec pyorbbecsdk v2 |
| Build | colcon + ament_cmake |
| Languages | Python 3.12, C++17 |

---

## Hardware requirements

**Tested on** (this repo's development machine):

| Component | Spec |
|---|---|
| CPU | Intel Core i9-14900 (24 cores, 48 threads) |
| RAM | 125 GiB |
| GPU | NVIDIA GeForce RTX 5060, 8 GiB VRAM |
| NVIDIA driver | 580.126.09 |
| CUDA runtime | 13.0 |
| Depth camera | Orbbec Gemini 335Lg (USB 3.0) |
| Robot | Franka Panda (simulated via MoveIt mock controllers) |

**Minimum practical** (not a hard requirement, but below this YOLO will be slow):

- 4-core x86_64 CPU, 8 GiB RAM
- Any CUDA-capable GPU with ≥ 4 GiB VRAM (for real-time inference); CPU-only
  also works but at a few Hz
- USB 3.0 port for the Orbbec camera

---

## Software requirements

| Software | Version |
|---|---|
| OS | Ubuntu 24.04.4 LTS (Noble) |
| Kernel | 6.17 |
| ROS 2 | Jazzy Jalisco |
| Python | 3.12 |
| PyTorch | 2.11.0+cu130 |
| Ultralytics | 8.4.41 |
| OpenCV (Python) | 4.10.0 |
| NumPy | 1.26.4 |
| pyorbbecsdk | 2.0.18 |

### ROS 2 apt packages

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-moveit \
  ros-jazzy-moveit-resources-panda-moveit-config \
  ros-jazzy-joint-trajectory-controller \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-rqt-image-view \
  python3-colcon-common-extensions \
  python3-pyqt5
```

### Orbbec camera udev rules (one-time, run once)

```bash
# from the Orbbec SDK download:
sudo cp 99-orbbec.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### Python dependencies

Install into a dedicated env (conda or venv) — these are **not** rosdep-
resolvable. See [`requirements.txt`](../../requirements.txt) for exact versions.

```bash
# conda (recommended — matches the dev setup)
conda create -n twa python=3.12 -y
conda activate twa
pip install -r requirements.txt
pip install /path/to/pyorbbecsdk-2.0.18-cp312-cp312-linux_x86_64.whl
```

`pyorbbecsdk` is not on PyPI — install from the wheel that ships with the
[Orbbec SDK](https://github.com/orbbec/pyorbbecsdk) release for your Python
version.

---

## Installation

```bash
# 1. Create a ROS 2 workspace
mkdir -p ~/twa_vision_ws/src
cd ~/twa_vision_ws/src

# 2. Clone this repo
git clone https://github.com/ParameswaranNamboothiriK2000/twa_vision.git

# 3. Build
cd ~/twa_vision_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select twa_vision
source install/setup.bash
```

---

## Usage

Three terminals. Each one sources ROS 2; the vision terminal also activates
the Python env that has the pip deps.

### Terminal 1 — MoveIt Panda demo
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
```
Wait for `You can start planning now!`.

### Terminal 2 — Vision + MoveIt controller
```bash
source /opt/ros/jazzy/setup.bash
conda activate twa      # or: source ~/twa_venv/bin/activate
source ~/twa_vision_ws/install/setup.bash
ros2 launch twa_vision twa_vision.launch.py
```
Wait for `TWA Vision Node READY` and `MoveIt 2 ready | EEF: panda_hand`.
A live OpenCV window appears — show the target object to the camera.

### Terminal 3 — Topic monitor (optional)
```bash
source /opt/ros/jazzy/setup.bash
source ~/twa_vision_ws/install/setup.bash
ros2 topic echo /vision_status
```

### Quick sanity checks
```bash
ros2 topic hz /target_pose               # ~15 Hz while detecting
ros2 run tf2_ros tf2_echo panda_link0 camera_link
ros2 topic echo /joint_states --once     # joint positions after a move
```

---

## Project structure

```
twa_vision_ws/
├── .gitignore                   # ignores build/install/log/*.pt
├── requirements.txt             # Python deps (pip)
└── src/
    └── twa_vision/
        ├── CMakeLists.txt       # ament_cmake; builds C++ node, installs Python
        ├── package.xml          # ROS 2 package manifest
        ├── README.md            # this file
        ├── launch/
        │   └── twa_vision.launch.py   # static TF + vision + controller
        ├── scripts/
        │   └── vision_node.py   # camera + YOLO + TF + publisher (Python)
        ├── src/
        │   └── moveit_controller.cpp  # MoveIt 2 planner/executor (C++)
        ├── config/              # (reserved for YAML params)
        ├── msg/ srv/            # (reserved — no custom msgs yet)
        └── include/ urdf/       # (unused at this time)
```

---

## Configuration

Top-of-file constants in [`scripts/vision_node.py`](scripts/vision_node.py):

| Constant | Meaning |
|---|---|
| `TARGET_CLASSES` | Tuple of COCO class names (e.g. `('mouse',)`) |
| `YOLO_MODEL` | Weights file — auto-downloads if missing |
| `CONFIDENCE_THRESHOLD` | Minimum detection score (0–1) |
| `DEPTH_MIN`, `DEPTH_MAX` | Accept depth in this range (metres) |
| `WORKSPACE_{X,Y,Z}_{MIN,MAX}` | Clamp published target into this box |
| `PUBLISH_RATE_HZ` | Vision loop rate |
| `SHOW_CV_WINDOW` | Toggle live OpenCV window |

Top-of-file constants in [`src/moveit_controller.cpp`](src/moveit_controller.cpp):

| Constant | Meaning |
|---|---|
| `PLANNING_GROUP`, `EEF_LINK` | MoveIt 2 group and end-effector |
| `MOVE_COOLDOWN_SEC` | Wait between consecutive moves |
| `MIN_MOVE_DISTANCE` | Ignore targets within this radius of the last |
| `MAX_VELOCITY_SCALE`, `MAX_ACCEL_SCALE` | Safety scaling |
| Workspace bounds | Must match `vision_node.py` |

Camera-mount static TF is in [`launch/twa_vision.launch.py`](launch/twa_vision.launch.py).
Edit `--x / --y / --z / --roll / --pitch / --yaw` to match your real mount.

---

## Results / outputs

- **`/target_pose`** (`geometry_msgs/PointStamped`) — 3-D target in
  `panda_link0` frame at ≈15 Hz while the object is detected.
- **`/vision_status`** (`std_msgs/String`) — human-readable log:
  `DETECTED|mouse|conf=0.54|depth=0.250m|pos=(0.254,-0.009,0.793)`.
- **`/twa/vision_image`** (`sensor_msgs/Image`) — annotated camera feed (green
  box, depth text, small depth-colormap PIP).
- **Live OpenCV window** — same as the image topic, no `rqt` needed.
- **Robot motion** — Panda arm moves to each target in RViz; controller logs
  `Moved! Total: N`.

---

## Limitations and known issues

- **COCO classes only.** Pretrained YOLO weights have 80 classes; "drinking
  glass" (steel tumbler) is not one of them — use `cup` / `wine glass`, or
  fine-tune on a custom dataset.
- **Demo-only TF**: static camera mount values in the launch file are
  placeholders. Re-measure and/or replace with a proper calibration for real
  deployment.
- **Fallback transform** in `_fallback_transform()` is hard-coded for top-down
  mounting — delete once a real TF is in place.
- **Depth scale**: Orbbec SDK reports millimetres; we divide by 1000 inside
  `_depth_at()`. Re-verify for other Orbbec models.
- **Simulation only**: MoveIt `mock_components/GenericSystem` is used; wiring
  up a real Franka controller is out of scope here.
- **Single-object** — only the highest-confidence detection of the target
  class is used per frame.
- Duplicate logging warnings from MoveIt (`Publisher already registered for
  node name: 'moveit_controller'`) are harmless noise.

---

## Future improvements

- [ ] Move tunable constants to a YAML + ROS 2 parameter system.
- [ ] Replace the fallback transform once a proper `hand_eye`-style calibration
      is done.
- [ ] Drive a real Panda (or UR / xArm) by swapping the MoveIt config.
- [ ] Multi-object tracking with class filtering and target selection
      (closest / largest / most-confident).
- [ ] Grasp orientation from object principal axes rather than a hard-coded
      top-down RPY.
- [ ] Custom-trained YOLO weights for domain-specific objects (e.g. industrial
      tools, SKUs).
- [ ] Dockerfile / devcontainer for reproducibility.

---

## License

This repository is released under the **MIT License** — see [LICENSE](../../LICENSE).

MIT is chosen for permissive reuse: short, widely understood, compatible with
the license of the upstream dependencies (ROS 2 Apache 2.0, Ultralytics AGPL
for the *code*, with pretrained weights usable under AGPL terms — read their
license if you redistribute weights).

---

## Maintainer

**Parameswaran Namboothiri K.**
GitHub: [ParameswaranNamboothiriK2000](https://github.com/ParameswaranNamboothiriK2000)
Email: parameswarannamboothirik@gmail.com
