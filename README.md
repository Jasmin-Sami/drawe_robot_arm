<div align="center">
  <img src="docs/logo/logo.png" alt="DRAW-E Logo" width="220" />

  # DRAW-E: 4-DOF Robot Arm 🤖🦾

  [![ROS 2 - Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blueviolet.svg)](https://docs.ros.org/en/jazzy/)
  [![Gazebo - Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange.svg)](https://gazebosim.org/home)
  [![MoveIt 2](https://img.shields.io/badge/MoveIt-2-blue.svg)](https://moveit.ros.org/)
  [![MATLAB & Simscape](https://img.shields.io/badge/MATLAB-Simscape-red.svg)](https://www.mathworks.com/products/simscape.html)
  [![CAD - SOLIDWORKS](https://img.shields.io/badge/CAD-SOLIDWORKS-crimson.svg)](https://www.solidworks.com/)
</div>

A complete end-to-end repository for **DRAW-E**, a **4-Degree-of-Freedom Robotic Arm** built for autonomous letter drawing. This project integrates mechanical design in SOLIDWORKS, kinematic modeling in MATLAB (Peter Corke Robotics Toolbox), multibody dynamics in Simscape, physics simulation in Gazebo Harmonic, motion planning with ROS 2 Jazzy & MoveIt 2, Arduino/PCA9685 actuation, and computer vision (hand-gesture control & face recognition).

---

## 📸 Overview

![Photo of DRAW-E in RVIZ](docs/figures/robot_cutout.png)

### Key Features
- **Hybrid Mechanical Design:** Wood links paired with a 3D-printed stator/rotor base and pen-holding gripper, designed in SOLIDWORKS.
- **Hardware & Power:** 4× MG995R/MG996 servos (base, shoulder, forearm, wrist) + 1× SG90 micro servo (gripper) driven by a PCA9685 I2C PWM driver (powered by a dedicated external supply).
- **ROS 2 & MoveIt 2 Control:** Real-time trajectory planning and execution using ROS 2 Jazzy, MoveIt 2 (`KDL` position-only IK), and a custom 50 Hz `serial_bridge` node.
- **Physics Simulation:** Full visualization and physics simulation in **RViz2** and **Gazebo Harmonic** via `ros_gz_bridge`.
- **MATLAB & Simscape:** Kinematic modeling (FK/IK/workspace), multibody simulation (`draw_e_traj.slx`), and direct Arduino replay scripts.
- **Computer Vision (Bonus):** MediaPipe Hands gesture control for manual positioning/origin locking and OpenCV YuNet/SFace face recognition to trigger each team member's initial (`M`, `O`, `K`, `A`, `J`).

---

## 🛠 Tech Stack & Software Dependencies

| Component | Software / Tool | Version / Details |
| :--- | :--- | :--- |
| **OS** | Ubuntu | 24.04 LTS (Noble Numbat) |
| **Middleware** | ROS 2 | Jazzy Jalisco |
| **Simulator** | Gazebo | Harmonic |
| **Motion Planning** | MoveIt | MoveIt 2 (`KDL` position-only IK, `OMPL`) |
| **Computer Vision** | OpenCV / MediaPipe | YuNet, SFace, MediaPipe Hands |
| **CAD** | SOLIDWORKS | 2023–2026 |
| **Dynamics & Math** | MATLAB / Simscape | R2023b or newer + Peter Corke Robotics Toolbox |
| **Firmware** | Arduino | `arm_firmware.ino` + PCA9685 (I2C `0x40`, 115200 baud) |

---

## 📂 Repository Structure

```text
robot_arm_repo/
├── cad/                                      # Exported CAD files (STEP, STL, etc.)
├── docs/                                     # Project documentation, reports, logo, and figures
├── firmware/                                 # Arduino firmware (arm_firmware.ino), pinouts, and hardware code
├── matlab/                                   # Standalone MATLAB & Simscape system
│   ├── matlab_simscape/
│   │   ├── robot_arm_description/            # Local URDF/mesh copy for Simscape
│   │   ├── draw_e_traj.slx                   # Main Simscape Multibody trajectory & IK simulation
│   │   ├── robot_arm.slx                     # Base Simscape arm model
│   │   ├── robot_arm.urdf                    # URDF imported by Simscape
│   │   ├── rigidbodytree.m                   # rigidBodyTree model definition
│   │   ├── trajectory.m                      # Combined M, J, K, O, A waypoint generator
│   │   ├── traj_{A,J,K,M,O}.m                # Individual letter trajectory scripts
│   │   ├── robot_calib.m                     # Servo calibration helper
│   │   ├── servo_angles.m                    # qLog-to-servo conversion & limit checks
│   │   ├── run_arm.m                         # Real-time trajectory replay script
│   │   └── send.m                            # Serial handshake sender to Arduino
│   └── workspace/
│       ├── build_robot.m                     # Kinematic & workspace model builder
│       └── *.SLDASM / *.SLDPRT / *.stl       # CAD assemblies, parts & link meshes
├── ros2/                                     # ROS 2 Jazzy workspace
│   └── src/
│       ├── arm_drawing/                      # Mission coordination & Cartesian letter drawing
│       │   └── arm_drawing/
│       │       ├── letter_paths.py           # Letter geometry (M, O, K, A, J), backlash/dwell tuning & action builder
│       │       ├── state_selector.py         # Manual state selection helper
│       │       ├── task_coordinator.py       # State machine (HAND CONTROL -> FACE ID -> DRAWING)
│       │       ├── trajectory_drawer.py      # Sequential IK + MoveIt trajectory execution
│       │       ├── trajectory_drawer_markerversion.py # Alternate marker/visualization version
│       │       └── visualize_letters.py      # Letter path visualization script
│       ├── arm_vision/                       # Vision nodes, real-hardware launch files & serial bridge
│       │   ├── arm_vision/
│       │   │   ├── cam_display.py            # Live camera feed & debug overlay viewer
│       │   │   ├── face_recognition.py       # YuNet + SFace team member identification
│       │   │   ├── hand_controller.py        # MediaPipe Hands gesture-to-joint controller
│       │   │   ├── jog_bridge.py             # Joint jogging interface
│       │   │   └── serial_bridge.py          # ROS 2 <-> Arduino/PCA9685 serial bridge (50 Hz, 115200 baud)
│       │   ├── launch/                       # vision_control_real.launch.py and related launch files
│       │   ├── models/                       # YuNet & SFace ONNX models
│       │   └── references/                   # Reference face images for team members
│       ├── moveit_config/                    # MoveIt 2 configuration (SRDF, kinematics, controllers, launch files)
│       └── robot_arm_description/            # URDF/Xacro, meshes (STL/DAE), display & Gazebo launch files
├── solidworks/                               # Raw SOLIDWORKS assembly and part files
├── .gitignore                                # Git ignore rules
└── README.md                                 # Project documentation
```

---

## 🧩 System Architecture

### Hardware & Arduino Firmware
- **Actuation:** 4× MG995R/MG996 servos (base, shoulder, forearm, wrist) + 1× SG90 (gripper) driven via PCA9685 at I2C address `0x40` (50 Hz PWM, `500–2500 µs` pulse range).
- **Power:** External high-current supply connected directly to the PCA9685 `V+` terminal with common ground to the Arduino. Calculated stall current is `7.85 A` (`9.42 A` with a 20% margin at 6 V).
- **Serial Protocol:** Receives `deg0,deg1,deg2,deg3,deg4\n` at `115200` baud, applies per-joint limits and max step rate (`3°/step` in `arm_firmware.ino`), and replies `K` (applied) or `ERR`.

---

## 📊 MATLAB & Simscape Standalone System (`matlab`)

Alongside the ROS 2 workspace, the project includes a **completely standalone MATLAB & Simscape pipeline** built from the same URDF and STL meshes. It validates kinematics and dynamics in simulation, computes joint-space trajectories, and streams servo commands directly to the Arduino/PCA9685 over USB serial—no ROS 2 required.

### 1. Kinematic Modeling (Peter Corke Robotics Toolbox)

#### Denavit-Hartenberg (DH) Parameters
| Joint | `d` (mm) | `a` (mm) | `α` | Offset | Limits |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **1 — Base** | `83.5` | `0` | `90°` | `0°` | `±180°` |
| **2 — Shoulder** | `0` | `100` | `0°` | `90°` | `±90°` |
| **3 — Elbow** | `0` | `99.5` | `0°` | `0°` | `±90°` |
| **4 — Wrist** | `0` | `191` | `0°` | `0°` | `±90°` |

- **Forward Kinematics (FK):** Verified against CAD geometry (e.g., `[30°, -30°, -45°, -30°]` maps to `(X = 286.3, Y = 165.3, Z = 146.4) mm`).
- **Inverse Kinematics (IK):** Verified by plugging target solutions back into FK (e.g., target `(200, 100, 150) mm`).
- **Workspace Analysis:** Estimated using **30,000 random joint configurations** within joint limits (excluding points below or inside the base), giving a reachable envelope of ~**390 mm horizontal** and **474 mm vertical** (without self-collision checking).

> **Note:** Because the MATLAB model cleanly traced the target letters in simulation, it was used as the **reference baseline** to calibrate ROS 2/MoveIt 2 letter waypoints during real-world testing.

### 2. Simscape Multibody Simulation (`draw_e_traj.slx`)

The multibody model is imported directly from the robot's URDF and STL meshes with gravity set to `9.81 m/s²`. Each simulation run passes through four stages:

1. **Trajectory Generation (`trajectory.m`):** A cubic polynomial block moves through **45 waypoints**, spaced **2 s apart** (`88 s` total). Zero velocity at every waypoint produces straight-line segments with brief stops at each corner.
   - Draws `M`, `J`, `K`, `O`, and `A` (`60 × 100 mm`) sequentially at the same region, returning to the start pose between letters.
   - Pen heights: `z = 0.088 m` (drawing) and `z = 0.168 m` (raised), with an A4 sheet boundary check. (`O` uses 4 waypoints, producing a diamond shape.)
2. **Inverse Kinematics:** Uses a **Levenberg-Marquardt** solver enforcing joint limits, weighted for **position only** (ignoring orientation) to place `tcp_link` on each waypoint.
3. **Simscape Arm:** Drives the arm joints via motion input (computed torque). The gripper follows a separate signal that closes after the start and opens at the end.
4. **Verification & Logging:** A `Get Transform` block checks the measured TCP pose against the target, and joint angles are logged to `qLog` every `0.02 s`.

### 3. Direct Arduino Replay Pipeline

After simulation, the logged trajectory (`qLog`) is converted into calibrated servo commands and streamed directly to `arm_firmware.ino` over USB serial at `115200` baud:

| Script / File | Role | Details |
| :--- | :--- | :--- |
| **`trajectory.m`** | Waypoint generator | Builds the `M, J, K, O, A` Cartesian path (`60 × 100 mm`) and checks A4 bounds. |
| **`draw_e_traj.slx`** | Simscape model | Solves IK, simulates multibody dynamics, and logs `qLog` at `50 Hz` (`0.02 s`). |
| **`servo_angles.m`** | Angle calibration & check | Resamples `qLog` at `50 Hz`, applies `s = d·q + o` for arm joints and linear gripper mapping (`[-5°, 20°]` → `[70° closed, 110° open]`), plots limits, warns on out-of-range values, and clamps angles. |
| **`run_arm.m`** / **`send.m`** | Serial streamer | Waits for `READY` from the Arduino, smoothly ramps from home to the first pose in `150` steps, replays the trajectory in real time, and returns home in `150` steps. |

#### Servo Calibration & Firmware Limits
| Joint | PCA9685 Ch. | Direction (`d`) | Offset (`o`) | Limits | Home |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Base** | `0` | `+1` | `90°` | `0° – 180°` | `90°` |
| **Shoulder** | `1` | `-1` | `70°` | `10° – 170°` | `70°` |
| **Forearm** | `2` | `+1` | `90°` | `10° – 170°` | `90°` |
| **Wrist** | `3` | `-1` | `90°` | `0° – 170°` | `0°` |
| **Gripper** | `4` | Linear map | — | `20° – 160°` | `110°` |

**Serial Handshake:** Each line sends five comma-separated angles (`deg0,deg1,deg2,deg3,deg4\n`). The Arduino replies `K` when applied or `ERR` if parsing fails; MATLAB waits for the acknowledgement before sending the next line (`6 s` timeout).

### ⚠️ Notes for Contributors
- **Independent Calibration:** `servo_angles.m` uses its own direction/offset table (`s = d·q + o`), separate from `serial_bridge.py` in ROS 2. Keep both aligned if you remount a servo horn.
- **Safety Ramping:** Both `run_arm.m` (`150`-step start/return ramp) and `arm_firmware.ino` (`3°/step` max change) are configured to prevent sudden jumps on power-up and playback.

---

## 🎛️ ROS 2 Workspace & Node Architecture (`ros2`)

The `ros2/` workspace separates camera capture, computer vision, task coordination, trajectory generation, and hardware actuation into independent nodes. This makes it easy to debug vision thresholds, drawing paths, or MoveIt 2 planning separately without restarting the whole system.

### System Nodes

| Package | Node / Executable | Role & Pipeline | Key Topics / Services / Actions |
| :--- | :--- | :--- | :--- |
| **`usb_cam`** *(apt package)* | `usb_cam_node_exe` | Captures frames from the USB webcam at `1280×720` (30 FPS) and publishes standard ROS 2 images. | **Pub:** `/image_raw` (`sensor_msgs/Image`) |
| **`arm_vision`** | `hand_controller` | Active in `HAND CONTROL`. Uses **MediaPipe Hands** to track landmarks: 1–4 raised fingers select the joint (base, shoulder, forearm, gripper), horizontal hand position sets velocity (dead zone `0.15`, max `0.6 rad/s`), a fist stops, a 2 s open palm toggles pause, and a 2 s **OK** gesture locks the drawing origin. | **Sub:** `/image_raw`, `/task/state`<br>**Pub:** `/hand_controller/paper_z`, `/hand_controller/origin_locked`, `/hand_controller/debug_image`, `/arm_controller/joint_trajectory` |
| **`arm_vision`** | `face_recognition` | Active in `FACE ID`. Uses OpenCV **YuNet** and **SFace** (cosine similarity threshold `0.363`) to match team members against `references/`. Confirms a known face for 4 s before publishing their initial (`M`, `O`, `K`, `A`, `J`). | **Sub:** `/image_raw`, `/task/state`<br>**Pub:** `/face_id/letter`, `/face_id/face_detected`, `/face_id/debug_image`, `/face_id/overlay` |
| **`arm_vision`** | `jog_bridge` | Bridges manual/vision jogging commands to the arm trajectory controllers. | **Pub:** `/arm_controller/joint_trajectory`, `/gripper_controller/joint_trajectory` |
| **`arm_vision`** | `cam_display` | Displays the live annotated camera feed with hand-control and face-recognition overlays. | **Sub:** `/hand_controller/debug_image`, `/face_id/debug_image` |
| **`arm_vision`** | `serial_bridge` | Connects ROS 2 / MoveIt 2 to the Arduino/PCA9685 over `/dev/ttyACM0` (`115200` baud). Applies `dir` and `zero_deg` calibration, clamps to `[0°, 180°]`, and streams ASCII servo angles while publishing `/joint_states` at 50 Hz in pure URDF radians. | **Servers:** `/arm_controller/follow_joint_trajectory`, `/gripper_controller/follow_joint_trajectory`<br>**Sub:** `/arm_controller/joint_trajectory`, `/gripper_controller/joint_trajectory`<br>**Pub:** `/joint_states` |
| **`arm_drawing`** | `task_coordinator` | State machine managing `HAND CONTROL` → `FACE ID` → `DRAWING` → `HAND CONTROL`. Publishes the active state every `0.5 s` and on every transition so nodes never fight over the arm. | **Sub:** `/hand_controller/origin_locked`, `/face_id/face_detected`, `/drawer/drawing_complete`<br>**Pub:** `/task/state` |
| **`arm_drawing`** | `trajectory_drawer` | Active in `DRAWING`. Loads 60 × 100 mm strokes from `letter_paths.py` (with optional backlash compensation & corner dwells), maps them to `base_link` (`X = x0 - y/1000`, `Y = y0 + x/1000`), subdivides to `≤ 2.5 mm`, solves sequential KDL position-only IK (seeded with the previous solution), timestamps points (`0.6 rad/s`), and executes the trajectory. | **Sub:** `/task/state`, `/face_id/letter`, `/hand_controller/paper_z`, `/joint_states`<br>**Pub:** `/drawer/drawing_complete`<br>**Clients:** `/move_action`, `/compute_ik`, `/execute_trajectory` |
| **`arm_drawing`** | `state_selector` | Manual helper node for switching states during testing and debugging. | **Pub:** `/task/state` |

### ⚠️ Notes for Contributors
- **Joint Name Alignment:** Keep joint names identical across `robot_arm_description` (URDF/Xacro), `moveit_config` (SRDF & controller `.yaml` files), and `serial_bridge.py`.
- **Hardware vs. Simulation:** Keep `use_sim_time:=False` when running real hardware via `vision_control_real.launch.py` / `main_real.launch.py`, and use `main_sim.launch.py` for Gazebo Harmonic.
- **Controller & Bridge Checks:** Verify active controllers (in Gazebo/`ros2_control`) or confirm serial state publishing (on real hardware):
  ```bash
  # In simulation (ros2_control)
  ros2 control list_controllers

  # On real hardware (serial_bridge)
  ros2 topic echo /joint_states --once
  ```

---

## 🚀 Getting Started

### Prerequisites

Ensure you have a working installation of **ROS 2 Jazzy** on **Ubuntu 24.04**.

1. **Install ROS 2 Jazzy Desktop:**
   Follow the [official ROS 2 Jazzy Installation Guide](https://docs.ros.org/en/jazzy/Installation.html).
2. **Install Build & System Tools:**
   ```bash
   sudo apt update
   sudo apt install -y \
     python3-colcon-common-extensions \
     python3-rosdep \
     gnome-terminal
   ```
3. **Grant Serial Port Access (for real Arduino hardware):**
   ```bash
   sudo usermod -aG dialout $USER
   ```
   Log out and back in (or reboot) for this change to take effect.

---

### Installation

1. **Clone the Repo:**
   ```bash
   git clone [https://github.com/Jasmin-Sami/robot_arm_repo.git](https://github.com/Jasmin-Sami/robot_arm_repo.git)
   ```

2. **Install Package Dependencies:**
   ```bash
   cd ~/robot_arm_repo/ros2
   sudo rosdep init   # skip if already initialized
   rosdep update
   rosdep install --from-paths src --ignore-src -r -y
   ```

3. **Build and Source:**
   ```bash
   cd ~/robot_arm_repo/ros2
   colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
   source install/setup.bash
   ```

---

## 💥 Running the System

### Test in RViz
```bash
ros2 launch robot_arm_description display.launch.py
```

### Spawn DRAW-E in Gazebo Harmonic
```bash
ros2 launch robot_arm_description gazebo.launch.py
```

### Control DRAW-E in Gazebo Harmonic Using Slider UI
```bash
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
```

### Run Full Simulation Stack (Gazebo, RViz, MoveIt 2)
```bash
ros2 launch moveit_config main_sim.launch.py
```

### Run Full Real-Hardware Vision & Drawing System
```bash
ros2 launch arm_vision vision_control_real.launch.py
```
*(Starts `moveit_config/main_real.launch.py`, `usb_cam` at `1280×720 @ 30 FPS`, `hand_controller`, `face_recognition`, `jog_bridge`, `cam_display`, `task_coordinator`, `state_selector`, and `trajectory_drawer`.)*

### Run Letter Drawing Standalone
```bash
ros2 run arm_drawing trajectory_drawer
```

---

## ⚙️ CAD to ROS 2 Workflow

1. **SOLIDWORKS Export:** Export the assembly using the `sw2urdf` plugin for ROS 2 and/or as a Simscape Multibody XML.
2. **Mesh Optimization:** Exported `.STL` / `.DAE` visual and collision meshes are placed in `robot_arm_description/meshes/`.
3. **URDF/Xacro Refinement:** Inertial parameters ($I_{xx}, I_{yy}, I_{zz}$), joint limits, `tcp_link`, and `ros2_control` tags are integrated into `robot_arm_description/urdf/`.

---

## 🤝 Contributing

Contributions, issues, and feature requests are welcome!

1. Fork the Project
2. Create your Feature Branch (`git checkout -b feature/AwesomeFeature`)
3. Commit your Changes (`git commit -m 'Add some AwesomeFeature'`)
4. Push to the Branch (`git checkout -b feature/AwesomeFeature`)
5. Open a Pull Request

---

## 📬 Contact & Acknowledgments

**Team:**
- **Jasmin Sami**: [LinkedIn](https://www.linkedin.com/in/jasmin-sami-95907121b) | [es.jasmin.samy2024@alexu.edu.eg](mailto:es.jasmin.samy2024@alexu.edu.eg)
- **Karma Ahmed**: [LinkedIn](https://www.linkedin.com/in/karma-negm-50a094293/) | [es.karma.ahmed2024@alexu.edu.eg](mailto:es.karma.ahmed2024@alexu.edu.eg)
- **Mohamed Hesham**: [LinkedIn](https://www.linkedin.com/in/mohamed-hesham-11a46a356/) | [es.mohamed.hisham2024@alex.edu.eg](mailto:es.mohamed.hisham2024@alex.edu.eg)
- **Mohamed Ehab**: [LinkedIn](https://www.linkedin.com/in/mohamed-ehab-290686411/) | [es.mohamed.eyhab2024@alexu.edu.eg](mailto:es.mohamed.eyhab2024@alexu.edu.eg)
- **Abdelrahman Samy**: [LinkedIn](https://www.linkedin.com/in/abdelrahman-samy-313a55379) | [faikabdelrahman61@gmail.com](mailto:faikabdelrahman61@gmail.com)
- **Omar Nemr**: [LinkedIn](https://www.linkedin.com/in/omar-elnemr-5586b4243/) | [es.omar.youssef2024@alexu.edu.eg](mailto:es.omar.youssef2024@alexu.edu.eg)