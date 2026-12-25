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
├── matlab/                                   # MATLAB/Simscape models (draw_e_traj.slx), trajectory.m, servo_angles.m, run_arm.m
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

### 1. ROS 2 Software Pipeline
- **`task_coordinator` (`arm_drawing`):** Central state machine holding the active mode (`HAND CONTROL`, `FACE ID`, `DRAWING`) and publishing `/task/state` every 0.5 s and on every transition. Switches to `FACE ID` on `/hand_controller/origin_locked`, to `DRAWING` on `/face_id/face_detected`, and back to `HAND CONTROL` on `/drawer/drawing_complete`.
- **`trajectory_drawer` (`arm_drawing`):** Listens for a target letter (`M`, `O`, `K`, `A`, `J`) while in `DRAWING`, imports paths from `letter_paths.py`, maps millimeters to the robot base frame (`X = x0 - y/1000`, `Y = y0 + x/1000`), subdivides segments (`<= 2.5 mm`), solves sequential `/compute_ik` (KDL position-only IK seeded with the previous solution), timestamps points based on a `0.6 rad/s` joint speed limit, and executes via `/execute_trajectory`.
- **`letter_paths.py` (`arm_drawing`):** Generates 60 × 100 mm letter strokes (`M`, `O`, `K`, `A`, `J`) with optional backlash compensation, corner dwells (`>= 45°` turns), and letter-specific tuning (`O` overlap, `A` crossbar extension).
- **`serial_bridge` (`arm_vision`):** Exposes `/arm_controller/follow_joint_trajectory` and `/gripper_controller/follow_joint_trajectory` action servers (plus `/joint_trajectory` subscriptions), publishes `/joint_states` at 50 Hz in pure URDF radians, applies per-joint direction (`dir`) and zero-angle offsets (`zero_deg`), clamps to `[0°, 180°]`, and streams comma-separated ASCII servo angles over `/dev/ttyACM0` at `115200` baud.
- **`hand_controller` (`arm_vision`):** Uses MediaPipe Hands in `HAND CONTROL` to select joints (1–4 fingers) and drive velocity via horizontal hand position (dead zone `0.15`, max `0.6 rad/s`). Fist stops; 2 s open palm toggles pause; 2 s OK gesture locks the drawing origin and publishes `/hand_controller/paper_z` and `/hand_controller/origin_locked`.
- **`face_recognition` (`arm_vision`):** Uses OpenCV YuNet and SFace (cosine similarity threshold `0.363`) in `FACE ID`. Confirming a known face for 4 s publishes the teammate's initial on `/face_id/letter` and triggers `/face_id/face_detected`.

### 2. Hardware & Arduino Firmware
- **Actuation:** 4× MG995R/MG996 servos (base, shoulder, forearm, wrist) + 1× SG90 (gripper) driven via PCA9685 at I2C address `0x40` (50 Hz PWM, `500–2500 µs` pulse range).
- **Power:** External high-current supply connected directly to the PCA9685 `V+` terminal with common ground to the Arduino. Calculated stall current is `7.85 A` (`9.42 A` with a 20% margin at 6 V).
- **Serial Protocol:** Receives `deg0,deg1,deg2,deg3,deg4\n` at `115200` baud, applies per-joint limits and max step rate (`3°/step` in `arm_firmware.ino`), and replies `K` (applied) or `ERR`.

### 3. MATLAB & Simscape Modeling
- **Kinematics (Peter Corke Robotics Toolbox):** Denavit-Hartenberg model (`d = 83.5 mm`, `a = [0, 100, 99.5, 191] mm`) used to verify forward kinematics, inverse kinematics, and the 3D reachable workspace (~`390 mm` horizontal, `474 mm` vertical).
- **Simscape Multibody (`draw_e_traj.slx`):** Built from URDF and STL meshes (`g = 9.81 m/s²`). Uses a cubic polynomial trajectory (`trajectory.m`, 45 waypoints over 88 s), Levenberg-Marquardt position-only IK, computed-torque joint motion, and logs `qLog` at `0.02 s`.
- **MATLAB-to-Hardware Replay:** `servo_angles.m` resamples `qLog` to 50 Hz, applies direction/offset calibration (`s = d·q + o`) and linear gripper mapping (`[-5°, 20°]` → `[70°, 110°]`), and `run_arm.m` / `send.m` stream the trajectory to the Arduino over USB serial.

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

**Team (DRAW-E):**
- **Jasmin Sami** (10148): [LinkedIn](https://www.linkedin.com/in/jasmin-sami-95907121b) | [es.jasmin.samy2024@alexu.edu.eg](mailto:es.jasmin.samy2024@alexu.edu.eg) 
- **Karma Ahmed** (9961): [LinkedIn](https://www.linkedin.com/in/karma-negm-50a094293/) | [es.karma.ahmed2024@alexu.edu.eg](mailto:es.karma.ahmed2024@alexu.edu.eg)
- **Mohamed Hesham** (10258): <!-- email -->
- **Mohamed Ehab** (10505): <!-- email -->
- **Abdelrahman Samy** (10200): [LinkedIn](https://www.linkedin.com/in/abdelrahman-samy-313a55379) | [faikabdelrahman61@gmail.com](mailto:faikabdelrahman61@gmail.com)
- **Omar Nemr** (11232): <!-- email -->
