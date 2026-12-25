# DRAW-E: 4-DOF Robot Arm 🤖🦾

[![ROS 2 - Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blueviolet.svg)](https://docs.ros.org/en/jazzy/)
[![Gazebo - Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange.svg)](https://gazebosim.org/home)
[![MoveIt 2](https://img.shields.io/badge/MoveIt-2-blue.svg)](https://moveit.ros.org/)
[![MATLAB & Simscape](https://img.shields.io/badge/MATLAB-Simscape-red.svg)](https://www.mathworks.com/products/simscape.html)
[![CAD - SOLIDWORKS](https://img.shields.io/badge/CAD-SOLIDWORKS-crimson.svg)](https://www.solidworks.com/)


A complete end-to-end repository for a **4-Degree-of-Freedom Robotic Arm**. This project covers mechanical design in SOLIDWORKS, dynamic modeling in MATLAB/Simscape, simulation in Gazebo Harmonic, and kinematics/motion planning using ROS 2 Jazzy and MoveIt 2.

---

## 📸 Overview

![Photo of DRAW-E in RVIZ](images/drawe_in_rviz.png)

### Key Features
- **CAD & Mechanical Design:** Full assembly designed in SOLIDWORKS.
- **Physics Simulation:** High-fidelity simulation using **Gazebo Harmonic** integrated via `ros_gz_bridge`.
- **Multibody Dynamics:** **MATLAB / Simscape** model for dynamic analysis, trajectory generation, and custom controller design.
- **Motion Planning:** **MoveIt 2** configuration for forward/inverse kinematics, path planning, and obstacle avoidance.
- **ROS 2 Integration:** Built on **ROS 2 Jazzy Jalisco** (Ubuntu 24.04 LTS) using standard `ros2_control` hardware interfaces.

---

## 🛠 Tech Stack & Software Dependencies

| Component | Software / Tool | Version / Details |
| :--- | :--- | :--- |
| **OS** | Ubuntu | 24.04 LTS (Noble Numbat) |
| **Middleware** | ROS 2 | Jazzy Jalisco |
| **Simulator** | Gazebo | Harmonic |
| **Motion Planning**| MoveIt | MoveIt 2 |
| **CAD** | SOLIDWORKS | 2023-2026 |
| **Dynamics & Math**| MATLAB / Simscape | R2023b or newer |

---

## 📂 Repository Structure

```text
robot_arm_repo/
├── arduino                           # Arduino firmware files, pinouts and anything related
├── cad/                              # Raw SOLIDWORKS assembly files 
├── matlab_simscape/                  # Simscape Multibody models, Simulink controllers, and scripts
└── ros2/                             # ros2_control configurations and trajectory controllersand URDF exporter settings
    └── src/
        ├── arm_drawing/              # Drawing and coordination of the mission sequence
        ├── arm_vision/               # Computer vision nodes for both hand gestures and OCR
        ├── moveit_config/            # MoveIt 2 auto-generated and customized configuration package
        └── robot_arm_description/    # URDF, Xacro, mesh files (STL/DAE), and launch files

```

---

## 🚀 Getting Started

### Prerequisites

Ensure you have a working installation of ROS 2 Jazzy on Ubuntu 24.04.

1. **Install ROS 2 Jazzy Desktop:**
Follow the [official ROS 2 Jazzy Installation Guide](https://docs.ros.org/en/jazzy/Installation.html).
2. **Install Required Packages:**
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-moveit \
  ros-jazzy-moveit-setup-assistant \
  ros-jazzy-moveit-configs-utils \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-urdf-tutorial \
  ros-jazzy-rqt-joint-trajectory-controller \
  ros-jazzy-cv-bridge \
  python3-opencv

```



### Installation

1. **Clone the Repo:**
```bash
git clone https://github.com/<YOUR-USERNAME>/robot_arm_repo.git
```


2. **Install Package Dependencies:**
```bash
cd ~/robot_arm_repo
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```


3. **Build and Source:**
```bash
cd ~/robot_arm_repo/ros2
colcon build --symlink-install
source install/setup.bash
```

---

## 💥 Running the System
### Test in RVIZ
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
### Run Full Simulation Stack (Gazebo, RVIZ, MotionPlanning)
```bash
ros2 launch moveit_config main_sim.launch.py
```
### Run Letter Drawing
```bash
ros2 run arm_drawing trajectory_drawer
```
---

## ⚙️ CAD to ROS 2 Workflow

1. **SOLIDWORKS Export:** Designed using the `sw2urdf` plugin or exported as a Simscape Multibody XML.
2. **Mesh Optimization:** Exported `.STL` / `.DAE` visual and collision meshes are placed in `arm_description/meshes/`.
3. **URDF/Xacro Refinement:** Inertial parameters ($I_{xx}, I_{yy}, I_{zz}$), joint limits, and `ros2_control` tags are integrated into `arm_description/urdf/robot.urdf.xacro`.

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
* Jasmin Sami: [es.jasmin.samy2024@alexu.edu.eg](es.jasmin.samy2024@alexu.edu.eg])
* 


