# 🌐 Gazebo Simulation Package (`gazebo`)

This package contains the Gazebo Harmonic simulation environment, world configurations, launch scripts, and ROS 2 communication bridges.

### 📌 Contents
* **World Files (`.sdf` / `.world`):** Custom Gazebo Harmonic environments defining physics properties, lighting, ground planes, and obstacles.
* **Launch Scripts:** Python launch files (e.g., `gazebo.launch.py`) that start the Gazebo simulator, spawn the robot model, and bring up required nodes.
* **Bridge Configs (`.yaml`):** `ros_gz_bridge` configuration files defining bidirectional topic mappings between Gazebo Harmonic and ROS 2 Jazzy (e.g., `/clock`, joint states, command topics).

---

### ⚠️ Note for Contributors
* **Harmonic Standards:** Ensure all world and SDF files follow Gazebo Harmonic conventions—do not use legacy Gazebo Classic (`gazebo_ros`) plugins or syntax.
* **Bridge Topic Sync:** When adding new sensors, actuators, or controllers, update the `ros_gz_bridge.yaml` file with the correct topic names and message types.
* **Test Simulation:** Verify the spawn and bridge behavior before pushing:
  ```bash
  ros2 launch arm_gazebo gazebo.launch.py