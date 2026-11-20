# 🎛️ ROS 2 Control Package (`ros2`)

This folder contains the `ros2_control` hardware interface setups, controller manager parameters, and trajectory controller configurations for low-level arm execution.

### 📌 Contents
* **Controller Configs (`.yaml`):** Parameter definitions for `ros2_control`, including Joint Trajectory Controllers (`joint_trajectory_controller`) and the Joint State Broadcaster (`joint_state_broadcaster`).
* **Hardware Interface Definitions:** Configuration files linking hardware plugins (simulated Gazebo interfaces or real micro-ROS/hardware drivers) to ROS 2 control interfaces.
* **Launch Scripts:** Scripts to start the Controller Manager and spawn/activate required controllers during bringup.

---

### ⚠️ Note for Contributors
* **Joint Name Alignment:** Ensure joint names in the `.yaml` controller configs match the exact joint names defined in `arm_description`.
* **Hardware vs. Simulation:** Keep hardware interface tags cleanly separated for Gazebo simulation plugins vs. physical board interfaces.
* **Controller State Checks:** Always verify that controllers load and activate cleanly without dropping communication loops:
  ```bash
  ros2 control list_controllers