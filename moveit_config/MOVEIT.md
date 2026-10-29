# 🦾 MoveIt 2 Configuration Package (`moveit_config`)

This package contains the MoveIt 2 motion planning configurations, semantic robot descriptions, kinematic solver setups, and trajectory execution launch files.

### 📌 Contents
* **SRDF (`.srdf`):** Semantic Robot Description Format defining arm planning groups, end-effector groups, named poses (e.g., `home`, `ready`), and self-collision rules.
* **Kinematics & Planning Configs (`.yaml`):** Configuration settings for kinematic solvers (KDL/TRAC-IK), path planners (OMPL), joint limits, and trajectory execution controllers.
* **Launch Files:** Scripts (e.g., `moveit.launch.py`, `demo.launch.py`) that bring up the MoveIt 2 planning pipeline, MoveGroup node, and RViz motion planning interface.

---

### ⚠️ Note for Contributors
* **Regenerating with Setup Assistant:** If you use the MoveIt 2 Setup Assistant to update this package, preserve any custom modifications made to custom launch scripts or `ros2_control` execution parameters.
* **SRDF Sync:** Always update joint names and link frames in the `.srdf` file if structural changes are made to the base URDF/Xacro.
* **Test Motion Planning:** Test path planning and goal execution in RViz before pushing:
  ```bash
  ros2 launch arm_moveit_config moveit.launch.py