# 🤖 Robot Description Package (`arm_description`)

This package contains the processed ROS 2 description assets, parameterised Xacro files, mesh models, and RViz preview launch configurations.

### 📌 Contents
* **Xacro & URDF Files:** Parameterized robot description files defining link inertias, joint limits, frames, and `ros2_control` hardware tags.
* **Mesh Files (`.stl` / `.dae`):** Visual and simplified collision geometries used for rendering and physics collision checking.
* **Launch Files:** Scripts (e.g., `display.launch.py`) to launch RViz 2 and the Joint State Publisher GUI for quick visual checks.

---

### ⚠️ Note for Contributors
* **Edit Xacro, Not Raw URDF:** Make all structural and property changes inside the `.xacro` files to keep the model modular.
* **Package URIs:** Ensure all mesh references use relative ROS package paths (`package://arm_description/meshes/...`).
* **Visual Check:** Always test updates in RViz before pushing changes:
  ```bash
  ros2 launch arm_description display.launch.py