# 🎛️ ROS 2 Control Package (`ros2`)

This folder contains the `ros2_control` hardware interface setups, controller manager parameters, and trajectory controller configurations for low-level arm execution.

### 📌 Contents
* **Controller Configs (`.yaml`):** Parameter definitions for `ros2_control`, including Joint Trajectory Controllers (`joint_trajectory_controller`) and the Joint State Broadcaster (`joint_state_broadcaster`).
* **Hardware Interface Definitions:** Configuration files linking hardware plugins (simulated Gazebo interfaces or real micro-ROS/hardware drivers) to ROS 2 control interfaces.
* **Launch Scripts:** Scripts to start the Controller Manager and spawn/activate required controllers during bringup.

---

## System Architecture & Nodes

Using separate nodes with explicit ROS 2 topics and services lets you debug the webcam, gesture recognition, OCR, and MoveIt motion independently without restarting Gazebo every time you tweak an OpenCV threshold.

| Package | Node / Executable | Role & Pipeline | Subscribes / Publishes / Clients |
| :--- | :--- | :--- | :--- |
| **`usb_cam`** *(apt package)* | `usb_cam_node_exe` | Captures frames from the laptop/USB webcam and publishes standard ROS 2 image messages. | **Pub:** `/image_raw` (`sensor_msgs/Image`) |
| **`arm_vision`** | `hand_control_node` | Uses **MediaPipe Hands** to track hand landmarks. Maps fist/pointing gestures to X/Y jog commands, and an open palm / thumbs-up hold (2 seconds) to lock in the paper starting origin. | **Sub:** `/image_raw`, `/system_state`<br>**Pub:** `/jog_cmd` (`geometry_msgs/Twist`), `/origin_locked` (`std_msgs/Bool`) |
| **`arm_vision`** | `letter_ocr_node` | Active once origin is locked. Applies OpenCV thresholding and `findContours()` to isolate the shown card contour, warps/crops the ROI, and runs **EasyOCR** or **Tesseract** (`pytesseract`) to classify the letter (`A–Z`). | **Sub:** `/image_raw`, `/system_state`<br>**Pub:** `/detected_letter` (`std_msgs/String`) |
| **`arm_drawing`** | `task_coordinator_node` | Finite State Machine (FSM) managing the workflow: `1. HAND_JOG` $\rightarrow$ `2. SCAN_LETTER` $\rightarrow$ `3. DRAWING` $\rightarrow$ `4. DONE`. Saves the current `tcp_link` TF pose as $(x_0, y_0, z_{\text{draw}})$ when `/origin_locked` fires. | **Sub:** `/origin_locked`, `/detected_letter`<br>**Pub:** `/system_state` (`std_msgs/String`), `/draw_command` (`geometry_msgs/PoseStamped` + letter) |
| **`arm_drawing`** | `trajectory_drawer_node` | Executes incremental jogs during `HAND_JOG`, then looks up clean stroke waypoints for the recognized letter relative to $(x_0, y_0, z_{\text{draw}})$ and calls MoveIt's Cartesian planner and trajectory executor. | **Sub:** `/jog_cmd`, `/draw_command`<br>**Clients:** `/compute_cartesian_path`, `/execute_trajectory` |

---

### ⚠️ Note for Contributors
* **Joint Name Alignment:** Ensure joint names in the `.yaml` controller configs match the exact joint names defined in `arm_description`.
* **Hardware vs. Simulation:** Keep hardware interface tags cleanly separated for Gazebo simulation plugins vs. physical board interfaces.
* **Controller State Checks:** Always verify that controllers load and activate cleanly without dropping communication loops:
  ```bash
  ros2 control list_controllers