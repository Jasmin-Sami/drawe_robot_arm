# ⚡ Arduino Embedded Firmware (`arduino`)

This folder contains the low-level microcontroller firmware, motor control sketches, and communication protocols for driving physical actuators and reading sensor feedback.

### 📌 Contents
* **Firmware Sketches (`.ino` / `.cpp`):** C++ source files driving joint actuators (servos/steppers), motor drivers, and encoder/sensor feedback loops.
* **Communication Interface:** Serial or micro-ROS transport handlers for receiving target joint commands from ROS 2 and publishing real-time joint positions.
* **Pinouts & Configs (`.h`):** Header files defining microcontroller pin mappings, Baud rates, PWM frequencies, and hardware safety limits.

---

### ⚠️ Note for Contributors
* **Hardware Safety Limits:** Always enforce hard angle/position limits directly inside the low-level firmware to prevent physical arm collisions or motor overload.
* **Baud Rate Sync:** Ensure the communication Baud rate or micro-ROS transport configuration matches your ROS 2 serial node settings.
* **Verify Without Power:** Test compiled sketches and verify PWM/step signal outputs via serial monitor or oscilloscope before applying full power to the arm's motor supply.