# 📊 MATLAB & Simulink (`matlab_simulink`)

This folder contains the dynamic simulation models, control system designs, and support scripts for MATLAB and Simscape Multibody.

### 📌 Contents
* **Simscape Multibody Models (`.slx`):** 3D mechanical models imported from CAD for analyzing joint dynamics, torques, and physical responses.
* **Simulink Controllers (`.slx`):** Closed-loop control architectures (PID, trajectory generation, feedforward/inverse dynamics) for arm motion.
* **MATLAB Scripts (`.m`):** Helper scripts for populating workspace parameters, validating kinematics, and plotting simulation metrics.

---

### ⚠️ Note for Contributors
* **Run Setup Scripts First:** Always execute initialization scripts (e.g., `init_params.m`) before launching Simulink models to populate required workspace parameters.
* **Avoid Hardcoding:** Keep physical parameters, gear ratios, and controller gains inside `.m` parameter files rather than hardcoding values into Simulink blocks.
* **Version Consistency:** Mention any required MATLAB toolboxes (e.g., Simscape Multibody, Control System Toolbox) in your pull requests if new dependencies are added.