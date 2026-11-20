# 📂 CAD & Model Exports (`cad`)

This folder contains the source **SOLIDWORKS files** (`.SLDASM` / `.SLDPRT`) along with the exported **URDF** exporter settings.

### ⚠️ Note for Contributors
- **SOLIDWORKS Files:** Keep all parts and assemblies together in this folder to preserve file references.
- **Regenerating Exports:** If you modify geometry or joint frames in SOLIDWORKS, re-export using the SOLIDWORKS URDF Exporter plugin and overwrite the existing `.urdf` and `.stl` files here.
- **Units:** Always export in **Meters** and **Kilograms** to maintain correct scale in ROS 2 / Gazebo.