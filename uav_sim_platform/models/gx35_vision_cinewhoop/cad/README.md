# GX35 CAD Workflow

This folder is for FreeCAD/SolidWorks-style source CAD exports.

After installing FreeCAD, generate the parametric CAD model:

```bash
FreeCADCmd uav_sim_platform/models/gx35_vision_cinewhoop/tools/generate_freecad_cad.py
```

Expected outputs:

```text
gx35_vision_cinewhoop.FCStd   # editable FreeCAD source
gx35_vision_cinewhoop.step    # CAD exchange file, usable in SolidWorks/Fusion
gx35_vision_cinewhoop.stl     # simulation/print mesh
gx35_vision_cinewhoop.obj     # mesh for Blender material work
```

Recommended polish path:

```text
FreeCAD STEP/OBJ
-> Blender: bevel cleanup, UV, carbon/plastic/metal materials
-> export Collada .dae
-> Gazebo visual mesh
```
