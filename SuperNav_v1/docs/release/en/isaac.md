# Isaac Sim Gaussian scene driver

[简体中文](../zh/isaac.md)

The built-in `supernav.backends.isaac.scene_runtime` implements the real Isaac
Sim 6 bridge driver for static Gaussian USD scenes with triangulated collision
geometry and authored NavMesh volumes. It uses a NavMesh-constrained kinematic
body, not a Go2 articulation or locomotion policy. Source USD assets are not
modified: cameras and navigation-volume changes use the USD session layer.

The default local experiment is `configs/experiments/isaac-three.json`, pointing
to `/home/ubuntu/scene/three/three.usd` and the installed Isaac Python. The
`three` Include volume is expanded to cover the main scene; existing Exclude
volumes remain active. The initial position is snapped to the baked NavMesh.

Run from `SuperNav_v1` to test real RGB, collision-mesh depth, native path
queries, the shared visual-point executor, turning, metrics and closure:

```bash
PYTHONPATH=src /home/ubuntu/miniconda3/envs/isaacsim6/bin/python scripts/smoke_isaac_three.py
```

Results and images are under `data/runs/isaac-three-smoke/`. No model is called.
To run the agent after configuring its access:

```bash
PYTHONPATH=src /home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav run-one \
  --config configs/experiments/isaac-three.json --arm default --slug three-explore \
  --instruction 'Observe the scene, navigate once to visible walkable ground, then close the session.'
```

Append `--dry-run` to prepare inputs without starting Isaac or calling a model.
The experiment uses a 600-second scene-initialization HTTP timeout and a
660-second MCP tool timeout to allow cold Kit startup and shader compilation.

Protocol coordinates use Y-up meters: Isaac `(x,y,z)` maps to `(x,z,-y)`.
Rotations use xyzw in that protocol frame; yaw is degrees, zero facing Isaac
+Y and positive toward the right. The local start `[-49,-1.3,-20]` corresponds
to Isaac `[-49,20,-1.3]`. Driver-level `spawn.isaac_position` accepts native
coordinates. Other scenes require an explicit start and a matching NavMesh.

RGB is rendered from four cameras. Aligned metric depth is computed by CUDA
ray queries against the collision mesh, measured along the camera forward
axis. Full NumPy depth and camera bases remain inside the bridge image registry;
public responses contain image paths, directions, dimensions and references.
The shared unprojection currently derives centered square-pixel intrinsics
from `hfov`, width and height. Sensor configuration can be nested in `sensor`,
matching the existing SuperNav initialization tool.

Supported operations cover the default point-navigation experiment, primitive
turning/movement, pose reset, ray/path/NavMesh queries and session metrics.
Semantic ground-truth graphs, topdown-grid export, video export, independent
benchmark scoring and dynamic-obstacle avoidance are not implemented. Unsupported
operations fail explicitly. A custom driver can still be selected through
`SUPERNAV_ISAAC_RUNTIME_MODULE` with `create_runtime(config)` returning an object
that implements `open_scene`, `handle` and `close_scene`.
