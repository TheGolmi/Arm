# models/: arms and objects for the 3-D simulator

Files here are only used by the simulator (`python -m armsim`). The robot
program on the Pi never reads them.

```
models/
├── example_arm/            An example CAD-exported arm (URDF + STL meshes)
│   ├── urdf/example_arm.urdf
│   └── meshes/*.stl        drawn in millimetres, like most CAD exports
├── objects/
│   └── bottle.stl          a 0.5 l bottle (millimetres, origin at its base)
└── README.md
```

## Your arm

Export your arm's URDF from CAD (or write it) and put it here, keeping the
exporter's layout:

```
models/my_arm/
├── urdf/my_arm.urdf
└── meshes/...
```

Then copy `config/sim_world_urdf_example.yaml`, point `arm: model:` at your
URDF, map its joints to your servos, and run
`python -m armsim --config <your config> --check`.
[docs/SIMULATION.md, "Using your own arm"](../docs/SIMULATION.md#using-your-own-arm-urdf)
goes through it step by step.

`example_arm` is the simulator's built-in arm drawn the way CAD exporters
write URDFs (joint zeros in the modelled pose, ROS axes, `package://` mesh
paths, a fixed `camera_link`, a gripper joint with no servo), so it's a good
one to compare yours with.

## Objects

Put meshes (`.stl` or `.obj`) for `objects:` in `config/sim_world.yaml` in
`objects/`. Keep them closed (watertight) and under a few thousand triangles,
and set `scale: 0.001` if they're in millimetres.
[docs/SIMULATION.md, "Adding objects"](../docs/SIMULATION.md#adding-objects)
has the details.
