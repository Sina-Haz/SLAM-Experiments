# 3D Motion / Rigid Transformations

Chapter on representing and manipulating 3D motion with Eigen (`Matrix`, `Quaternion`,
`Isometry3d`, …) plus a Pangolin trajectory visualization. This is the math foundation used
by the visual odometry front-end in later chapters.

## What's here

- `eigenBasics.cpp` — Eigen intro: matrices/vectors, element access, matrix-vector product
  (with the "never mix float/double without `.cast<>()`" gotcha), eigen decomposition, and
  benchmarking three ways to solve `A x = b` (direct inverse, QR, Cholesky).
- `useGeometry.cpp` — shows the rotation representations from the notes (rotation vector,
  rotation matrix, Euler angles, quaternion) are interchangeable; applies a 45° rotation
  about Z to `(1,0,0)`, then composes a rotation + translation into an `Eigen::Isometry3d`.
- `coordinateTransforms.cpp` — transform a point from robot-1 coords to robot-2 coords given
  both robots' poses in the world frame (via `T1w⁻¹` then `T2w`).
- `trajVisualization.cpp` — reads a trajectory file (`examples/trajectory.txt`, format:
  `time x y z qx qy qz qw`), reconstructs each pose as an `Isometry3d`, and draws the path
  in a Pangolin viewer. Note: file uses the Eigen SIMD-aligned allocator for the pose vector.
- `examples/trajectory.txt` — example TUM-format trajectory data read by the visualization.

## Notes / observations

- **Eigen version pinning:** `trajVisualization` hard-pins `/opt/local/include` (MacPorts
  Eigen v4) because Pangolin was built against it. Otherwise `/usr/local` Homebrew Eigen v5
  is picked up as well and you get two Eigen versions in one TU → redefinitions.
- The traj program also sets `BUILD_RPATH /usr/local/lib` so dyld can find Pangolin at runtime.

## How to run

```bash
cmake -S . -B build
cmake --build build -j

./build/basics               # eigen matrix ops + solve timing
./build/geometry             # rotation representations + isometry transform
./build/coordTransf         # point transform robot1 -> robot2 coords
# Visualization must run from the 3d-motion dir so it can find examples/trajectory.txt
./build/trajVisualization
```

Requires `Eigen3` and `Pangolin` (installed via MacPorts here).