# CLAUDE.md

Guidance for working in this repository.

## What it is

CRESSim-MPM (IROS 2025): a CUDA library for the material point method (MPM), made for surgical soft bodies
(cutting with slicer geometries, suturing with arc and line geometries). Three solvers, each for GPU and CPU:
standard MPM, MLS-MPM and position-based MPM (PB-MPM). No ROS, no network, no training.

## Build (upstream way)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DENABLE_EXAMPLES=ON -DENABLE_TESTS=ON -DCMAKE_CUDA_ARCHITECTURES=86
cmake --build build -j2      # binaries in build/bin
```

Needs the CUDA toolkit (12 or 13), CMake >= 3.18; Eigen and glfw only for examples and tests. The default list of
CUDA architectures has 14 entries and is slow to build.

## Architecture

- `include/engine`, `src/engine`: object model like PhysX. `SimulationFactory` creates `Scene`, `Geometry`, `Shape`
  (rigid body) and `ParticleObject`; `Scene::advance(dt)` runs in a worker thread, `fetchResults()` waits for it.
- `src/solver/*_algorithm.h`: the maths of each solver, inline for CPU and GPU; `gpu_*.cu` and `cpu_*.cpp` wrap it.
- `src/solver/mpm_rigid_contact.h`: contact of grid nodes and particles with shapes, two-way impulse.
- `src/solver/constitutive_models.h`: material laws and the PB-MPM constraint.
- `include/geometry_utils/sdf.h`: distance fields of all geometries.
- `c_api`: C interface; `tools/visualizer.cpp`: small OpenGL viewer of tests and examples.

Conventions: `Shape::getShapeForce()` is the momentum given to an `eDynamic` shape during the last `advance()`
(an impulse in N s; divide by dt for a force). The rigid body itself must be integrated outside. `ShapeDesc::drag`
multiplies the remaining tangential velocity: 1 means no drag. `eQuadSlicer` lies in the local x-z plane; `eArc` is
a unit circle in the x-z plane. A shape needs `setKinematicTarget` before each `advance()`, else its velocity is zero.

## Docker (added by the replication)

```bash
docker build -t osrr/yafei-ou__cressim-mpm:demo .
docker run --rm --gpus all osrr/yafei-ou__cressim-mpm:demo                   # Fig. 3 and checks
docker run --rm --gpus all osrr/yafei-ou__cressim-mpm:demo run_upstream.sh   # the authors' tests and examples
```

- `docker/fig3_bench.cpp`, `docker/evaluate_fig3.py`: Fig. 3 of the paper with v1.0.1 and with this checkout.
- `docker/checks.cpp`: headless checks (free fall, momentum, contact, coupling, cutting, needle and thread, stiffness).
- `docker/run_upstream.sh`: upstream programs on a virtual display, pictures in `OUT_DIR`.
- `docker/patches/`: four corrections found by the checks, one file each; applied only to the comparison program
  `checks_fixed`, never to the code of the demo.
