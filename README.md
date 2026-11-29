# libuipc

[![PyPI version](https://img.shields.io/pypi/v/pyuipc?color=blue)](https://pypi.org/project/pyuipc/)
[![Downloads](https://static.pepy.tech/badge/pyuipc/month)](https://pepy.tech/projects/pyuipc)
[![Documentation](https://img.shields.io/badge/docs-spirimirror.github.io%2Flibuipc--doc-green)](https://spirimirror.github.io/libuipc-doc/)
[![Issues](https://img.shields.io/github/issues/spiriMirror/libuipc)](https://github.com/spiriMirror/libuipc/issues)
[![License](https://img.shields.io/badge/license-Apache%202.0-red)](LICENSE)

A Cross-Platform Modern C++20 **Lib**rary of **U**nified **I**ncremental **P**otential **C**ontact — both C++ and Python APIs.

Website ➡️ [spirimirror.github.io/libuipc-web](https://spirimirror.github.io/libuipc-web/) ・ Samples ➡️ [github.com/spiriMirror/libuipc-samples](https://github.com/spiriMirror/libuipc-samples/)

![teaser](docs/media/teaser.png)

**Libuipc** is a library that offers a unified **GPU** incremental potential contact framework for simulating the dynamics of **rigid bodies, soft bodies, cloth, threads and fluids, and their strong couplings**. It ensures accurate, **penetration-free frictional contact** and is naturally **differentiable**. Libuipc aims to provide robust and efficient **forward** and **backward** simulations, making it easy for users to integrate with machine learning frameworks, inverse dynamics, robotics, and more.


We are **actively** developing Libuipc. Feedback and contributions are welcome!

## Table of Contents

- [libuipc](#libuipc)
  - [Table of Contents](#table-of-contents)
  - [What is libuipc?](#what-is-libuipc)
    - [Why libuipc](#why-libuipc)
  - [News](#news)
  - [Catalogue](#catalogue)
    - [Stiff-GIPC Benchmark Suite (46–51)](#stiff-gipc-benchmark-suite-4651)
    - [Robotics](#robotics)
    - [FEM \& Cloth](#fem--cloth)
    - [Rigid Bodies, Joints \& Coupling](#rigid-bodies-joints--coupling)
  - [Installation](#installation)
    - [Python (PyPI)](#python-pypi)
    - [From Source](#from-source)
  - [Quick Start (Python)](#quick-start-python)
  - [Contributing \& Support](#contributing--support)
  - [License \& Acknowledgments](#license--acknowledgments)
  - [Citation](#citation)

## What is libuipc?

libuipc is organized in three layers: a friendly scene API on top, a reusable simulation core in the middle, and a fully-parallel CUDA backend underneath.

- **Simulation Interface** — Python and C++ APIs for building scenes: geometry IO (OBJ/MSH/URDF/glTF), constitutions (SNK elasticity, Baraff-Witkin cloth, shell bending, ABD affine bodies, joint systems), contact tabulars, animation scripting, and a Polyscope-based GUI.
- **Simulation Core** — scene/world/engine abstractions with the incremental-potential Newton solver: implicit time integration, line search with continuous collision detection, frictional contact with scene-adaptive tolerances, and a scene-adaptive kappa corridor.
- **CUDA Backend** — GPU PCG linear solver with [StiffGIPC MAS (Multi-Level Additive Schwarz) preconditioner](https://dl.acm.org/doi/10.1145/3735126), stackless-BVH collision detection, and per-constitution GPU kernels. By default, a conditional CUDA Graph controls the PCG loop on the GPU, with block replay as the fallback on runtimes without conditional nodes.

### Why libuipc

- **Easy & Powerful**: Libuipc provides an intuitive and unified way to create and access vivid simulation scenes. It supports a variety of object types, including threads, cloth, shells, soft bodies, rigid bodies and fluids (coming soon), and constraints can be added with ease.
- **Fast & Robust**: Libuipc is designed to run fully in parallel on the GPU, achieving high performance and enabling large-scale simulations. It features a robust and accurate frictional contact model that effectively handles complex frictional scenarios without penetration.
- **High Flexibility**: Libuipc provides APIs in both Python and C++ and supports both Linux and Windows systems.
- **Differentiable simulation**: This source tree computes first-order gradients through coupled FEM and affine-body simulations on CUDA. Optimize rest shapes, material parameters, initial states or joint controls using [PyTorch](docs/tutorial/differentiable_simulation.md) or the [native C++ and NumPy interfaces](docs/tutorial/differentiable_native.md).

## News

![2026-11-29: Libuipc v1.0 is done！ Libuipc simulates rigid and deformable bodies, including cloth and rods, in one GPU solver with frictional contact and articulated joints. Its differentiable CUDA backend supports optimization of rest shapes, material properties, friction coefficients, initial states, and joint controls through PyTorch, NumPy, or native C++.](docs/media/readme-v1-news.svg)

**2026-11-24**: Many thanks to [NVIDIA](https://www.nvidia.cn/) for contributing the CUDA optimizations in PRs #512–#517. Their work substantially improved libuipc’s end-to-end simulation performance.

**2026-8-24**: We preliminarily optimized the CUDA backend, improving the framework's simulation performance across the board — and **Libuipc v1.0 will be ready soon**!

**2026-3-29**: Thanks [Genesis AI](https://genesis-embodied-ai.github.io/) for contributing [AL-IPC](https://simulation-intelligence.github.io/barrier-free/) (Augmented Lagrangian IPC) integration, a Minimal Coordinate Articulated Joint System (ExternalArticulationConstraint) for affine bodies, and the CIBuildWheel cross-platform PyPI packaging pipeline.

**2026-2-13**: [Cursor](https://www.cursor.com/) AI-assisted development support — see `.cursor/` for built-in commands and rules.

**2026-2-7**: `pip install pyuipc` on PyPI (Win/Linux, Python 3.10–3.13, CUDA 12.8).

**2025-11-01**: The prototype implementation of Libuipc was open-sourced ([Stiff-GIPC](https://github.com/KemengHuang/Stiff-GIPC)) as our performance benchmark reference.

**2025-5-23**: [StiffGIPC](https://dl.acm.org/doi/10.1145/3735126) presented at SIGGRAPH 2025.

**2024-11-25**: Libuipc v0.9.0 (Alpha) published — feedback welcome via [Issues](https://github.com/spiriMirror/libuipc/issues) and [PRs](https://github.com/spiriMirror/libuipc/pulls)!

## Catalogue

See the [forward simulation examples](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward)
and [differentiable optimization examples](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/backward).
Selected forward scenes support headless benchmarking.

### Stiff-GIPC Benchmark Suite (46–51)

The portable small/standard/stress workloads and same-environment comparison
protocol are documented in [Testing and Benchmarks](https://spirimirror.github.io/libuipc-doc/development/testing_and_benchmarks/).

- [46: set_case2](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/46_stiff_gipc_benchmark)
- [47: set_case7](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/47_mas_bunny)
- [48: set_case1](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/48_abd_fem_cube_stack)
- [49: set_case4](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/49_pinned_cloth)
- [50: set_case5](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/50_twisting_bar)
- [51: set_case6](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/51_cube_wall_cloth)

### Robotics

- [45: robot hand (URDF links + soft constraints + ABD cube)](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/45_robot_hand)
- [52: four-finger robot hand grasps and places a free ABD apple](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/52_robot_hand_grasp_apple)

### FEM & Cloth

- [3: periodically pressed tetrahedron](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/3_periodically_pressed_tetrahedron)
- [11: bunny + cloth](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/11_bunny_cloth)
- [23: Kirchhoff rod bending](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/23_kirchoff_rod_bending)
- [24: sewing pattern](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/24_sewing_pattern)
- [34: cloth stack](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/34_cloth_stack)
- [36: vertex stitch family](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/36_vertex_stitch_family)

### Rigid Bodies, Joints & Coupling

- [2: walking cube](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/2_walking_cube)
- [6: wrecking balls](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/6_wrecking_balls)
- [10: ramp sliding](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/10_ramp_sliding)
- [12: soft transform constraint](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/12_soft_transform_constraint)
- [17: revolute joint](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/17_affine_body_revolute_joint)
- [18: pendulum joint](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward/18_pendulum_joint)


## Installation

### Python (PyPI)

```bash
pip install pyuipc
```

The release pipeline builds **Windows / Linux, Python 3.10–3.14** wheels with
CUDA 12.8. Wheels built from the current source carry the CUDA runtime code they
use and require a compatible NVIDIA driver, not a locally installed CUDA
Toolkit. For GPUs served by a packaged SASS image, the driver floor is
525.60.13 on Linux and 528.33 on Windows; newer CUDA 13 drivers remain backward
compatible under NVIDIA's
[CUDA compatibility model](https://docs.nvidia.com/deploy/cuda-compatibility/minor-version-compatibility.html).
Those are the CUDA 12.x minor-compatibility floors when the GPU selects a
packaged SASS image. A GPU that must JIT the packaged CUDA 12.8 PTX requires at
least driver 570.124.06 on Linux or 572.61 on Windows.

New wheels contain native code for compute capabilities 7.5, 8.0, 8.6, 8.9,
and 12.0, plus compute-8.9 PTX for forward JIT on other newer GPUs. The doctor
distinguishes a selected native SASS image from the PTX path and applies the
matching driver floor. Diagnose an installation before running a scene:

```bash
python -m uipc doctor
python -m uipc doctor --probe-cuda
```

### From Source

**Prerequisites**: CMake ≥ 3.26, Python ≥ 3.11, CUDA ≥ 12.4, and [vcpkg](https://github.com/microsoft/vcpkg) (XMake ≥ 3.0.5 if you prefer that build path).

```bash
# 1) vcpkg (once): clone + bootstrap, then point CMake at the toolchain
git clone https://github.com/microsoft/vcpkg.git
cd vcpkg && ./bootstrap-vcpkg.bat   # Linux: ./bootstrap-vcpkg.sh
# set CMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake

# 2) clone (samples come along as a submodule)
git clone https://github.com/spiriMirror/libuipc.git --recurse-submodules
cd libuipc && mkdir build && cd build

# 3) configure + build (NVCC is slow — use all cores)
cmake -S .. -DUIPC_BUILD_PYBIND=1
cmake --build . --config Release -j8   # Linux: add -DCMAKE_BUILD_TYPE=Release
```

With `UIPC_BUILD_PYBIND=ON`, the Python binding is built **and installed** into the active Python environment. If the install step fails, finish it manually with `cd build/python && pip install .`; to target a specific venv, pass `-DUIPC_PYTHON_EXECUTABLE_PATH=<python.exe>`.

On Linux, a conda environment is recommended: `conda env create -f conda/env.yaml && conda activate uipc_env`, then `conda env config vars set CMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake` before the build commands above.

**XMake alternative**: `xmake f -c && xmake build -j8` (Python binding: `xmake f --pybind=true --python_system=true --python_version=3.11.x -c`).

**Check the install**: `cd python && python uipc_info.py`.

Full guide (incl. Docker and CUDA/driver compatibility notes): [Build & Install](https://spirimirror.github.io/libuipc-doc/build_install/). For the samples' uv-based workflow, see the [libuipc-samples README](https://github.com/spiriMirror/libuipc-samples#readme).

## Quick Start (Python)

For gradient-based design or control with a build of this checkout, see
the [installation and gradient check](docs/build_install/differentiable.md),
the [PyTorch example](docs/tutorial/differentiable_simulation.md), and the
[list of supported physical parameters](docs/specification/differentiable_parameters.md).
Ordinary forward simulation does not require PyTorch or trajectory recording.

```python
from uipc.core import Engine, World, Scene
from uipc.geometry import SimplicialComplexIO, ground, label_surface, label_triangle_orient, flip_inward_triangles
from uipc.constitution import StableNeoHookean, ElasticModuli

engine = Engine("cuda", "output")
world  = World(engine)
scene  = Scene(Scene.default_config())
scene.contact_tabular().default_model(0.2, 1e8)

mesh = SimplicialComplexIO().read("bunny.msh")
label_surface(mesh)
label_triangle_orient(mesh)
mesh = flip_inward_triangles(mesh)
StableNeoHookean().apply_to(mesh, ElasticModuli.youngs_poisson(1e6, 0.49), mass_density=1e3)

scene.objects().create("bunny").geometries().create(mesh)
scene.objects().create("ground").geometries().create(ground(-1.0))

world.init(scene)
for _ in range(100):
    world.advance()
    world.retrieve()
```

Optional: enable the MAS preconditioner for stiff FEM scenes with one config line — `config["linear_system"]["fem_preconditioner"] = "mas"`.

Inspect the validated configuration contract (defaults, units, ranges,
selectors, lifecycle, and backend consumers) with `python -m uipc
config-schema`, or read the [Scene Configuration
Reference](https://spirimirror.github.io/libuipc-doc/specification/scene_config/).

## Contributing & Support

- **Bugs & features**: file an [Issue](https://github.com/spiriMirror/libuipc/issues); questions and ideas go to [Discussions](https://github.com/spiriMirror/libuipc/discussions).
- **Pull requests** are welcome — CI runs the full simulation suite, please keep it green.
- **For maintainers**: `.cursor/` holds AI-assisted build/test/commit/PR commands and style rules; `agent_docs/` documents the architecture.

## License & Acknowledgments

libuipc is released under the **Apache License 2.0** (see [LICENSE](LICENSE)).

This project is led by [Kemeng Huang](https://kemenghuang.github.io/) and Professor [Taku Komura](https://www.cs.hku.hk/~taku) (The University of Hong Kong), in collaboration with Professor [Minchen Li](https://www.cs.cmu.edu/~minchenl/) (Carnegie Mellon University), with comprehensive support from TransGP. It builds upon the GPU IPC project, originally developed and continuously optimized by Kemeng Huang. We also thank the many open-source contributors, with special thanks to Xinyu Lu, who initially worked with us at TransGP and helped a lot in this project.

## Citation

If you use **Libuipc** in your project, please cite our works:

```bibtex
@article{stiffgipc2025,
      author = {Huang, Kemeng and Lu, Xinyu and Lin, Huancheng and Komura, Taku and Li, Minchen},
      title = {StiffGIPC: Advancing GPU IPC for Stiff Affine-Deformable Simulation},
      year = {2025},
      publisher = {Association for Computing Machinery},
      volume = {44},
      number = {3},
      issn = {0730-0301},
      doi = {10.1145/3735126},
      journal = {ACM Trans. Graph.},
      month = may,
      articleno = {31},
      numpages = {20}
}
```

```bibtex
@misc{diffgipc2026,
      title = {DiffGIPC: Differentiable Mixed-Coordinate Contact Mechanics on GPU},
      author = {Kemeng Huang and Bowen Ren and Xinyu Lu and Minchen Li and Taku Komura},
      year = {2026},
      eprint = {2610.19091},
      archivePrefix = {arXiv},
      primaryClass = {cs.GR},
      url = {https://arxiv.org/abs/2610.19091}
}
```

```bibtex
@article{gipc2024,
      author = {Huang, Kemeng and Chitalu, Floyd M. and Lin, Huancheng and Komura, Taku},
      title = {GIPC: Fast and Stable Gauss-Newton Optimization of IPC Barrier Energy},
      year = {2024},
      publisher = {Association for Computing Machinery},
      volume = {43},
      number = {2},
      issn = {0730-0301},
      doi = {10.1145/3643028},
      journal = {ACM Trans. Graph.},
      month = {mar},
      articleno = {23},
      numpages = {18}
}
```
