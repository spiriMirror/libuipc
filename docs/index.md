# libuipc




A Cross-Platform Modern C++20 **Lib**rary of **U**nified **I**ncremental **P**otential **C**ontact.

Both **<font color=red>C++</font>** and **<font color=red>Python</font>** APIs are provided!

![](./media/teaser.png)

## Introduction

**Libuipc** is a library that offers a unified **GPU** incremental potential contact framework for
simulating the dynamics of rigid bodies, soft bodies, cloth, and threads, and their couplings. It
ensures accurate, **penetration-free frictional contact** and is naturally **differentiable**. Libuipc
aims to provide robust and efficient **forward** and **backward** simulations, making it easy for users
to integrate with machine learning frameworks, inverse dynamics, robotics, and more.

We are **actively** developing Libuipc and will continue to add more features and improve its performance. We welcome any feedback and contributions from the community!

## Why Libuipc

- **Easy & Powerful**: Libuipc offers an intuitive and unified approach to creating and accessing
  vivid simulation scenes, supporting a variety of objects and constraints that can be easily added.
- **Fast & Robust**: Libuipc is designed to run fully in parallel on the GPU, achieving high performance
  and enabling large-scale simulations. It features a robust and accurate frictional contact model
  that effectively handles complex frictional scenarios without penetration.
- **High Flexibility**: Libuipc provides APIs in both Python and C++ and supports both Linux and
  Windows systems.
- **Differentiable simulation** lets you fit rest shapes, material properties, friction coefficients,
  initial states, and joint controls to observations across a trajectory. The CUDA backend computes
  gradients through supported contact and joints in coupled FEM and affine-body scenes. Get started with
  the [PyTorch tutorial](tutorial/differentiable_simulation.md) or the
  [native C++ and NumPy guide](tutorial/differentiable_native.md).

<table>
  <tr>
    <td>
      <img src="./tutorial/media/concepts_code.svg" width="400" alt="Libuipc Concepts Code">
    </td>
    <td>
      <img src="./tutorial/media/concepts.drawio.svg" width="450" alt="Libuipc Concepts Diagram">
    </td>
  </tr>
</table>

## Key Features

- The **coupled rigid and deformable solver** advances affine bodies (ABD), volumetric FEM, cloth, and
  rods in one implicit solve. Material models include elasticity, directional cloth stretch and
  shear, and shell and rod bending.
- **Differentiable simulation** computes gradients on the GPU through coupled FEM and affine-body
  trajectories with standard IPC contact, friction, and joints. See the
  [supported models and parameters](specification/differentiable_parameters.md) and
  [backward examples](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/backward).
- **Frictional contact** uses continuous collision detection to maintain separation from valid initial
  configurations. Choose standard IPC or augmented Lagrangian IPC (AL-IPC) for forward simulation and
  set friction and stiffness per contact group pair.
- **Articulated scenes** support fixed, spherical, revolute, and prismatic joints and scripted motion.
  Revolute and prismatic joints support limits and drives.
- **GPU collision detection and solving** use stackless BVHs, GPU PCG, CUDA Graphs, and the StiffGIPC
  multilevel additive Schwarz (MAS) preconditioner.
- **C++20 and Python scene APIs** support mesh and URDF import, scene setup, animation, and simulation
  output. Explore the
  [forward examples](https://github.com/spiriMirror/libuipc-samples/tree/main/examples/forward).
- **Blender integration** lets you set up and bake coupled scenes, then play the results using Blender's
  mesh cache. See the [Blender extension guide](build_install/blender.md).

## Document Guidance

- [Build & Install](./build_install/index.md): Instructions to build and install Libuipc on different platforms.
- [Tutorial](./tutorial/index.md): Learn the basic concepts and how to use Libuipc step by step.
- [Specification](./specification/index.md): Detailed definition and explanation of the design and behaviour of Libuipc.

## Citations { #citation }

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

@misc{diffgipc2026,
      title = {DiffGIPC: Differentiable Mixed-Coordinate Contact Mechanics on GPU},
      author = {Kemeng Huang and Bowen Ren and Xinyu Lu and Minchen Li and Taku Komura},
      year = {2026},
      eprint = {2610.19091},
      archivePrefix = {arXiv},
      primaryClass = {cs.GR},
      url = {https://arxiv.org/abs/2610.19091}
}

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
