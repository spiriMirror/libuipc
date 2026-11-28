# agent_docs — Project Tour for AI Agents

This directory is a structured summary of the libuipc codebase, allowing newly onboarded AI agents (or new developers) to quickly build an accurate understanding of the project **without reading all the source code**. All content is compiled from actually reading the source code and `docs/`, with key file paths annotated.

> Suggested usage: read this README and `01-project-overview.md` first to build a global picture, then consult the corresponding topic document as your task requires. If a summary conflicts with the source code, **the source code prevails**.

## Document Index

For the optional differentiable pipeline in this branch, start with the
[incremental port gates](diff-port-incremental.md), then the
[input/derivative contracts](../docs/specification/differentiable_parameters.md).

| File | Content |
|---|---|
| **`rule.md`** | **Owner-mandated working agreements — read first, they override habit** (branch/commit policy, minimal diffs, doc sync, English-only artifacts, CMake+XMake parity, raw kernels, no muda/ccache/geigen) |
| `01-project-overview.md` | Project positioning, top-level directories, three core concepts, typical simulation workflow |
| `02-core-architecture.md` | Three-layer architecture, Engine/World/Scene lifecycle, RMR pattern, backend plugin ABI |
| `03-geometry-and-io.md` | SimplicialComplex, attribute system, geometry algorithms, IO classes |
| `04-constitutions.md` | Full list of constitution models (UID, parameters, physical meaning), Constraints and joints |
| `05-cuda-backend.md` | CUDA backend subsystems, advance pipeline, cuda_tool (raw-CUDA utilities) and kernel naming, performance analysis |
| `06-python-api-and-packaging.md` | pybind structure, Python package layout, wheel packaging pipeline |
| `07-build-test-workflow.md` | CMake/XMake builds, test system, CI drift incidents and the pin/overlay pattern, development conventions (summary of .cursor rules) |
| `08-pitfalls-and-debugging.md` | **Collected hard-won pitfalls**: build/CI traps, suite pollution, perf-measurement pitfalls, Python/runtime API traps, contact/constraint semantics gotchas, cuda_tool contracts |
| `09-known-issues-and-roadmap.md` | **Open issues and plans**: community benchmark workflow, historical optimization ledger, deferred CFL floor, dependency pins, external PR review, and samples state |
| `10-code-navigation-and-extension-map.md` | Public API → implementation → backend → binding → test map; coordinated change recipes and verification matrix |
| `11-scene-data-lifecycle-and-serialization.md` | Scene ownership, current/rest geometry, pending mutations, Animator, contact/subscene semantics, snapshots, full persistence, and baseline-relative commit contracts |
| `12-secondary-modules-samples-and-docs.md` | Features, sanity checking, DiffSim, USD/VDB, Python helpers, samples index, MkDocs/API generation, deployment and release boundaries |
| `13-blender-integration.md` | Blender extension packaging, separate-process solver, geometry/units, MDD cache lifecycle, and real Blender verification |
| [`14-project-audit.md`](14-project-audit.md) | 2026-09-11 inspection: reproduced API/integration issues, frontend contracts, documentation corrections, validation limits and prioritized proposals; no implementation changes |
| `adr/` | Accepted architecture decisions, consequences, alternatives, and validation; consult before changing owned boundaries |
| `performance/` | Durable benchmark evidence, interpretation policy, rejected experiments, and evidence template |
| `handoff.md` | Chronological session history and transient operational detail; durable decisions/evidence route to `adr/` and `performance/` |

## 30-Second Overview

- **libuipc** = a C++20 cross-platform GPU physics simulation library implementing Unified IPC (Incremental Potential Contact), unifying simulation of rigid bodies/soft bodies/cloth/rods with frictional contact. Non-penetration relies on valid initial geometry and successful collision/solve steps, not arbitrary invalid inputs. Corresponding papers: GIPC 2024, StiffGIPC 2025 (Siggraph).
- The user API has three conceptual layers: **Engine** (algorithm + backend) → **World** (`init/advance/retrieve`) → **Scene** (snapshot: Objects/Geometries/Constitutions/Contacts/Animator).
- Backends are runtime-loaded shared libraries (`uipc_backend_cuda`, `uipc_backend_none`). Before init/create/destroy, `uipc_query_module` validates the backend ABI, libuipc major/minor version, and backend identity; test and packaged builds use the same library form.
- Inside a backend, an ECS-style architecture of **DOP + RMR (Reporter-Manager-Receiver)** is used; all simulation functionality is implemented as `SimSystem` derived classes, auto-registered via the `REGISTER_SIM_SYSTEM` macro.
- All GPU kernels are named `__global__` functions launched via raw `<<<>>>` (device utilities uniformly come from the in-house `src/backends/cuda/cuda_tool/`; no muda dependency; Eigen is retained).
- The constitution layer spans FEM/ABD materials, shells/rods, constraints,
  stitching, and joint families. Some algebra is generated from the
  `scripts/symbol_calculation/` notebooks, while other models use handwritten or
  ported analytic derivatives; header count is not model count (doc 04).
- Dual build systems: CMake (primary) + XMake (backup); dual APIs: C++ + Python (pybind11, PyPI package name `pyuipc`).
- Tests: Catch2 (`apps/tests/`, including 95 isolated sim cases) + pytest
  (`python/tests/`, 24 tracked files) + repository/Blender helper tests. Parametrized
  runtime counts are not source-function counts; see doc 14 for dated results.

## Onboarding Checklist for New Agents

1. **Read `rule.md` first** — owner-mandated working agreements (branch policy, minimal diffs, doc sync, language, build parity). Then read `10-code-navigation-and-extension-map.md` for the source path, `09-known-issues-and-roadmap.md` for open work, the relevant ADR, and the relevant topic guide. Use `handoff.md` only when historical detail is needed.
2. Before coding, must read `.cursor/rules/cpp-format.mdc` (C++ style) and the conventions summary in `agent_docs/07-build-test-workflow.md`.
3. Before modifying solver/constraints/GPU kernels, read `.cursor/skills/simulation-dev/SKILL.md` (index safety, NaN checks, debugging workflow).
4. For build/test commands see `07-build-test-workflow.md`; for GPU performance optimization read `performance/README.md` before `.cursor/skills/gpu-optimization/SKILL.md`.
5. Commits follow Conventional Commits (summarized in the `07` document).

## Known Documentation Drift Notes (as of 2026-09)

- `docs/` targets users (mkdocs site), `agent_docs/` targets agents; the two complement each other.
- The C++ GUI has been removed (the former `include/uipc_gui/`, `src/gui/`, `apps/tests/gui/` and the `UIPC_BUILD_GUI` option have been deleted); use the Python-side `uipc.gui` (polyscope) for visualization.
- The `none` backend is an empty implementation (for templates/debugging); **simulation cannot run without a GPU environment**.
- Diff-Sim is marked "Coming Soon"; the related APIs may change.
- The UID tables in `docs/specification/constitution_uid.md` and `implicit_geometry_uid.md` are generated by `scripts/gen_uid_doc.py`. The parser and its regression test cover both designated and statement-assigned `UIDInfo` registrations; the docs workflow enforces `--check`.
- `docs/development/deterministic_mode.md` is a historical, withdrawn proposal,
  not an accepted implementation task or a supported configuration flag. Rule 16
  prohibits restructuring parallel execution merely to eliminate atomic-order rounding.
- The latest cross-cutting inspection is [doc 14](14-project-audit.md). It separates
  reproduced/source-confirmed problems from risks and optimization opportunities;
  its listed implementation fixes have not been applied.
- `libuipc-samples/` is a tracked submodule with 54 current example directories, including directional cloth sample 53; the examples are numbered 0 through 53.
- Incremental Scene commits are lossless relative to a compatible full baseline,
  including removals, sparse IDs, and contact/subscene tables. They are not
  standalone Scene files; read doc 11 for baseline and lifecycle requirements.
- Follow [the community benchmark policy](performance/README.md) and
  [portable workload guide](../docs/development/testing_and_benchmarks.md).
  Device-specific values in performance records and `handoff.md` are historical
  experiment evidence, not community speed thresholds or hardware requirements.
- XMake explicitly disables ccache, mirrors the active optional USD/VDB modules, and synchronizes pybind package copies before packaging.
