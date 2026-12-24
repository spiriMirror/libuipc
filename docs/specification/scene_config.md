# Scene Configuration Reference

`Scene::default_config()` / `Scene.default_config()` provides the values for a
simulation scene. `Scene::config_schema()` / `Scene.config_schema()` is the
machine-readable contract for every registered key: defaults, storage and JSON
types, units, hard constraints, lifecycle, implementation status, descriptions,
and source-level consumers. The tables below present the same contract for
humans. A single typed declaration creates both the runtime defaults and schema
metadata, preventing the two views from drifting as keys evolve. It lives in
[`scene_default_config.cpp`](https://github.com/spiriMirror/libuipc/blob/main/src/core/core/scene_default_config.cpp),
while effective-value rules and selector values were checked against the CUDA
backend that consumes them.

!!! important

    Scene configuration is strict: unknown keys, wrong storage types, non-finite
    values, unsupported selectors, and values outside the documented hard
    constraints are rejected. Validation runs when constructing a `Scene` and
    again in `World::init(scene)`, after any mutable `scene.config()` edits.

## Querying the contract

The schema is available without reading backend source and can be consumed by
tools, agents, editors, and configuration generators.

=== "C++"

    ```cpp
    auto schema = uipc::core::Scene::config_schema();
    auto dt = schema["entries"]["dt"];
    std::cout << dt.dump(2) << '\n';
    ```

=== "Python"

    ```python
    from uipc import Scene

    schema = Scene.config_schema()
    print(schema["entries"]["dt"])
    ```

The installed command-line interface can dump either the complete schema or a
single slash-separated key:

```bash
python -m uipc config-schema
python -m uipc config-schema contact/d_hat
python -m uipc config-schema contact/d_hat_relative
```

## Creating and editing a configuration

The usual path is to copy the defaults, change only what the scene needs, and
then construct the scene.

The constructor also accepts a partial JSON object. Omitted entries keep
their defaults. Use nested keys, for example
`Scene({"extras": {"strict_mode": {"enable": True}}})` in Python.
The constructor rejects keys containing `/`, even inside a nested object.
Use slash-separated paths such as `extras/strict_mode/enable` when querying
the schema or calling `scene.config().find(...)`.

=== "C++"

    ```cpp
    auto config = uipc::core::Scene::default_config();
    config["dt"] = 0.01;
    config["gravity"] = uipc::Vector3{0.0, -9.8, 0.0};
    config["contact"]["friction"]["enable"] = true;

    uipc::core::Scene scene{config};
    ```

=== "Python"

    ```python
    from uipc.core import Scene

    config = Scene.default_config()
    config["dt"] = 0.01
    config["gravity"] = [[0.0], [-9.8], [0.0]]
    config["contact"]["friction"]["enable"] = True

    scene = Scene(config)
    ```

A scene also exposes its registered configuration as attributes. This is
useful when a scene has already been created or loaded. Make these changes
**before** `world.init(scene)`: several backend systems cache configuration
values during initialization, so `scene.config()` is not a general hot-reload
interface. Call `scene.validate_config()` for an earlier explicit check;
`world.init(scene)` calls it automatically.

In Python, `Scene.default_config()` returns a dictionary, but `scene.config()`
returns a **ConfigAttributes facade**, not a dictionary. Use `find("dt")` and
`uipc.view(slot)` for attribute access. The facade retains the owning `scene`.
Post-initialization attribute writes are not automatically revalidated by
every `world.advance()` call and are not a general backend reconfiguration API.

=== "C++"

    ```cpp
    auto config = scene.config();
    auto dt = config.find<uipc::Float>("dt");
    uipc::geometry::view(*dt)[0] = 0.02;
    ```

=== "Python"

    ```python
    from uipc import view

    dt = scene.config().find("dt")
    view(dt)[:] = 0.02
    ```

Do not use `scene.config().create(...)` as an application metadata store.
Unregistered values have no backend consumer; attach custom attributes to the
appropriate geometry instead.

## Types and units

- Flags accept `False` and `True` as well as the integers `0` and `1`.
  The schema marks these entries with `acceptsBoolean`. Storage uses
  integers.
- Integer entries require JSON integers in the signed 32-bit range and must
  also satisfy the limits in the tables below. A fractional iteration count
  or an oversized integer raises an error before conversion.
- Length, time, velocity, acceleration, pressure, and density use SI units:
  m, s, m/s, m/s², Pa, and kg/m³.
- Supply gravity as a three-row column vector `[[x], [y], [z]]` with one
  finite number per row. Flat and row vectors raise an error.
- A selector must match one of the documented strings exactly. An unsupported
  selector is rejected by scene configuration validation. Optional collision
  selectors additionally depend on the build options described below.
- Numeric hard constraints apply even when a subsystem is disabled or a relative
  override is active. For example, the stored absolute `contact/d_hat` must still
  be positive when `contact/d_hat_relative > 0`. All numeric values must be finite.

## Time integration

| Key | Type | Default | Valid domain / choices | Meaning |
| --- | --- | --- | --- | --- |
| `dt` | float, s | `0.01` | finite, `> 0` | Time represented by one call to `world.advance()`. |
| `gravity` | Vector3, m/s² | `[0, -9.8, 0]` | finite components | Global acceleration applied to dynamic bodies and FEM vertices. |
| `integrator/type` | string | `"bdf1"` | `"bdf1"`, `"bdf2"` | Backward differentiation formula used for time integration. Start with BDF1; BDF2 changes numerical damping and transient response. |
| `cfl/enable` | flag | `0` | `0`, `1` | Enables the contact-system CFL step filter. This is an advanced/experimental high-speed-contact control; leave it off unless a scene has been diagnosed to need it. |

BDF2 uses a constant time step. At startup the FEM and ABD integrators
extrapolate the previous dynamic position from the initial velocity
(`x[-1] = x[0] - dt * v[0]`, or the equivalent affine coordinates).
This preserves uniform free motion from the first frame. Checkpoint recovery
uses the saved position and velocity history.
The affine predictor adds the acceleration from applied body forces to gravity.
For a FEM vertex with a world-axis `fixed_dofs` mask, locked components of
the predicted position stay at their current values and have zero step-end
velocity. Free components use the ordinary BDF2 update, including at startup.

## Newton solve

| Key | Type | Default | Valid domain / choices | Meaning |
| --- | --- | --- | --- | --- |
| `newton/max_iter` | integer | `1024` | `>= 1` | Maximum nonlinear iterations in one frame. Exhausting the budget without convergence warns, or records an engine error in strict mode. |
| `newton/min_iter` | integer | `0` | `0 <= value <= max_iter` | Minimum number of completed Newton iterations before convergence can end a frame. `0` disables the floor. |
| `newton/use_adaptive_tol` | reserved integer | `0` | exactly `0` | Reserved for compatibility. Because no adaptive-tolerance consumer exists, setting it to `1` is rejected rather than silently doing nothing. |
| `newton/velocity_tol` | float, m/s | `0.05` | `> 0` | Absolute velocity tolerance. The displacement test is `max_axis_displacement <= velocity_tol * dt`. |
| `newton/velocity_tol_relative` | float | `0.0` | `> 0` enables; `<= 0` disables | Scene-relative override. Effective velocity tolerance becomes `value * rest_scene_bbox_diagonal`. |
| `newton/ccd_tol` | float | `1.0` | `(0, 1]` | Newton convergence additionally requires the latest CCD step fraction to be at least this value. |
| `newton/transrate_tol` | float, 1/s | `0.1` | `>= 0` | ABD transform-rate tolerance. The per-step threshold is `transrate_tol * dt`; irrelevant when no affine bodies exist. |
| `newton/semi_implicit/enable` | flag | `1` | `0`, `1` | Enables cumulative-step termination in IPC and the configured `K_min` delay in AL-IPC. |
| `newton/semi_implicit/beta_tol` | float | `1e-3` | `[0, 1]` | Standard IPC early-exit threshold for accumulated beta. AL-IPC uses `contact/al-ipc/toi_threshold` instead. |
| `newton/semi_implicit/K_min` | integer | `6` | `>= 0` | Delays cumulative-progress attenuation until the configured step count. It is not a hard ordinary-Newton floor in IPC; in AL-IPC it prevents safe-path termination before that many completed outer steps. Values below `1` are treated as `1` by AL-IPC. |

See [Newton and Linear Solvers](scene_configs/newton.md) for the exact
termination logic and tuning guidance.

## Linear system

| Key | Type | Default | Valid domain / choices | Meaning |
| --- | --- | --- | --- | --- |
| `linear_system/tol_rate` | float | `1e-3` | `(0, 1)` | Relative PCG residual tolerance. Smaller is more accurate and usually more expensive. |
| `linear_system/solver` | string | `"fused_pcg"` | `"fused_pcg"`, `"linear_pcg"` | Global iterative solver. `fused_pcg` is the optimized default; `linear_pcg` supports detailed PCG vector dumps. |
| `linear_system/fem_preconditioner` | string | `"diag"` | `"diag"`, `"mas"` | FEM local preconditioner. MAS auto-partitions every non-empty FEM geometry into fixed-size clusters and is intended for stiff/ill-conditioned FEM scenes. |
| `linear_system/use_cuda_graph` | integer mode | `2` | `0`, `1`, `2` | Fused PCG supports plain launches (`0`), host-checked block replay (`1`), and a device-side while-loop graph (`2`). Mode 2 requires CUDA 12.4+ toolkit and driver support and falls back to mode 1 when conditional nodes are unavailable. Non-IPC pipelines use plain launches. |
| `linear_system/check_interval` | integer | `5` | `>= 1` | Number of fused-PCG iterations between host convergence checks in modes 0/1. Larger values reduce checks but make exit granularity coarser. |
| `linear_system/keep_preconditioner` | flag | `0` | `0`, `1` | Opt-in, off by default. `1`: every odd Newton iteration from the third on reuses the preconditioner of the previous iteration instead of assembling a new one (standard `ipc` pipeline only; `al-ipc` always assembles). This saves preconditioner assembly time but is not accuracy-neutral: it changes PCG's stopping threshold and can stop PCG and Newton early, so the scene can lose momentum (falling or stacked bodies). Keep `0` unless the scene has been checked with both values. |

## Line search

| Key | Type | Default | Valid domain / choices | Meaning |
| --- | --- | --- | --- | --- |
| `line_search/max_iter` | integer | `8` | `>= 1` | Maximum trials in IPC or halvings after the initial full step in AL-IPC, per Newton iteration. Both retain the last finite trial on exhaustion. |
| `line_search/report_energy` | flag | `0` | `0`, `1` | Logs the energy contribution of every line-search reporter. Useful for diagnosis, noisy for normal runs. |
| `line_search/cubic_refinement` | flag | `0` | `0`, `1` | Opt-in. `1`: after a backtrack, one more trial at the minimizer of a cubic fit of the energy along the Newton step; the lower-energy accepted step is kept (see [Newton and Linear Solvers](scene_configs/newton.md)). Standard `ipc` pipeline only: with `contact/constitution = "al-ipc"` the key has no effect and a warning is logged. `0` is the plain halving line search. |

## Contact and friction

| Key | Type | Default | Valid domain / choices | Meaning |
| --- | --- | --- | --- | --- |
| `contact/enable` | flag | `1` | `0`, `1` | Builds contact detection and response systems. Disable for a deliberately contact-free scene. |
| `contact/d_hat` | float, m | `0.01` | `> 0` | Absolute IPC activation distance. Set `d_hat_relative = 0.0` to use it. A positive relative value takes precedence. |
| `contact/d_hat_relative` | float, dimensionless | `0.0` | `> 0` enables, `<= 0` disables | A positive value overrides `d_hat` with this fraction of the initial scene bounding box diagonal. [Switch modes](#contact-activation-distance). |
| `contact/friction/enable` | flag | `1` | `0`, `1` | Enables frictional contact terms. Normal non-penetration remains active when disabled. |
| `contact/friction_model` | string | `"ipc_friction"` | `"ipc_friction"`, `"al_friction"` | Selects C1-smoothed IPC friction (`"ipc_friction"`) or Moreau-Yosida augmented-Lagrangian Coulomb friction (`"al_friction"`, standard `"ipc"` forward pipeline only). |
| `contact/eps_velocity` | float, m/s | `0.01` | `> 0` | Absolute friction transition velocity. |
| `contact/eps_velocity_relative` | float | `0.0` | `> 0` enables; `<= 0` disables | Overrides `eps_velocity` with `value * rest_scene_bbox_diagonal`. |
| `contact/constitution` | string | `"ipc"` | `"ipc"`, `"al-ipc"` | Selects the standard IPC or augmented-Lagrangian IPC pipeline. |

These global keys do not define pairwise material behavior. Friction and
contact resistance for geometry pairs are set through `ContactTabular`; see
[Contact and Collision](scene_configs/contact.md).

## AL-IPC parameters

The following keys are read only by the `"al-ipc"` pipeline. They are
algorithm parameters rather than material contact resistance.

| Key | Type | Default | Valid domain | Meaning |
| --- | --- | --- | --- | --- |
| `contact/al-ipc/mu_scale_mode` | string | `"per_vertex"` | `"per_vertex"`, `"diag_norm"` | Selects the stable mass-based per-vertex estimate or experimental uniform Hessian-diagonal scaling. |
| `contact/al-ipc/mu_scale_diag_norm` | float | `0.1` | `> 0` | In `diag_norm` mode, sets `mu = value * max_i(abs(H_E(i,i)))`, with AL contact excluded from `H_E`. |
| `contact/al-ipc/mu_scale_fem` | float | `5e7` | `> 0` | FEM scale used only in `per_vertex` mode: `mu_i = mass_i * value * dt²`. |
| `contact/al-ipc/mu_scale_abd` | float | `1e5` | `> 0` | ABD scale used only in `per_vertex` mode: `mu_i = body_mass * value * dt²`. |
| `contact/al-ipc/toi_threshold` | float | `0.1` | `(0, 1]` | Remaining cumulative safe-path weight tolerated by AL termination. Smaller values require more outer progress. |
| `contact/al-ipc/alpha_lower_bound` | float | `1e-6` | `(0, 1]` | CCD steps at or below this value do not advance the collision-free state or termination progress. |
| `contact/al-ipc/decay_factor` | float | `0.3` | `(0, 1)` | Multiplies an inactive constraint's weight after each outer AL update. The pair is removed once the accumulated weight is below `0.01`. |

`per_vertex` is the default because it remains stable when one scene mixes
cloth, volumetric FEM, affine bodies, and very different vertex masses.
`diag_norm` follows the conditioning-aware initialization in the AL-IPC paper,
but applies one uniform value to every vertex and is retained as an explicit
experimental comparison mode. Validate its trajectory and line-search status
before using it for production scenes. If its assembled diagonal norm is empty
or non-finite, the backend logs a warning and falls back to `per_vertex` for
that frame.

## Adaptive contact resistance

| Key | Type | Default | Valid domain | Meaning |
| --- | --- | --- | --- | --- |
| `contact/adaptive/min_kappa` | float, Pa | `1e8` (100 MPa) | `> 0` | Lower fallback bound and the effective default resistance when the user has not explicitly set the default pair. |
| `contact/adaptive/init_kappa` | float, Pa | `1e9` (1 GPa) | `> 0` | Initial resistance used by the adaptive-kappa strategy. |
| `contact/adaptive/max_kappa` | float, Pa | `1e11` (100 GPa) | `> 0` | Upper fallback bound. Keep `min <= init <= max`. |
| `contact/adaptive/kappa_eval_scale` | float | `1e-16` | `> 0` | Evaluation scale for the scene-adaptive kappa corridor. This is an expert parameter; keep the default unless reproducing a calibrated method. |

Both `default_model(...)` and `insert(default_element, default_element, ...)`
set the default pair explicitly. For a non-negative default resistance, the
backend clamps it into `[min_kappa, max_kappa]` and reports the range. A
negative resistance is the explicit opt-in marker for adaptive kappa and is
not clamped. When a scene-derived corridor is computable, it takes precedence
over the configured fallback bounds.

## Differentiable simulation

| Key | Type | Default | Valid domain / choices | Meaning |
| --- | --- | --- | --- | --- |
| `diff_sim/enable` | flag | `0` | `0`, `1` | Initializes differentiable-simulation state. Calling non-const `scene.diff_sim()` sets this flag automatically; do so before world initialization. |
| `diff_sim/linear_system/tol_rate` | float, unitless | `1e-14` | `(0, 1)` | Relative target for the preconditioned adjoint residual measure in each reverse frame. The test is described below. |
| `diff_sim/linear_system/max_iter` | integer, iterations | `30000` | `>= 1` | Iteration budget for the PCG adjoint solve of one frame. Backward raises an exception if the recomputed residual misses its target. |
| `diff_sim/linear_system/use_cuda_graph` | integer mode, unitless | `2` | `0`, `1`, `2` | Fused PCG uses plain launches (0), block replay (1), or a conditional WHILE graph (2). Mode 2 falls back to mode 1 when conditional graphs are unavailable. The plain `linear_pcg` solver runs without graph replay. |

For the adjoint equation $H\lambda=b$, the final check recomputes
$r=b-H\lambda$ and accepts the frame only when
$|r^T M^{-1}r|\leq\eta\, b^T M^{-1}b$, where $M^{-1}$ is the applied
preconditioner and $\eta$ is `diff_sim/linear_system/tol_rate`.
This is not an absolute tolerance on $\|r\|$.

## Collision detection, validation, and diagnostics { #collision-detection-validation-differentiation-and-diagnostics }

| Key | Type | Default | Valid domain / choices | Meaning |
| --- | --- | --- | --- | --- |
| `collision_detection/method` | string | `"info_stackless_bvh"` | `"info_stackless_bvh"`; optionally `"info_stackless_bvh_v0"`, `"stackless_bvh"`, `"linear_bvh"` | Broad-phase trajectory filter. Keep the default unless benchmarking or diagnosing the broad phase. |
| `sanity_check/enable` | flag | `1` | `0`, `1` | Runs pre-initialization intersection and distance checks. A failed check makes the world invalid. |
| `sanity_check/mode` | string | `"normal"` | `"normal"`, `"quiet"` | `normal` also writes diagnostic geometry when a check fails; `quiet` reports the failure without exporting that geometry. |
| `extras/debug/dump_surface` | flag | `0` | `0`, `1` | Dumps intermediate surface state during the nonlinear solve. Produces substantial output. |
| `extras/debug/dump_linear_system` | flag | `0` | `0`, `1` | Dumps assembled global linear systems for diagnosis. |
| `extras/debug/dump_linear_pcg` | flag | `0` | `0`, `1` | Dumps PCG vectors for `linear_pcg`. `fused_pcg` warns and ignores this option. |
| `extras/debug/dump_mas_matrices` | flag | `0` | `0`, `1` | Dumps MAS matrices when the MAS FEM preconditioner is active. |
| `extras/strict_mode/enable` | flag | `0` | `0`, `1` | With `1`, exhausting Newton iterations without convergence records an error in `engine.status()` and makes the world invalid. Line-search limits remain warnings at either setting. |

The three alternate collision selectors are compiled only when
`UIPC_WITH_CUDA_LEGACY_COLLISION=ON` (CMake, the default) or
`cuda_legacy_collision=true` (XMake). Builds with the option disabled omit the
filter implementations and remove their names from the schema enum, so scene
construction rejects a serialized or manually edited unavailable selector.
The machine-readable entry exposes this state in `conditionalValues`.

## Effective-value precedence

Three pairs of absolute/relative controls follow the same pattern. Let `L` be
the diagonal of the rest-scene bounding box:

| Effective quantity | Rule |
| --- | --- |
| Newton velocity tolerance | `velocity_tol_relative > 0 ? velocity_tol_relative * L : velocity_tol` |
| Contact activation distance | `d_hat_relative > 0 ? d_hat_relative * L : d_hat` |
| Friction transition velocity | `eps_velocity_relative > 0 ? eps_velocity_relative * L : eps_velocity` |

Relative controls are useful when the same scene recipe is run at different
scales. Absolute controls are easier to reason about when mesh units are known
and stable. Do not enable both with the expectation that they are added: a
positive relative value overrides the absolute value.

### Contact activation distance

**To use an absolute distance, set `d_hat_relative = 0.0` and set `d_hat` in meters.**
Changing only `d_hat` has no effect on the scene-wide activation distance
while `d_hat_relative` is positive. Configure both before `world.init(scene)`.

| Settings | Scene-wide activation distance for a 2 m initial diagonal |
| --- | --- |
| Defaults (`d_hat_relative = 0.0`, `d_hat = 0.01`) | 10 mm |
| `d_hat_relative = 0.001`, `d_hat = 0.001` | 2 mm (0.001 times 2 m) |
| `d_hat_relative = 0.0`, `d_hat = 0.001` | 1 mm |

The CUDA backend measures the initial scene bounding box once during
initialization. Keep `d_hat` positive even when the relative value overrides it.

## Source map

For audits and future documentation updates, the main implementation points
are:

- schema, defaults, and unknown-key rejection:
  [`src/core/core/scene_default_config.cpp`](https://github.com/spiriMirror/libuipc/blob/main/src/core/core/scene_default_config.cpp)
- scene construction and mutable config attributes:
  [`src/core/core/scene.cpp`](https://github.com/spiriMirror/libuipc/blob/main/src/core/core/scene.cpp)
- backend initialization and cached values:
  [`src/backends/cuda/engine/sim_engine_do_init.cu`](https://github.com/spiriMirror/libuipc/blob/main/src/backends/cuda/engine/sim_engine_do_init.cu)
- relative tolerances:
  [`max_translation_checker.cu`](https://github.com/spiriMirror/libuipc/blob/main/src/backends/cuda/newton_tolerance/max_translation_checker.cu)
  and
  [`global_contact_manager.cu`](https://github.com/spiriMirror/libuipc/blob/main/src/backends/cuda/contact_system/global_contact_manager.cu)
- solver modes:
  [`linear_fused_pcg.cu`](https://github.com/spiriMirror/libuipc/blob/main/src/backends/cuda/linear_system/linear_fused_pcg.cu)
