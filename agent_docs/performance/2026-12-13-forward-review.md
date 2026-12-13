# 2026-12-13 — Forward Stiff-GIPC and wrecking balls

The review prioritizes correct trajectories. It also removes repeated work
in IPC and two sample scripts. The primary throughput comparison holds the
sample implementation fixed. Separate experiments isolate the sample changes.

## Revisions and environment

| Item | Configuration |
|---|---|
| Runtime before | `658ec01ad81f5336c378f09bd4183fa20661b4f3`, installed package checked against the original Release build |
| Runtime after | `dddd5f46063abcb7fd819337af6481727c683545`, staged Release package in `output/verify-build/python/src` |
| Harness | `benchmarks/manifest.json` and `libuipc-samples` at `e6ea16935b52e38483888d1ad4b2bd0941cd7dbb` |
| Working tree during measurement | Clean samples. Parent at `658ec01a` with the reviewed changes pending commit for both runtime selections. The JSON records identify each loaded runtime by its file hashes. |
| Hardware | NVIDIA GeForce RTX 4090, driver 591.44 |
| OS and compiler | Windows x64, MSVC 14.39.33519, CUDA 12.4.131, sm_89, Python 3.12.7 |
| Build | CMake, Ninja, Release, /O2 /Ob2 /DNDEBUG, CUDA -Xcompiler="-O2 -Ob2" -DNDEBUG, UIPC_BUILD_PYTHON_WHEEL=ON |

## Measurement

Each row shows the median of three independent **run means** in ms/frame
and their range. Each run starts a fresh process with no warmup. The first
frame is included. The samples time `world.advance()` and `world.retrieve()`.
Setup, result reporting and process startup are outside the measured interval.
The ordering of runtimes alternates by scene and repetition. Diagnostic timers
are disabled, logging is at Warn and each scene uses its default settings.
The machine was shared, with no clock lock or guarantee of exclusive access.
All 42 runs used matching per-scene input hashes and unchanged runtime files.

| Forward case | Frames | Before, ms [range] | After, ms [range] | Time change |
|---|---:|---:|---:|---:|
| 6 Wrecking balls | 120 | 9.492 [9.107, 9.646] | 9.475 [9.125, 9.543] | -0.18% |
| 46 Stiff-GIPC case 2 | 250 | 48.580 [48.095, 48.635] | 48.490 [48.024, 48.527] | -0.19% |
| 47 MAS bunny | 100 | 22.591 [22.396, 22.783] | 22.365 [22.309, 22.405] | -1.00% |
| 48 ABD/FEM cube stack | 100 | 9.535 [9.498, 9.943] | 9.713 [9.263, 10.078] | +1.87% |
| 49 Pinned cloth | 100 | 4.988 [4.934, 5.006] | 4.912 [4.859, 4.949] | -1.52% |
| 50 Twisting bar | 100 | 12.109 [12.012, 12.240] | 12.023 [11.842, 12.093] | -0.71% |
| 51 Cube wall and cloth | 100 | 22.589 [22.486, 22.707] | 22.620 [22.392, 23.009] | +0.14% |

The sum of the seven medians multiplied by their frame counts was 20.465 s
before and 20.423 s after for 870 frames (-0.21%). Actual run totals were
20.288, 20.500, 20.510 s before and 20.439, 20.405, 20.277 s after. The
difference is within run-to-run variability. Overall speedup is inconclusive.

Two workloads with higher point estimates received four additional pairs.
Across seven pairs, the cube stack moved from 9.670 to 9.417 ms (-2.62%)
and the cube wall from 22.707 to 22.558 ms (-0.65%). The direction changes
with sample count. Keep the original three-pair comparison for the full suite.
Median Newton counts were 626 to 622 and 598 to 596 per 100 frames.
Median PCG counts were 13,642 to 13,835 and 21,253 to 21,136.

## Sample changes in isolation

Both sample revisions used the staged library. Comparing the scripts at
`6f53ba00` and `e6ea1693` excludes the CUDA engine and world initialization.
One warmup and seven measured repetitions alternate execution order.

| Scope | Before | After | Change |
|---|---:|---:|---:|
| 48, CPU construction up to world initialization | 16.189 ms | 5.307 ms | -67.2% |
| 50, CPU twist callback, 100 calls per repetition | 1645.6 µs/call | 803.0 µs/call | -51.2% |

All 128 cube meshes had identical positions. All target positions across 100
twist angles also matched exactly. The stack reuses labeled topology. The bar
evaluates a single sine/cosine pair per frame and reuses the sign and mask arrays.
A second comparison substituted just the old twist function and its setup into
the current timed sample on the same staged backend. With three 100-frame
runs per variant, the median run mean changed from 12.863 ms (12.454–12.886)
to 12.020 ms (11.916–12.853), a measured 6.56% reduction. This includes the
animation and frame solve. The main suite uses the optimized callback on both
sides, so those percentages must stay separate.

## CUDA diagnostics

A separate `uipc.profile.run` measurement captured frames 41–45 after
40 unprofiled frames in one process per version and scene. Times are
inclusive ms/frame with synchronized instrumentation. Parent scopes include
their children. Newton and PCG counts are totals over the five frames.

| Case | Pipeline | Solve global linear system | Line search | Newton | PCG |
|---|---:|---:|---:|---:|---:|
| 6 | 9.305 → 8.888 | 3.732 → 3.702 | 3.040 → 3.006 | 18 → 18 | 343 → 367 |
| 46 | 57.845 → 58.239 | 29.784 → 29.966 | 16.576 → 16.486 | 41 → 41 | 1247 → 1296 |
| 51 | 19.929 → 21.440 | 9.109 → 9.405 | 5.337 → 6.162 | 35 → 35 | 968 → 958 |

IPC no longer computes and reads back an unused pair of bounding-box
reductions each frame. Reusing the displacement maximum after the first
iteration removes 13, 36 and 30 redundant reduction requests respectively
in these five-frame windows, derived from iteration counts and control flow.
The timings include solver-path differences. The slower instrumented window
in 51 warrants attention if reproduced on a dedicated runner. Nsight Compute
could not access the hardware counters and the Nsight Systems trace failed
to import. No hardware-counter conclusions are drawn.

## Correctness and decision

The measured revision used rollback on line-search exhaustion. The subsequent
[solver policy](../rule.md#cuda-backend) retains the last trial in both
pipelines. None of the benchmark frames below reached that limit.

All 5,220 frames of the primary comparison and 3,360 additional frames
for 6, 48, 50 and 51 completed and converged. Every final observable was
finite. No frame hit a Newton or line-search limit. On each run the manifest
verified the inputs and loaded libraries, and the analysis checked the input
hashes across versions. The additional runs for 6 and 50 check final positions.

For every reported final coordinate or height, the difference between the
two medians was within the larger of the two observed within-version ranges
using all runs. Wrecking balls was particularly variable. Its Z-coordinate
median gap was 0.102 after three pairs and 0.00982 after seven, with
within-version spans of 0.290 and 0.279 over seven runs. One updated run
averaged 15.509 ms/frame and is retained in the archive. The other six
averaged below 10 ms/frame. The bar endpoint's largest component gap was
below 2e-9 over seven runs. These are descriptive checks on the reported
observables only. The trajectories are not bitwise identical.

The 13 original probes were rechecked, including the expected rejection of
an invalidated gradient and a deliberately misaligned cloth mesh. The corrected
cloth sample now validates all 512 triangle axes and the directional strain
response after 80 frames. Native validation passed 19 local differentiation,
11 trajectory differentiation, 122 backend and 4 sanity test cases, plus
three fast CTest suites. Python and scripts passed 858 tests. Five were
skipped for unavailable Warp, a second GPU or CUDA PyTorch and six interactive
examples were excluded. On Windows the internal CUDA target does not compile
the direct trajectory-prefix test. CUDA 12.4 Compute Sanitizer memcheck
reported zero errors in seven solver-history tests covering translated boxes,
rejected trials and the first Newton displacement.

This revision retained the sample optimizations, removed redundant work
and used conservative box expansion and rollback on trial exhaustion. An exact
monotonicity check combined with rollback exposed false failures near
equilibrium. The accepted implementation uses a relative roundoff allowance
of `1e-12 * abs(E0)` outside the existing tolerance shortcut, and a stable
small-strain shell energy. A rejected high-energy spring trial restores
the original endpoint and energy. The measured workload variability does
not support a portable speed threshold.

## Reproduction

Use the same harness revision in both runs. Select each of the two Release
packages in turn using `PYTHONPATH`. Run the following from the repository
root under PowerShell, alternating which version goes first on successive
scenes and repetitions. Archive each result before the next run.

```powershell
$cases = 'rigid-wrecking-balls','stiff-gipc-case2','mas-bunny','abd-fem-cube-stack','pinned-cloth','twisting-bar','cube-wall-cloth'
foreach ($case in $cases) {
    python -B scripts/run_benchmark.py run $case
}
python -B -m pytest -o addopts= -p no:cacheprovider -q -m "not example" python/tests scripts/tests
ctest --test-dir output/verify-build --build-config Release --label-regex fast --output-on-failure
```

The local archive at `output/review_20261213/results.zip` includes the raw
manifest records, per-frame solver counts, timer trees, the paired runners,
sample comparisons, the controls and validation summaries. The
`comparison.json` file uses three pairs throughout. The `verification.json`
file includes all additional runs. Hardware and run-specific files stay in
the ignored output directory.
