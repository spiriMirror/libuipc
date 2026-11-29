"""Headless validation examples adapted from KemengHuang/diffGIPC-examples.

Historical source: de3e92d63db13fb3b734ccd98f70b2e24ba91125, Apache-2.0.
The original checkout stays unchanged. These cases use current native models,
portable assets, valid initial parameters, and generated reachable targets.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import time

import numpy as np
import torch
from uipc import Engine, Scene, World, Logger, builtin, view
from uipc.constitution import (
    AffineBodyConstitution, NeoHookeanShell, ElasticModuli2D, DiscreteShellBending,
)
from uipc.geometry import SimplicialComplexIO, label_surface, label_triangle_orient, trimesh, ground
from uipc.torch import DiffSimParameter, DiffSimModule, DiffSimLR

ROOT = Path(__file__).resolve().parents[3]
CASES = ("bunny_velocity", "ground_friction", "mesh_friction", "shell_material", "shell_bending", "initial_pose")
DEFAULT_FRAMES = dict(bunny_velocity=25, ground_friction=20, mesh_friction=30,
                      shell_material=20, shell_bending=30, initial_pose=30)


def slot(attributes, name, initial):
    result = attributes.find(name)
    return result if result is not None else attributes.create(name, initial)


def mesh_asset(assets, name, scale, translation=(0., 0., 0.)):
    path = assets / "sim_data" / ("tetmesh" if name.endswith(".msh") else "trimesh") / name
    if not path.is_file():
        raise FileNotFoundError(f"Missing example asset {path}. Supply --assets <libuipc assets directory>.")
    mesh = SimplicialComplexIO().read(str(path))
    positions = view(mesh.positions()).reshape(-1, 3)
    positions[:] = positions * np.asarray(scale) + np.asarray(translation)
    label_surface(mesh)
    if mesh.dim() == 3:
        label_triangle_orient(mesh)
    return mesh


def grid_patch(n=10):
    points = np.array([(x, 0., z) for z in np.linspace(-.5, .5, n+1)
                       for x in np.linspace(-.5, .5, n+1)], dtype=np.float64)
    faces = []
    for j in range(n):
        for i in range(n):
            a = j*(n+1)+i
            faces += [(a, a+n+2, a+1), (a, a+n+1, a+n+2)]
    mesh = trimesh(points, np.array(faces, dtype=np.int32))
    label_surface(mesh)
    return mesh


@dataclass
class Example:
    engine: object
    world: object
    scene: object
    parameter: DiffSimParameter
    module: DiffSimModule
    baseline: torch.Tensor
    truth: torch.Tensor
    metadata: dict
    forward_calls: int = 0
    backward_calls: int = 0

    def forward(self):
        result = self.module()
        self.forward_calls += 1
        return result

    def set_design(self, values):
        with torch.no_grad():
            self.parameter.U().copy_(values)


def build(case, workspace, *, assets=ROOT / "assets", frames=None, resistance=1e8):
    if case not in CASES:
        raise ValueError(case)
    frames = DEFAULT_FRAMES[case] if frames is None else frames
    if frames < 1:
        raise ValueError("frames must be positive")
    if not np.isfinite(resistance) or resistance <= 0:
        raise ValueError("resistance must be finite and positive")
    assets = Path(assets)
    config = Scene.default_config()
    config["diff_sim"]["enable"] = 1
    config["dt"] = .01
    config["gravity"] = [[0.], [-9.81], [0.]]
    config["contact"]["enable"] = not case.startswith("shell_")
    config["contact"]["d_hat"] = .001
    config["contact"]["friction"]["enable"] = case != "bunny_velocity"
    config["newton"]["velocity_tol"] = 1e-8
    config["newton"]["velocity_tol_relative"] = 0.
    config["newton"]["semi_implicit"]["enable"] = 0
    config["linear_system"]["tol_rate"] = 1e-10
    scene = Scene(config)
    scene.contact_tabular().default_model(.3, resistance)
    observation = [] # (geometry slot, local motion-DoF indices)
    physical_reference = None

    if case == "bunny_velocity":
        mesh = mesh_asset(assets, "bunny0.msh", .23)
        AffineBodyConstitution().apply_to(mesh, 1e8, 1000.)
        driven = mesh.copy()
        velocity = slot(driven.instances(), builtin.velocity, np.zeros((4,4)))
        view(velocity)[0,0,3] = 4.
        indices = -np.ones((4,4), dtype=np.int32)
        indices[0,3], indices[2,3] = 0, 1
        driven.instances().create("diff/velocity", indices)
        scene.objects().create("driven-bunny").geometries().create(driven)
        other = mesh.copy()
        view(other.transforms())[0,0,3] = 1.
        other_slot, _ = scene.objects().create("observed-bunny").geometries().create(other)
        observation.append((other_slot, np.arange(3, dtype=np.int32)))
        scene.objects().create("ground").geometries().create(ground(-.2))
        parameter = DiffSimParameter(scene, 2)
        baseline, truth = [4., 0.], [4.4, .2]
        description = "Initial x/z velocity of one bunny, observed through collision with another bunny"
    elif case in ("ground_friction", "mesh_friction"):
        mesh = mesh_asset(assets, "bunny0.msh", .2, (0., .15, 0.))
        AffineBodyConstitution().apply_to(mesh, 1e8, 1000.)
        velocity = slot(mesh.instances(), builtin.velocity, np.zeros((4,4)))
        view(velocity)[0,0,3] = 2.
        body, _ = scene.objects().create("sliding-bunny").geometries().create(mesh)
        observation.append((body, np.array([0], dtype=np.int32)))
        if case == "ground_friction":
            scene.objects().create("ground").geometries().create(ground())
        else:
            support = mesh_asset(assets, "cube.obj", (2., .1, 2.), (0., -.05, 0.))
            AffineBodyConstitution().apply_to(support, 1e8, 1000.)
            view(support.instances().find(builtin.is_fixed))[:] = 1
            scene.objects().create("support").geometries().create(support)
        models = scene.contact_tabular().contact_models()
        models.create("diff/friction_rate", 0)
        physical_reference = .2
        parameter = DiffSimParameter(scene, 1, lambda u: .2 * torch.exp(u))
        baseline, truth = [0.], [float(np.log(.35/.2))]
        description = "Friction identification from the final horizontal displacement of a sliding bunny"
    elif case == "shell_material":
        mesh = grid_patch()
        NeoHookeanShell().apply_to(mesh, ElasticModuli2D.youngs_poisson(1e5, .49), 200., .001)
        positions = np.asarray(view(mesh.positions())).reshape(-1, 3)
        view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:] = (np.abs(positions[:,0]) > .49).astype(np.int32)
        selected = np.flatnonzero(np.abs(positions[:,0]) < .11)
        physical_reference = float(np.asarray(view(mesh.triangles().find("mu"))).reshape(-1)[0])
        mesh.triangles().create("diff/mu", 0)
        body, _ = scene.objects().create("cloth").geometries().create(mesh)
        observation.append((body, (3*selected+1).astype(np.int32)))
        parameter = DiffSimParameter(scene, 1, lambda u: physical_reference * torch.exp(u))
        baseline, truth = [0.], [float(np.log(.7))]
        description = "NH-shell shear modulus with fixed lambda, using center-vertex vertical positions"
    elif case == "shell_bending":
        points = np.array([[-.5,0.,.5], [.5,0.,.5], [.5,0.,-.5], [-.5,0.,-.5]])
        mesh = trimesh(points, np.array([[0,1,2],[0,2,3]], dtype=np.int32))
        label_surface(mesh)
        NeoHookeanShell().apply_to(mesh, ElasticModuli2D.youngs_poisson(1e5, .3), 200., .001)
        physical_reference = .8 # Raw native kappa (N*m), not Young's modulus.
        DiscreteShellBending().apply_to(mesh, physical_reference)
        view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:] = [1,1,1,0]
        mesh.edges().create("diff/bending_stiffness", 0)
        body, _ = scene.objects().create("hinged-patch").geometries().create(mesh)
        observation.append((body, np.array([10], dtype=np.int32)))
        parameter = DiffSimParameter(scene, 1, lambda u: .8 * torch.exp(u))
        baseline, truth = [0.], [float(np.log(1.2))]
        description = "Native Discrete Shells bending coefficient from the free corner's vertical position"
    else:
        cube = mesh_asset(assets, "cube.obj", .2)
        AffineBodyConstitution().apply_to(cube, 1e8, 1000.)
        baseline = [-.06, -.015, .04, .025, .09, -.035]
        truth = [-.05, -.005, .025, .015, .08, -.02]
        for i in range(3):
            mesh = cube.copy()
            transform = np.eye(4)
            transform[:3,3] = [baseline[2*i], .25+.3*i, baseline[2*i+1]]
            view(mesh.transforms())[0] = transform
            rest = mesh.copy()
            indices = -np.ones((4,4), dtype=np.int32)
            indices[0,3], indices[2,3] = 2*i, 2*i+1
            mesh.instances().create("diff/transform", indices)
            body, _ = scene.objects().create(f"body-{i}").geometries().create(mesh, rest)
            observation.append((body, np.arange(3, dtype=np.int32)))
        scene.objects().create("ground").geometries().create(ground())
        parameter = DiffSimParameter(scene, 6)
        description = "Initial horizontal positions of three affine bodies, observed after contact"

    initial = torch.tensor(baseline, dtype=torch.float64)
    with torch.no_grad(): parameter.U().copy_(initial)
    parameter.sync() # Before World.init, including strictly positive materials.
    engine = Engine("cuda", str(workspace))
    world = World(engine)
    world.init(scene)
    if not world.is_valid():
        raise RuntimeError("Example initialization failed")
    selected = []
    for geometry, local in observation:
        offset = int(np.asarray(view(geometry.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])
        selected.extend((local + offset).tolist())
    if not selected:
        raise ValueError("An optimization example must select at least one observed DoF")
    selected = torch.tensor(selected, dtype=torch.int32)

    def select(info):
        if not engine.frame_stats().get("converged", False):
            raise RuntimeError(f"Frame {info.frame()} did not converge")
        return selected if info.frame() == frames else None

    module = DiffSimModule(world, frames, parameter, select)
    metadata = dict(case=case, description=description, frames=frames, dt=.01,
                    requested_resistance=resistance, parameter_count=len(baseline),
                    physical_reference=physical_reference, config=config,
                    historical_commit="de3e92d63db13fb3b734ccd98f70b2e24ba91125")
    return Example(engine, world, scene, parameter, module, initial,
                   torch.tensor(truth, dtype=torch.float64), metadata)


def check_fd(example, steps=(2e-4, 1e-4)):
    steps = tuple(steps)
    if len(set(steps)) < 2 or not all(np.isfinite(h) and h > 0 for h in steps):
        raise ValueError("Use at least two distinct finite positive FD steps")
    example.set_design(example.baseline)
    output = example.forward()
    seed = torch.linspace(.3, 1., output.numel(), dtype=torch.float64)
    analytical, = torch.autograd.grad((output*seed).sum(), example.parameter.U())
    example.backward_calls += 1
    results = []
    try:
        for axis in range(example.baseline.numel()):
            for h in steps:
                values = []
                for multiple in (-2, -1, 1, 2):
                    design = example.baseline.clone()
                    design[axis] += multiple*h
                    example.set_design(design)
                    with torch.no_grad(): values.append((example.forward()*seed).sum().item())
                fd = (values[0]-8*values[1]+8*values[2]-values[3])/(12*h)
                error = abs(analytical[axis].item()-fd)
                limit = 1e-6 + 5e-4*abs(fd)
                results.append(dict(axis=axis, step=h, adjoint=analytical[axis].item(), fd=fd,
                                    absolute_error=error, tolerance=limit,
                                    passed=bool(np.isfinite(fd) and np.isfinite(error) and error <= limit)))
        if max(abs(item["fd"]) for item in results) <= 1e-9:
            raise RuntimeError("FD probe has no sensitivity. The observation may precede contact.")
    finally:
        example.set_design(example.baseline)
    return results


def optimize(example, iterations=5):
    example.set_design(example.truth)
    with torch.no_grad(): target = example.forward().detach().clone()
    example.set_design(example.baseline)
    with torch.no_grad(): initial = 1000*(example.forward()-target).square().mean().item()
    optimizer = torch.optim.LBFGS(example.module.parameters(), lr=1., max_iter=iterations,
                                  max_eval=3*iterations, history_size=10, line_search_fn="strong_wolfe")
    feasibility = DiffSimLR(example.module, optimizer)
    losses = []

    def closure():
        optimizer.zero_grad()
        prediction = example.forward()
        loss = 1000*(prediction-target).square().mean()
        loss.backward()
        example.backward_calls += 1
        losses.append(loss.item())
        return loss

    optimizer.step(closure)
    with torch.no_grad(): final = 1000*(example.forward()-target).square().mean().item()
    return dict(initial_loss=initial, final_loss=final, closure_losses=losses,
                optimized_design=example.parameter.U().detach().tolist(), truth_design=example.truth.tolist(),
                physical_parameters=example.parameter.physical_values().detach().tolist(),
                loss_definition="1000 * mean squared observation error", target=target.tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, required=True)
    parser.add_argument("--assets", type=Path, default=ROOT/"assets")
    parser.add_argument("--output", type=Path, default=ROOT/"output/legacy-diff-examples")
    parser.add_argument("--frames", type=int)
    parser.add_argument("--resistance", type=float, default=1e8)
    parser.add_argument("--iterations", type=int, default=5)
    parser.add_argument("--fd", action="store_true")
    parser.add_argument("--skip-optimization", action="store_true")
    args = parser.parse_args()
    Logger.set_level(Logger.Level.Warn)
    run = args.output / f"{args.case}-{time.time_ns()}"
    run.mkdir(parents=True)
    example = build(args.case, run/"world", assets=args.assets, frames=args.frames, resistance=args.resistance)
    report = dict(example.metadata)
    if args.fd:
        report["finite_differences"] = check_fd(example)
    if not args.skip_optimization:
        report["optimization"] = optimize(example, args.iterations)
    report.update(completed_forward_evaluations=example.forward_calls, backward_evaluations=example.backward_calls)
    path = run/"results.json"
    path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    print(f"Results: {path}")
    if any(not item["passed"] for item in report.get("finite_differences", [])):
        return 1
    if "optimization" in report and report["optimization"]["final_loss"] >= report["optimization"]["initial_loss"]:
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
