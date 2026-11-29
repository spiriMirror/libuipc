"""Differentiate hinge material and rest geometry through plastic yielding."""

import numpy as np
import pytest

torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import (
    ElasticModuli2D,
    LinearElasticShell,
    StrainPlasticDiscreteShellBending,
    StressPlasticDiscreteShellBending,
)
from uipc.geometry import trimesh
from uipc.torch import DiffSimModule, DiffSimParameter

from conftest import skip_cuda_on_macos, skip_cuda_on_macos_reason

pytestmark = [
    pytest.mark.cuda,
    pytest.mark.skipif(skip_cuda_on_macos, reason=skip_cuda_on_macos_reason),
]


@pytest.mark.parametrize("stress", [False, True], ids=["strain", "stress"])
def test_plastic_material_rest_and_history_pullbacks(tmp_path, stress):
    config = Scene.default_config()
    config["contact"]["enable"] = False
    config["sanity_check"]["enable"] = False
    config["dt"] = 0.05
    config["gravity"] = [[0.0], [0.0], [0.2]]
    config["newton"]["semi_implicit"]["enable"] = 0
    config["newton"]["velocity_tol_relative"] = 0
    config["newton"]["velocity_tol"] = 1e-10
    config["linear_system"]["tol_rate"] = 1e-12
    shape = np.array([[0.1, 1.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.2, -1.0, 0.0]])
    stiffness, initial_yield, hardening = (1.5, 0.65, 0.6) if stress else (1.5, 0.1, 0.02)
    materials = torch.tensor([stiffness, initial_yield, hardening], dtype=torch.float64)
    scene = Scene(config)
    parm = DiffSimParameter(scene, 4, lambda u: torch.cat((materials * u[:3].exp(), u[3:])))
    mesh = trimesh(shape, np.array([[0, 1, 2], [3, 2, 1]], dtype=np.int32))
    LinearElasticShell().apply_to(mesh, ElasticModuli2D.youngs_poisson(15, 0.3), 15.0, 0.1)
    model = StressPlasticDiscreteShellBending() if stress else StrainPlasticDiscreteShellBending()
    model.apply_to(mesh, stiffness, initial_yield, hardening)
    view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:] = [1, 1, 1, 0]
    rest = mesh.copy()
    view(mesh.positions()).reshape(-1, 3)[3, 2] = 0.42
    view(mesh.vertices().find(builtin.velocity)).reshape(-1, 3)[3, 2] = 2.0
    edges = np.asarray(view(mesh.edges().topo())).reshape(-1, 2)
    hinge = int(np.flatnonzero(np.all(np.sort(edges, axis=1) == [1, 2], axis=1)).item())
    y_name = "bending_yield_stress" if stress else "bending_yield_threshold"
    for axis, attr in enumerate(("bending_stiffness", y_name, "bending_hardening_modulus")):
        indices = mesh.edges().create("diff/" + attr, -1)
        view(indices)[hinge] = axis
    indices = rest.vertices().create("diff/position", -np.ones(3, dtype=np.int32))
    view(indices).reshape(-1, 3)[0, 2] = 3
    slot, _ = scene.objects().create("plastic hinge").geometries().create(mesh, rest)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())

    def select(_):
        assert engine.frame_stats()["converged"]
        return torch.tensor([offset + 11], dtype=torch.int32)

    module = DiffSimModule(world, 5, parm, select)
    states = module()
    states[-1].backward(retain_graph=True)
    gradient = parm.U().grad.detach().clone()
    parm.U().grad = None
    (2 * states[-1]).backward()
    torch.testing.assert_close(parm.U().grad, 2 * gradient, rtol=1e-10, atol=1e-11)
    assert states[-1] > states[0]
    for axis in range(4):
        for h in (1e-4, 3e-5):
            with torch.no_grad():
                parm.U().zero_()
                parm.U()[axis] = -h
                minus = module()[-1].item()
                parm.U()[axis] = h
                plus = module()[-1].item()
            fd = (plus - minus) / (2 * h)
            # Nonzero gradients for yield and hardening ensure this actually
            # exercises the internal-state chain, not just an elastic hinge.
            assert abs(fd) > 1e-7, (stress, axis, fd)
            assert gradient[axis].item() == pytest.approx(fd, abs=3e-8, rel=5e-5)
