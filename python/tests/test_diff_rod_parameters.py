"""Check rod gradients against freshly assembled, forward-only references."""
import numpy as np
import pytest

torch = pytest.importorskip("torch")

from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import HookeanSpring, KirchhoffRodBending
from uipc.geometry import label_surface, linemesh
from uipc.torch import DiffSimModule, DiffSimParameter


pytestmark = pytest.mark.cuda


@pytest.mark.parametrize("explicit_mass", [False, True])
def test_initial_rest_broadcast_matches_spring_mass_and_gradient(tmp_path, explicit_mass):
    from uipc.diff_sim import AdjointMethodFeature, EnableGradFeature
    from uipc.torch.diff_sim_module import BufferUtils

    cfg = Scene.default_config()
    cfg["contact"]["enable"] = False
    cfg["gravity"] = [[0.], [0.], [0.]]
    cfg["dt"] = .1
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-10
    cfg["newton"]["velocity_tol_relative"] = 0.
    cfg["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(cfg)
    parameters = scene.diff_sim().parameters()
    parameters.resize(1)
    view(parameters)[:] = 2.
    mesh = linemesh(np.array([[0., 0., 0.], [1., 0., 0.]]), np.array([[0, 1]], np.int32))
    label_surface(mesh)
    HookeanSpring().apply_to(mesh, 100., 10., .1)
    view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[0] = 1
    if explicit_mass:
        mesh.vertices().create("mass", 5. * np.pi * .1**2)
    rest = mesh.copy()
    ids = rest.vertices().create("diff/position", np.full(3, -1, np.int32))
    view(ids).reshape(-1, 3)[1, 0] = 0
    slot, _ = scene.objects().create("spring").geometries().create(mesh, rest)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    # Native initialization must work before any explicit parameter update.
    world.features().find(EnableGradFeature).with_grad()
    world.advance()
    assert world.is_valid() and engine.frame_stats()["converged"]
    offset = int(view(slot.geometry().meta().find(builtin.dof_offset)).item())
    adjoint = world.features().find(AdjointMethodFeature)
    indices = torch.tensor([offset + 3], dtype=torch.int32)
    buf = BufferUtils.tensor2bufferview
    adjoint.select_dofs(1, buf(indices))
    x = torch.empty(1, dtype=torch.float64)
    gradient, seed = torch.empty_like(x), torch.ones_like(x)
    adjoint.receive_dofs(buf(x))
    adjoint.compute_dLdP(buf(gradient), buf(seed))
    # For rest length L the equation is m/A * (x-1) + x/L - 1 = 0.
    # m/A = 5L for density-derived masses, or 5 for a fixed explicit mass.
    assert x.item() == pytest.approx(12 / 11 if explicit_mass else 22 / 21, abs=1e-10)
    assert gradient.item() == pytest.approx(6 / 121 if explicit_mass else 1 / 441, abs=1e-9)


def measure(path, value, mode, fixed_mass, derivative, proposals=()):
    use_bending = mode != "spring-rest"
    rest_design = mode != "bending-stiffness"
    rests = np.array([[0., 0., 0.], [0.9, 0.06, 0.], [2.0, 0., 0.]])
    if rest_design:
        rests[1, 1] = value
    edges = np.array([[0, 1], [1, 2]], dtype=np.int32)
    stiffness = 2000. if rest_design else value

    def make_mesh(points):
        result = linemesh(points, edges)
        label_surface(result)
        HookeanSpring().apply_to(result, 150., 20., 0.15)
        if use_bending:
            KirchhoffRodBending().apply_to(result, stiffness)
        if fixed_mass:
            view(result.vertices().create("mass", 0.2)).reshape(-1)[:] = [0.2, 0.8, 0.25]
        return result

    cfg = Scene.default_config()
    cfg["contact"]["enable"] = False
    cfg["dt"] = 0.03
    cfg["gravity"] = [[1.], [-3.], [0.2]]
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-9
    cfg["newton"]["velocity_tol_relative"] = 0.
    cfg["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(cfg)
    current = make_mesh(np.array([[0., 0., 0.], [0.94, 0.31, 0.07], [2.0, 0., 0.]]))
    rest = make_mesh(rests)
    view(current.vertices().find(builtin.is_fixed)).reshape(-1)[:] = [1, 0, 1]
    parameter = None
    if derivative:
        parameter = DiffSimParameter(scene, 1)
        with torch.no_grad():
            parameter.U().fill_(value)
        parameter.sync()
        if rest_design:
            attr = rest.vertices().create("diff/position", np.full(3, -1, dtype=np.int32))
            view(attr).reshape(-1, 3)[1, 1] = 0
        else:
            attr = current.vertices().create("diff/bending_stiffness", -1)
            view(attr).reshape(-1)[1] = 0
    slot, _ = scene.objects().create(mode).geometries().create(current, rest)
    engine = Engine("cuda", str(path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    if not derivative:
        for _ in range(3):
            world.advance()
            assert engine.frame_stats()["converged"]
        world.retrieve()
        return float(view(slot.geometry().positions()).reshape(-1, 3)[1, 1])

    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())

    def select(info):
        assert engine.frame_stats()["converged"]
        return torch.tensor([offset + 4], dtype=torch.int32) if info.frame() == 3 else None

    rollout = DiffSimModule(world, 3, parameter, select)
    loss = rollout().sum()
    loss.backward()
    updated = []
    with torch.no_grad():
        for candidate in proposals:
            parameter.U().fill_(candidate)
            updated.append(rollout().item())
    return loss.item(), parameter.U().grad.item(), updated


@pytest.mark.parametrize("mode,fixed_mass", [
    ("spring-rest", False), ("spring-rest", True),
    ("bending-rest", False), ("bending-stiffness", False),
])
def test_rod_parameters(tmp_path, mode, fixed_mass):
    value = 2000. if mode == "bending-stiffness" else 0.06
    steps = [rel_step * max(abs(value), 1.) for rel_step in (1e-4, 3e-5)]
    proposals = [value + sign * h for h in steps for sign in (1., -1.)]
    loss, gradient, updated = measure(tmp_path / "adjoint", value, mode, fixed_mass,
                                      True, proposals)
    fresh = measure(tmp_path / "fresh", value, mode, fixed_mass, False)
    assert loss == pytest.approx(fresh, abs=1e-10)
    for i, h in enumerate(steps):
        plus = measure(tmp_path / f"plus{i}", value + h, mode, fixed_mass, False)
        minus = measure(tmp_path / f"minus{i}", value - h, mode, fixed_mass, False)
        np.testing.assert_allclose(updated[2*i:2*i+2], [plus, minus], rtol=0, atol=1e-10)
        fd = (plus - minus) / (2. * h)
        assert abs(fd) > 1e-8, (mode, fd)
        assert gradient == pytest.approx(fd, abs=1e-9, rel=3e-5)


def test_hookean_spring_negative_kappa_rejected_and_rolled_back(tmp_path):
    from uipc import Exception as UIPCException

    def build_scene(kappa_value):
        cfg = Scene.default_config()
        cfg["contact"]["enable"] = False
        cfg["dt"] = 0.03
        cfg["gravity"] = [[0.], [-3.], [0.]]
        cfg["newton"]["semi_implicit"]["enable"] = 0
        cfg["newton"]["velocity_tol"] = 1e-9
        cfg["newton"]["velocity_tol_relative"] = 0.
        cfg["linear_system"]["tol_rate"] = 1e-12
        scene = Scene(cfg)
        parameter = DiffSimParameter(scene, 1)
        with torch.no_grad():
            parameter.U().fill_(kappa_value)
        parameter.sync()
        mesh = linemesh(
            np.array([[0., 0., 0.], [0.94, 0.31, 0.07], [2.0, 0., 0.]]),
            np.array([[0, 1], [1, 2]], dtype=np.int32),
        )
        label_surface(mesh)
        HookeanSpring().apply_to(mesh, 150., 20., 0.15)
        view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:] = [1, 0, 1]
        rest = mesh.copy()
        mesh.edges().create("diff/kappa", 0)
        slot, _ = scene.objects().create("rod").geometries().create(mesh, rest)
        return scene, parameter, slot

    bad_scene, _, _ = build_scene(-10.0)
    bad_world = World(Engine("cuda", str(tmp_path / "init_fail")))
    with pytest.raises(UIPCException, match="nonnegative"):
        bad_world.init(bad_scene)

    scene, parameter, slot = build_scene(150.0)
    engine = Engine("cuda", str(tmp_path / "rollback"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())
    module = DiffSimModule(
        world, 1, parameter,
        lambda _: torch.tensor([offset + 4], dtype=torch.int32),
    )
    with torch.no_grad():
        parameter.U().fill_(-10.0)
    with pytest.raises(UIPCException, match="nonnegative"):
        parameter.sync()
    assert float(view(scene.diff_sim().parameters())[0]) == pytest.approx(150.0)
    with torch.no_grad():
        parameter.U().fill_(150.0)
    module().sum().backward()
    assert torch.isfinite(parameter.U().grad).all()
