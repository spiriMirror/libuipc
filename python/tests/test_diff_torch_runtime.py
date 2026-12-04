"""Native CUDA trajectories through the public PyTorch parameter/output maps."""
import numpy as np
import pytest

torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, Exception as UIPCException, builtin, view
from uipc.constitution import Particle
from uipc.geometry import pointcloud
from uipc.torch import DiffSimParameter, DiffSimModule, DiffSimLR

pytestmark = pytest.mark.cuda


def particle_module(tmp_path, frames, dynamic=1, max_iter=1024):
    config = Scene.default_config()
    config["contact"]["enable"] = False
    config["sanity_check"]["enable"] = False
    config["gravity"] = [[0.0], [0.0], [0.0]]
    config["dt"] = 0.02
    config["linear_system"]["tol_rate"] = 1e-12
    config["newton"]["semi_implicit"]["enable"] = 0
    config["newton"]["max_iter"] = max_iter
    scene = Scene(config)
    parameter = DiffSimParameter(scene, 2, lambda u: torch.exp(u))
    mesh = pointcloud(np.array([[1.0, 0.0, 0.0]], dtype=np.float64))
    Particle().apply_to(mesh, 1000.0, 0.01)
    view(mesh.vertices().find(builtin.is_dynamic))[:] = dynamic
    rest = mesh.copy()
    mesh.vertices().create("diff/position", np.array([0, -1, -1], dtype=np.int32))
    mesh.vertices().create("diff/velocity", np.array([1, -1, -1], dtype=np.int32))
    geometry, _ = scene.objects().create("particle").geometries().create(mesh, rest)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(geometry.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])
    module = DiffSimModule(
        world, frames, parameter,
        lambda _: torch.tensor([offset, offset], dtype=torch.int64)[::2],
    )
    return engine, world, parameter, module


@pytest.mark.parametrize("frames", [1, 2, 3])
@pytest.mark.parametrize("dynamic", [0, 1])
def test_parameter_maps_and_first_frames(tmp_path, frames, dynamic):
    engine, world, parameter, module = particle_module(tmp_path, frames, dynamic)
    values = module()
    times = torch.arange(1, frames + 1, dtype=torch.float64)
    torch.testing.assert_close(values, 1 + dynamic * 0.02 * times, atol=1e-10, rtol=1e-10)
    version = module._adjoint_method.trajectory_version()
    # Expanded sum seeds have stride zero. Explicit backward seeds may also be
    # noncontiguous. Both cross the native API with valid, retained storage.
    weights = torch.arange(1, 2 * frames + 1, dtype=torch.float64)[::2]
    values.backward(weights, retain_graph=True)
    expected = torch.tensor([weights.sum(), dynamic * 0.02 * (times * weights).sum()], dtype=torch.float64)
    torch.testing.assert_close(parameter.U().grad, expected, atol=1e-9, rtol=1e-9)
    assert module._adjoint_method.trajectory_version() == version
    assert world.frame() == frames
    parameter.U().grad = None
    values.sum().backward()
    expected = torch.tensor([float(frames), dynamic * 0.02 * times.sum()], dtype=torch.float64)
    torch.testing.assert_close(parameter.U().grad, expected, atol=1e-9, rtol=1e-9)
    analytical = parameter.U().grad.clone()
    for axis in range(2):
        for h in (1e-4, 3e-5):
            samples = []
            for value in (-h, h):
                with torch.no_grad():
                    parameter.U().zero_()
                    parameter.U()[axis] = value
                    samples.append(module().sum().item())
            assert abs((samples[1] - samples[0]) / (2 * h) - analytical[axis].item()) < 1e-7


def test_old_outputs_cannot_read_a_new_native_trajectory(tmp_path):
    engine, world, parameter, module = particle_module(tmp_path, 2)
    old = module()
    module()
    with pytest.raises(RuntimeError, match="trajectory has been replaced"):
        old.sum().backward()
    current = module()
    # A native forward outside the module must also invalidate the output.
    world.advance()
    with pytest.raises(RuntimeError, match="trajectory has been replaced"):
        current.sum().backward()


def test_foreign_scene_with_matching_parameter_count_is_rejected(tmp_path):
    _, world, parameter, module = particle_module(tmp_path, 1)
    foreign_scene = Scene(Scene.default_config())
    foreign = DiffSimParameter(foreign_scene, 2)
    with torch.no_grad():
        foreign.U().fill_(9.0)
    assert world.has_scene(parameter._scene) and not world.has_scene(foreign_scene)
    before = np.array(view(parameter._scene.diff_sim().parameters()), copy=True)
    with pytest.raises(ValueError, match="parameter's scene"):
        DiffSimModule(world, 1, foreign, lambda _: None)
    assert foreign._world is None
    np.testing.assert_array_equal(view(parameter._scene.diff_sim().parameters()), before)
    module().sum().backward()
    torch.testing.assert_close(parameter.U().grad, torch.tensor([1.0, 0.02], dtype=torch.float64))


def test_missing_initial_checkpoint_rejects_forward_and_optimizer_at_frame_zero(tmp_path):
    engine, world, parameter, module = particle_module(tmp_path, 2)
    optimizer = torch.optim.SGD(module.parameters(), lr=0.1)
    scheduler = DiffSimLR(module, optimizer)
    original = parameter.U().detach().clone()
    parameters = parameter._scene.diff_sim().parameters()
    physical = np.array(view(parameters), copy=True)
    # The engine's frame number is still zero when loading this payload fails.
    payload, = (p for p in tmp_path.rglob("q_v.0") if "finite_element_method" in str(p))
    unavailable = payload.with_suffix(".unavailable")
    payload.rename(unavailable)
    try:
        with pytest.raises(RuntimeError, match="recover.*checkpoint"):
            module()
        parameter.U().grad = torch.ones_like(parameter.U())
        with pytest.raises(RuntimeError, match="recover.*checkpoint"):
            optimizer.step()
        assert world.is_valid() and world.frame() == 0
        torch.testing.assert_close(parameter.U(), original)
        np.testing.assert_array_equal(view(parameters), physical)
    finally:
        unavailable.rename(payload)
        scheduler._hook.remove()
    optimizer.zero_grad()
    module().sum().backward()
    torch.testing.assert_close(parameter.U().grad, torch.tensor([2.0, 0.06], dtype=torch.float64))


def test_rejected_sync_before_frame_zero_keeps_valid_gradient(tmp_path):
    engine, world, parameter, module = particle_module(tmp_path, 2)
    output = module()
    version = module._adjoint_method.trajectory_version()
    with pytest.raises(UIPCException, match="Recover frame 0"):
        parameter.sync()
    assert world.frame() == 2
    assert version == module._adjoint_method.trajectory_version()
    output.sum().backward()
    torch.testing.assert_close(parameter.U().grad, torch.tensor([2.0, 0.06], dtype=torch.float64))


def test_nonconverged_forward_cannot_silently_produce_an_adjoint(tmp_path):
    engine, world, parameter, module = particle_module(tmp_path, 1, max_iter=1)
    output = module()
    assert not engine.frame_stats()["converged"]
    with pytest.raises(UIPCException, match="converged recorded trajectory"):
        output.sum().backward()


def test_repeated_optimization_updates_use_new_gradients(tmp_path):
    engine, world, parameter, module = particle_module(tmp_path, 3)
    optimizer = torch.optim.SGD(module.parameters(), lr=0.1)
    scheduler = DiffSimLR(module, optimizer)
    losses = []
    for _ in range(10):
        optimizer.zero_grad()
        output = module()
        loss = (output[-1] - 0.25).square()
        loss.backward()
        assert torch.isfinite(parameter.U().grad).all()
        losses.append(loss.item())
        optimizer.step()
    assert losses[-1] < 0.2 * losses[0]


@pytest.mark.skipif(not torch.cuda.is_available(), reason="CUDA PyTorch is unavailable")
def test_cuda_loss_and_parameter_map_with_native_gpu_simulation(tmp_path):
    engine, world, parameter, module = particle_module(tmp_path, 3)
    module.to("cuda")
    output = module()
    assert output.is_cuda
    output.sum().backward()
    torch.testing.assert_close(
        parameter.U().grad,
        torch.tensor([3.0, 0.12], dtype=torch.float64, device="cuda"),
        atol=1e-9, rtol=1e-9,
    )


def test_diff_sim_lr_tracks_external_u_mutation_and_close(tmp_path):
    engine, world, parameter, module = particle_module(tmp_path, 2)
    optimizer = torch.optim.SGD(module.parameters(), lr=0.1)
    scheduler = DiffSimLR(module, optimizer)

    # Externally warm-start U after DiffSimLR construction, then run forward.
    warm_start = torch.tensor([0.5, -0.25], dtype=torch.float64)
    with torch.no_grad():
        module.U.copy_(warm_start)
    module().sum().backward()

    # A failing optimizer step must roll back to the warm-started U, not the stale initial U.
    parameter.U().grad = torch.tensor([float("nan"), 0.0], dtype=torch.float64)
    with pytest.raises(RuntimeError, match="No feasible mapped parameter update"):
        optimizer.step()
    torch.testing.assert_close(module.U, warm_start)

    # A valid step advances from the warm-started U.
    parameter.U().grad = torch.tensor([0.1, 0.1], dtype=torch.float64)
    optimizer.step()
    expected = warm_start - 0.1 * torch.tensor([0.1, 0.1], dtype=torch.float64)
    torch.testing.assert_close(module.U, expected)

    # Advance to frame 2, close the scheduler (idempotently), and verify the hook is detached.
    module()
    assert world.frame() == 2
    scheduler.close()
    scheduler.close()
    parameter.U().grad = torch.tensor([0.1, 0.1], dtype=torch.float64)
    optimizer.step()
    assert world.frame() == 2
    torch.testing.assert_close(
        module.U,
        expected - 0.1 * torch.tensor([0.1, 0.1], dtype=torch.float64),
    )
