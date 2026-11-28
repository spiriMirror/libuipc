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
