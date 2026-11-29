"""Differentiate two particle positions with respect to one initial-velocity design."""

from tempfile import TemporaryDirectory

import numpy as np
import torch
from uipc import Engine, Logger, Scene, World, builtin, view
from uipc.constitution import Particle
from uipc.geometry import pointcloud
from uipc.torch import DiffSimLR, DiffSimModule, DiffSimParameter


def fit_velocity(workspace):
    config = Scene.default_config()
    config["dt"] = 0.1
    config["gravity"] = [[0.0], [0.0], [0.0]]
    config["contact"]["enable"] = False
    config["newton"]["semi_implicit"]["enable"] = 0
    config["newton"]["velocity_tol"] = 1e-9
    scene = Scene(config)

    # U has one trainable entry. P[0] = 2 * U[0] is the physical x velocity.
    parameter = DiffSimParameter(scene, 1, u2p=lambda u: 2.0 * u)
    with torch.no_grad():
        parameter.U().fill_(1.0)
    parameter.sync()

    mesh = pointcloud(np.zeros((1, 3), dtype=np.float64))
    Particle().apply_to(mesh, 1000.0, 0.001)
    mesh.vertices().create("mass", 1.0)
    mesh.vertices().create("diff/velocity", np.array([0, -1, -1], dtype=np.int32))
    slot, _ = scene.objects().create("particle").geometries().create(mesh)
    engine = Engine("cuda", workspace)
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    # Read the global x DoF after initialization. Select it at both frames.
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())

    def select(info):
        if not engine.frame_stats()["converged"]:
            raise RuntimeError(f"Forward frame {info.frame()} did not converge")
        return torch.tensor([offset], dtype=torch.int32)

    model = DiffSimModule(world, end_frame=2, parm=parameter, dof_select=select)
    optimizer = torch.optim.SGD(model.parameters(), lr=1.0)
    feasibility = DiffSimLR(model, optimizer)

    optimizer.zero_grad()
    positions = model()
    loss = 0.5 * (positions[-1] - 0.6).square()
    loss.backward()
    grad = parameter.U().grad.item()
    torch.testing.assert_close(positions, positions.new_tensor([0.2, 0.4]))
    assert abs(grad + 0.08) < 1e-8

    optimizer.step()  # DiffSimLR checks the proposed physical parameters here.
    with torch.no_grad():
        updated = model()
    torch.testing.assert_close(updated[-1], updated.new_tensor(0.432))
    print(f"x = {positions.detach().tolist()}, dL/dU = {grad:.6f}")
    print(f"Updated terminal x = {updated[-1].item():.6f}")


if __name__ == "__main__":
    Logger.set_level(Logger.Level.Warn)
    with TemporaryDirectory(prefix="uipc-diff-") as workspace:
        fit_velocity(workspace)
