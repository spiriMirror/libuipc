"""Regression tests for CUDA device selection fallback and adjoint solver initial-measure guard."""
import numpy as np
import pytest

from uipc import Engine, Exception as UIPCException, Logger, Scene, World, builtin, view
from uipc.backend import BufferView
from uipc.constitution import ElasticModuli2D, NeoHookeanShell
from uipc.diff_sim import AdjointMethodFeature, EnableGradFeature, UpdateParameterFeature
from uipc.geometry import label_surface, trimesh

pytestmark = pytest.mark.cuda


def _np_view(arr: np.ndarray) -> BufferView:
    assert arr.flags["C_CONTIGUOUS"]
    return BufferView(
        handle=arr.ctypes.data,
        element_offset=0,
        element_count=arr.size,
        element_size=arr.itemsize,
        element_stride=arr.itemsize,
        backend_name=builtin.none,
    )


@pytest.mark.parametrize("device_id", [0, -1, 9999])
def test_cuda_engine_invalid_device_falls_back_to_zero(tmp_path, device_id):
    Logger.set_level(Logger.Level.Warn)
    cfg = Engine.default_config()
    cfg["gpu"]["device"] = device_id
    engine = Engine("cuda", str(tmp_path / f"dev_{device_id}"), cfg)
    assert not engine.status().has_error()


@pytest.mark.parametrize("solver,graph_mode", [
    ("fused_pcg", 0),
    ("fused_pcg", 1),
    ("fused_pcg", 2),
    ("linear_pcg", 0),
])
def test_adjoint_negative_initial_preconditioned_residual_throws_cleanly(tmp_path, solver, graph_mode):
    """Exact compressed saddle point yields an indefinite diagonal preconditioner (rz0 < 0).

    Verifies that all solver paths reject it with a clean C++ exception rather than
    trapping inside a CUDA kernel or poisoning the CUDA context for subsequent solves.
    """
    Logger.set_level(Logger.Level.Warn)
    ws = tmp_path / f"{solver}_m{graph_mode}"
    ws.mkdir(parents=True, exist_ok=True)
    cfg = Scene.default_config()
    cfg["dt"] = 1.0
    cfg["gravity"] = [[0.0], [0.0], [0.0]]
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-10
    cfg["newton"]["velocity_tol_relative"] = 0.0
    cfg["linear_system"]["solver"] = solver
    cfg["linear_system"]["tol_rate"] = 1e-12
    cfg["linear_system"]["use_cuda_graph"] = graph_mode
    cfg["diff_sim"]["linear_system"]["tol_rate"] = 1e-12
    cfg["diff_sim"]["linear_system"]["use_cuda_graph"] = graph_mode

    scene = Scene(cfg)
    parms = scene.diff_sim().parameters()
    parms.resize(1)
    view(parms)[0] = 0.0

    rv = np.array([
        [-1.0, 0.0, -1.0],
        [1.0, 0.0, -1.0],
        [1.0, 0.0, 1.0],
        [-1.0, 0.0, 1.0],
        [0.0, 0.0, 0.0],
    ], dtype=np.float64)
    rt = np.array([[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]], dtype=np.int32)
    mesh = trimesh(rv, rt)
    label_surface(mesh)
    NeoHookeanShell().apply_to(mesh, ElasticModuli2D.youngs_poisson(1e5, 0.3), 100.0, 0.002)
    view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:] = [1, 1, 1, 1, 0]
    rest = mesh.copy()
    view(mesh.positions()).reshape(-1, 3)[:, [0, 2]] *= 0.5
    dv = mesh.vertices().create("diff/velocity", -np.ones(3, dtype=np.int32))
    view(dv).reshape(-1, 3)[4, 1] = 0
    slot, _ = scene.objects().create("diamond").geometries().create(mesh, rest)

    engine = Engine("cuda", str(ws))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    world.dump()

    rec = world.features().find(EnableGradFeature)
    adj = world.features().find(AdjointMethodFeature)
    upd = world.features().find(UpdateParameterFeature)
    off = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])
    sel = np.array([off + 4 * 3 + 1], dtype=np.int32)

    rec.with_grad()
    world.advance()
    assert world.is_valid() and engine.frame_stats()["converged"]
    adj.select_dofs(1, _np_view(sel))
    out = np.empty(1, dtype=np.float64)
    adj.receive_dofs(_np_view(out))

    seed = np.array([1.0], dtype=np.float64)
    grad = np.zeros(1, dtype=np.float64)
    with pytest.raises(UIPCException, match="Invalid initial preconditioned adjoint residual"):
        adj.compute_dLdP(_np_view(grad), _np_view(seed))

    # Context remains healthy: recovering frame 0 and running another forward step succeeds.
    world.recover(0)
    upd.update(_np_view(np.array([0.0], dtype=np.float64)))
    rec.no_grad()
    world.advance()
    assert world.is_valid()
