"""Zero Young's modulus removes internal forces, not the element's mass."""
import numpy as np
import pytest
from uipc import Engine, Exception as UIPCException, Scene, World, builtin, view
from uipc.backend import BufferView
from uipc.constitution import ElasticModuli, StableNeoHookean
from uipc.diff_sim import UpdateParameterFeature
from uipc.geometry import label_surface, label_triangle_orient, tetmesh


@pytest.mark.cuda
def test_zero_stiffness_tet_retains_inertia(tmp_path):
    cfg = Scene.default_config()
    cfg["dt"] = .01
    cfg["gravity"] = [[0.], [-2.], [0.]]
    cfg["contact"]["enable"] = False
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-10
    cfg["newton"]["velocity_tol_relative"] = 0.
    points = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
    mesh = tetmesh(points, np.array([[0, 1, 2, 3]], dtype=np.int32))
    label_surface(mesh)
    label_triangle_orient(mesh)
    StableNeoHookean().apply_to(mesh, ElasticModuli.youngs_poisson(0., .25), 10.)
    view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[0] = 1
    scene = Scene(cfg)
    slot, _ = scene.objects().create("zero-stiffness").geometries().create(mesh)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    for step in (1, 2):
        world.advance()
        assert world.is_valid() and engine.frame_stats()["converged"]
        world.retrieve()
        expected = points.copy()
        expected[1:, 1] -= 2 * cfg["dt"] ** 2 * step * (step + 1) / 2
        np.testing.assert_allclose(view(slot.geometry().positions()).reshape(-1, 3),
                                   expected, atol=1e-10, rtol=0)


@pytest.mark.cuda
@pytest.mark.parametrize("initial_lambda", [0., 100.])
def test_only_unselected_snk1_elements_may_be_mass_only(tmp_path, initial_lambda):
    cfg = Scene.default_config()
    cfg["contact"]["enable"] = False
    scene = Scene(cfg)
    parameters = scene.diff_sim().parameters()
    parameters.resize(1)
    view(parameters)[:] = initial_lambda
    pts = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
    for j in range(2):
        mesh = tetmesh(pts + 2 * j, np.array([[0, 1, 2, 3]], dtype=np.int32))
        label_surface(mesh)
        label_triangle_orient(mesh)
        StableNeoHookean().apply_to(mesh, ElasticModuli.lame(0., 0.), 10.)
        if j == 1:
            mesh.tetrahedra().create("diff/lambda", 0)
        scene.objects().create(f"tet{j}").geometries().create(mesh)

    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    if initial_lambda == 0:
        with pytest.raises(UIPCException, match="Native SNK1 requires"):
            world.init(scene)
        return

    world.init(scene)
    assert world.is_valid()
    update = world.features().find(UpdateParameterFeature)
    def set_lambda(value):
        data = np.array([value])
        update.update(BufferView(data.ctypes.data, 0, 1, data.itemsize,
                                 data.itemsize, builtin.none))

    set_lambda(125.)  # The unselected mass-only neighbor remains valid.
    with pytest.raises(UIPCException, match="Native SNK1 requires"):
        set_lambda(0.)
    np.testing.assert_array_equal(view(parameters), [125.])
    world.advance()
    assert world.is_valid() and engine.frame_stats()["converged"]
