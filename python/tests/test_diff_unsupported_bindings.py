"""A valid attribute slot is not sufficient to select a physical derivative."""

import re

import numpy as np
import pytest

from conftest import skip_cuda_on_macos, skip_cuda_on_macos_reason
from uipc import Engine, Exception as UIPCException, Scene, World, view
from uipc.constitution import (
    ARAP,
    AffineBodyConstitution,
    AffineBodyShell,
    ElasticModuli,
    ElasticModuli2D,
    NeoHookeanShell,
    Particle,
    StableNeoHookean,
)
from uipc.geometry import pointcloud, tetmesh, trimesh


pytestmark = [
    pytest.mark.cuda,
    pytest.mark.skipif(skip_cuda_on_macos, reason=skip_cuda_on_macos_reason),
]


def make_scene(enable=True):
    cfg = Scene.default_config()
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["gravity"] = [[0.], [0.], [0.]]
    scene = Scene(cfg)
    if enable:
        params = scene.diff_sim().parameters()
        params.resize(1)
        view(params)[:] = [0.001]
    return scene


def make_mesh(solid=False):
    if solid:
        return tetmesh(
            np.vstack((np.zeros(3), np.eye(3))),
            np.array([[0, 1, 2, 3]], dtype=np.int32),
        )
    return trimesh(
        np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]),
        np.array([[0, 1, 2]], dtype=np.int32),
    )


def init_world(tmp_path, scene, current, rest=None):
    obj = scene.objects().create("binding fixture")
    if rest is None:
        obj.geometries().create(current)
    else:
        obj.geometries().create(current, rest)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    return engine, world


@pytest.mark.parametrize(
    "case, name, collection, side",
    [
        ("density", "diff/mass_density", "meta", "current"),
        ("wrong_constitution", "diff/kappa", "tetrahedra", "current"),
        ("rest_material", "diff/kappa", "tetrahedra", "rest"),
        ("mismatched_copy", "diff/kappa", "tetrahedra", "rest"),
        ("shared_index", "diff/thickness", "vertices", "current"),
        ("open_affine_rest", "diff/position", "vertices", "rest"),
        ("affine_velocity_homogeneous_row", "diff/velocity", "instances", "current"),
    ],
)
def test_unsupported_binding_reports_the_field_and_location(
    tmp_path, case, name, collection, side
):
    scene = make_scene()
    if case == "density":
        current = pointcloud(np.zeros((1, 3)))
        Particle().apply_to(current, 1000., .01)
        rest = current.copy()
        current.meta().create(name, 0)
    elif case == "wrong_constitution":
        current = make_mesh(solid=True)
        StableNeoHookean().apply_to(current, ElasticModuli.youngs_poisson(1e3, .3), 1000.)
        current.tetrahedra().create("kappa", 1.)
        rest = current.copy()
        current.tetrahedra().create(name, 0)
    elif case in ("rest_material", "mismatched_copy"):
        current = make_mesh(solid=True)
        ARAP().apply_to(current, 100., 1000.)
        rest = current.copy()
        if case == "mismatched_copy":
            scene.diff_sim().parameters().resize(2, 1.)
            current.tetrahedra().create(name, 0)
            rest.tetrahedra().create(name, 1)
        else:
            rest.tetrahedra().create(name, 0)
    elif case == "shared_index":
        current = make_mesh()
        NeoHookeanShell().apply_to(
            current, ElasticModuli2D.youngs_poisson(1e3, .3), 100., .01
        )
        rest = current.copy()
        # A valid lambda binding does not justify another binding of the
        # same design variable to an unimplemented thickness derivative.
        current.triangles().create("diff/lambda", 0)
        current.vertices().create(name, 0)
    elif case == "open_affine_rest":
        current = make_mesh()
        AffineBodyShell().apply_to(current, 1e3, 1000., .01)
        rest = current.copy()
        selected = rest.vertices().create(name, np.full(3, -1, dtype=np.int32))
        view(selected).reshape(-1, 3)[2, 1] = 0
    else:
        current = make_mesh(solid=True)
        AffineBodyConstitution().apply_to(current, 1e3, 1000.)
        rest = current.copy()
        indices = np.full((4, 4), -1, dtype=np.int32)
        indices[3, 0] = 0
        current.instances().create(name, indices)

    with pytest.raises(UIPCException, match="Unsupported differentiable binding") as error:
        init_world(tmp_path, scene, current, rest)
    message = str(error.value)
    assert name in message
    assert collection in message
    assert re.search(rf"geometry.*\b{side}\b", message, flags=re.IGNORECASE)


def test_unsupported_contact_table_binding(tmp_path):
    scene = make_scene()
    rows = scene.contact_tabular().contact_models()
    rows.create("custom_scale", 1.)
    rows.create("diff/custom_scale", 0)
    mesh = pointcloud(np.zeros((1, 3)))
    Particle().apply_to(mesh, 1000., .01)
    with pytest.raises(UIPCException, match="Unsupported differentiable binding.*diff/custom_scale.*contact table"):
        init_world(tmp_path, scene, mesh)


@pytest.mark.parametrize("enable", [False, True], ids=["ordinary-forward", "diff-active"])
def test_unselected_fields_do_not_disable_a_world(tmp_path, enable):
    scene = make_scene(enable)
    current = pointcloud(np.zeros((1, 3)))
    Particle().apply_to(current, 1000., .01)
    rest = current.copy()
    current.meta().create("diff/mass_density", -1 if enable else 0)
    current.vertices().create("mass", 1.)
    if enable:
        # Explicit mass is supported. A neighboring unselected field is not
        # a request to differentiate density.
        current.vertices().create("diff/mass", 0)
    engine, world = init_world(tmp_path, scene, current, rest)
    assert world.is_valid()
    assert (world.features().find("diff_sim/adjoint_method") is not None) == enable
    world.advance()
    assert world.is_valid() and engine.frame_stats()["converged"]


def test_valid_default_rest_copy_does_not_duplicate_an_error(tmp_path):
    scene = make_scene()
    current = make_mesh(solid=True)
    ARAP().apply_to(current, 100., 1000.)
    current.tetrahedra().create("diff/kappa", 0)
    engine, world = init_world(tmp_path, scene, current)
    assert world.is_valid()
    world.advance()
    assert world.is_valid() and engine.frame_stats()["converged"]


def test_external_articulation_constraint_rejected_under_diff_sim(tmp_path):
    from uipc.constitution import AffineBodyRevoluteJoint, ExternalArticulationConstraint
    from uipc.geometry import label_surface, label_triangle_orient

    scene = make_scene(enable=True)
    left = make_mesh(solid=True)
    right = make_mesh(solid=True)
    for mesh in (left, right):
        label_surface(mesh)
        label_triangle_orient(mesh)
        AffineBodyConstitution().apply_to(mesh, 1e6, 1000.)
    left_slot, _ = scene.objects().create("left").geometries().create(left)
    right_slot, _ = scene.objects().create("right").geometries().create(right)

    joint_mesh = AffineBodyRevoluteJoint().create_geometry(
        np.array([[0., 0., 0.]], dtype=np.float64),
        np.array([[0., 0., 1.]], dtype=np.float64),
        [left_slot],
        np.array([0], dtype=np.int32),
        [right_slot],
        np.array([0], dtype=np.int32),
        np.array([100.], dtype=np.float64),
    )
    joint_slot, _ = scene.objects().create("joint").geometries().create(joint_mesh)

    art_geo = ExternalArticulationConstraint().create_geometry(
        [joint_slot], np.array([0], dtype=np.int32)
    )
    view(art_geo["joint_joint"].find("mass"))[:] = 64.0
    art_obj = scene.objects().create("articulation")
    art_obj.geometries().create(art_geo)
    scene.animator().insert(art_obj, lambda info: None)

    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert not world.is_valid()
    assert "ExternalArticulationConstraint" in str(engine.status().to_json())
