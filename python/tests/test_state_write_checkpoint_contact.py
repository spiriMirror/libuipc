"""Collision geometry follows external state writes through checkpoint recovery."""

import json

import numpy as np
import pytest

from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import AffineBodyConstitution, Particle
from uipc.core import AffineBodyStateAccessorFeature, ContactSystemFeature, FiniteElementStateAccessorFeature
from uipc.geometry import Geometry, ground, label_surface, label_triangle_orient, pointcloud, tetmesh

pytestmark = pytest.mark.cuda


def contact_world(workspace, kind, integrator):
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["integrator"]["type"] = integrator
    cfg["contact"]["d_hat"] = 0.01
    cfg["contact"]["d_hat_relative"] = 0.0
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-8
    cfg["gravity"] = [[0.0], [-9.8], [0.0]]
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.2, 1e5)
    if kind == "fem":
        mesh = pointcloud(np.array([[0., 0.007, 0.]]))
        label_surface(mesh)
        Particle().apply_to(mesh, 1000., 0.001)
        mesh.vertices().create("mass", 1.0)
        view(mesh.vertices().find(builtin.velocity)).reshape(-1, 3)[0, 0] = 0.3
    else:
        points = 0.05 * np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
        mesh = tetmesh(points, np.array([[0, 1, 2, 3]], dtype=np.int32))
        label_surface(mesh)
        label_triangle_orient(mesh)
        AffineBodyConstitution().apply_to(mesh, 1e6, 1000.)
        view(mesh.transforms())[0, 1, 3] = 0.007
        view(mesh.instances().find(builtin.velocity))[0, 0, 3] = 0.3
    scene.objects().create("body").geometries().create(mesh)
    scene.objects().create("floor").geometries().create(ground(0.0))
    engine = Engine("cuda", str(workspace))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    return engine, world, scene


def state(world, kind):
    affine = kind == "affine"
    feature = world.features().find(AffineBodyStateAccessorFeature if affine
                                    else FiniteElementStateAccessorFeature)
    state = feature.create_geometry()
    attrs = state.instances() if affine else state.vertices()
    pos = attrs.create(builtin.transform if affine else builtin.position,
                       np.eye(4) if affine else np.zeros(3))
    vel = attrs.create(builtin.velocity, np.zeros((4, 4)) if affine else np.zeros(3))
    feature.copy_to(state)
    return feature, state, view(pos), view(vel)


def plane_contacts(world, term="PH+N"):
    geom = Geometry()
    world.features().find(ContactSystemFeature).contact_energy(term, geom)
    return geom.instances().size()


@pytest.mark.parametrize("kind", ["fem", "affine"])
@pytest.mark.parametrize("integrator", ["bdf1", "bdf2"])
def test_fresh_world_preserves_pending_collision_refresh(tmp_path, kind, integrator):
    engine, world, scene = contact_world(tmp_path, kind, integrator)
    world.advance()
    assert engine.frame_stats()["converged"] and plane_contacts(world) > 0
    feature, geo, position, velocity = state(world, kind)
    if kind == "affine":
        position[0, 1, 3] += 0.25
    else:
        position.reshape(-1, 3)[0, 1] += 0.25
    velocity[:] = 0
    feature.copy_from(geo)
    assert world.dump()
    world.advance()
    assert engine.frame_stats()["converged"] and plane_contacts(world) == 0
    assert plane_contacts(world, "PH+F") == 0
    _, original, ref_position, ref_velocity = state(world, kind)
    engine2, loaded, scene2 = contact_world(tmp_path, kind, integrator)
    assert loaded.recover(1)
    loaded.advance()
    assert engine2.frame_stats()["converged"] and plane_contacts(loaded) == 0
    assert plane_contacts(loaded, "PH+F") == 0
    _, fresh, fresh_position, fresh_velocity = state(loaded, kind)
    np.testing.assert_allclose(fresh_position, ref_position, rtol=1e-7, atol=1e-9)
    np.testing.assert_allclose(fresh_velocity, ref_velocity, rtol=1e-7, atol=1e-9)


def test_pending_flag_file_checked_and_legacy_marker_ignores_sidecar(tmp_path):
    engine, world, scene = contact_world(tmp_path, "fem", "bdf1")
    world.advance()
    feature, state_geo, pos, vel = state(world, "fem")
    feature.copy_from(feature.create_geometry())  # no attribute was written
    assert world.dump()
    path, = tmp_path.rglob("update.1")
    assert path.read_bytes() == b"0"
    feature.copy_from(state_geo)
    assert world.dump() and path.read_bytes() == b"1"
    world.advance()
    path.unlink()
    assert not world.recover(1) and world.frame() == 2
    path.write_bytes(b"01")
    assert not world.recover(1) and world.frame() == 2
    marker, = tmp_path.rglob("state.1.json")
    metadata = json.loads(marker.read_text())
    del metadata["vertex_update_flags"]
    marker.write_text(json.dumps(metadata))
    assert world.recover(1)
    assert world.dump() and path.read_bytes() == b"0"
