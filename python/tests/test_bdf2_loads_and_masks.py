"""BDF2 load and per-axis mask checks against constant-acceleration motion."""
import numpy as np
import pytest

from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import AffineBodyExternalBodyForce, Particle
from uipc.geometry import pointcloud
from conftest import skip_cuda_on_macos, skip_cuda_on_macos_reason
from test_external_force import G, make_body
from test_state_write_checkpoint_contact import state

pytestmark = [pytest.mark.cuda,
              pytest.mark.skipif(skip_cuda_on_macos, reason=skip_cuda_on_macos_reason)]
DT = .02


def simulate(path, mesh, gravity):
    config = Scene.default_config()
    config["dt"] = DT
    config["integrator"]["type"] = "bdf2"
    config["contact"]["enable"] = False
    config["gravity"] = np.asarray(gravity).reshape(3, 1).tolist()
    scene = Scene(config)
    scene.objects().create("body").geometries().create(mesh)
    engine = Engine("cuda", str(path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    return engine, world


def reference(x0, v0, acceleration):
    # Virtual-history starter: x(-h)=x0-h*v0 and v(-h)=v0.
    # Apply the BDF2 derivative to dx/dt=v and dv/dt=a separately.
    x, v = x0, v0
    old_x, old_v = x0 - DT * v0, v0
    for _ in range(4):
        old_v, v = v, (4 * v - old_v + 2 * DT * acceleration) / 3
        old_x, x = x, (4 * x - old_x + 2 * DT * v) / 3
        yield x, v


@pytest.mark.parametrize("gravity_share,force_share", [(1., 0.), (0., 1.), (.4, .6)],
                         ids=["gravity", "body-force", "combined"])
def test_bdf2_affine_load_matches_gravity_through_restart(tmp_path, gravity_share, force_share):
    # Shared centered test tetrahedron: the translational load is exactly m*g.
    mesh, weight = make_body("abd")
    if force_share:
        AffineBodyExternalBodyForce().apply_to(mesh, force_share * weight)
    v0 = np.array([.4, -.3, .2])
    view(mesh.instances().find(builtin.velocity))[0, :3, 3] = v0
    a = np.array([0., -G, 0.])
    engine, world = simulate(tmp_path, mesh, gravity_share * a)
    feature, geometry, transforms, velocities = state(world, "affine")
    for frame, (x, v) in enumerate(reference(np.zeros(3), v0, a), start=1):
        world.advance()
        assert engine.frame_stats()["converged"]
        feature.copy_to(geometry)
        np.testing.assert_allclose(transforms[0, :3, 3], x, rtol=0, atol=1e-9)
        np.testing.assert_allclose(velocities[0, :3, 3], v, rtol=0, atol=1e-8)
        if frame == 3:
            assert world.dump()
    assert world.recover(3)
    world.advance()
    assert engine.frame_stats()["converged"]
    feature.copy_to(geometry)
    np.testing.assert_allclose(transforms[0, :3, 3], x, rtol=0, atol=1e-9)
    np.testing.assert_allclose(velocities[0, :3, 3], v, rtol=0, atol=1e-8)


def test_bdf2_partial_mask_preserves_positions_and_velocities(tmp_path):
    x0 = np.array([1., .25, -.5])
    v0 = np.array([2., .4, -3.])
    a = np.array([5., -1., 2.])
    mesh = pointcloud(x0[None, :])
    Particle().apply_to(mesh, 1000., .01)
    view(mesh.vertices().find(builtin.velocity)).reshape(3)[:] = v0
    mesh.vertices().create("fixed_dofs", np.array([1, 0, 1], dtype=np.int32))
    engine, world = simulate(tmp_path, mesh, a)
    feature, geometry, positions, velocities = state(world, "fem")
    for expected_x, expected_v in reference(x0, v0 * [0, 1, 0], a * [0, 1, 0]):
        world.advance()
        assert engine.frame_stats()["converged"]
        feature.copy_to(geometry)
        np.testing.assert_allclose(positions.reshape(3), expected_x, rtol=0, atol=1e-10)
        np.testing.assert_allclose(velocities.reshape(3), expected_v, rtol=0, atol=1e-10)

    # An external edit restarts BDF2 at the edited position, not the rest
    # position. The same projection must hold after saving the edit.
    edited_x = np.array([7., 1., 3.])
    edited_v = np.array([-4., -.2, 5.])
    positions.reshape(3)[:] = edited_x
    velocities.reshape(3)[:] = edited_v
    feature.copy_from(geometry)
    frame = world.frame()
    assert world.dump()
    expected_x, expected_v = next(reference(edited_x, edited_v * [0, 1, 0], a * [0, 1, 0]))
    for reload in (False, True):
        if reload:
            assert world.recover(frame)
        world.advance()
        assert engine.frame_stats()["converged"]
        feature.copy_to(geometry)
        np.testing.assert_allclose(positions.reshape(3), expected_x, rtol=0, atol=1e-10)
        np.testing.assert_allclose(velocities.reshape(3), expected_v, rtol=0, atol=1e-10)
