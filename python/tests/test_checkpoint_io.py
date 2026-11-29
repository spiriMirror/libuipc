"""A checkpoint becomes recoverable only after all of its components are saved."""

import json
from pathlib import Path

import pytest

from test_diff_recovery import assert_particle_state, recovery_world

pytestmark = pytest.mark.cuda


def fem_velocity_file(workspace: Path, frame: int) -> Path:
    files = [p for p in workspace.rglob(f"q_v.{frame}") if p.parent.name == "finite_element_method.cu"]
    assert len(files) == 1
    return files[0]


def test_latest_skips_unrelated_files_and_incomplete_saves(tmp_path):
    engine, world, parameter, module = recovery_world(tmp_path)
    world.advance()
    assert world.dump()
    marker, = tmp_path.rglob("state.1.json")
    for name in ("state.notes.json", "state.99.json.bak", "oldstate.200.json", "state.0200.json"):
        (marker.parent / name).write_text("{}")
    world.advance()
    # An ordinary I/O failure partway through a save: the destination is a directory.
    velocity = fem_velocity_file(tmp_path, 1).with_suffix(".2")
    velocity.mkdir()
    assert not world.dump()
    assert not (marker.parent / "state.2.json").exists()
    assert world.recover()
    assert_particle_state(world, 1)
    velocity.rmdir()
    world.advance()
    assert world.dump() and world.recover()
    assert_particle_state(world, 2)


@pytest.mark.parametrize("damage", ["metadata", "header", "payload", "other_layout"])
def test_partial_checkpoint_preserves_current_world_and_can_be_retried(tmp_path, damage):
    engine, world, parameter, module = recovery_world(tmp_path)
    world.advance()
    assert world.dump()
    world.advance()
    version = module._adjoint_method.trajectory_version()
    if damage == "metadata":
        path, = tmp_path.rglob("state.1.json")
        saved = path.read_bytes()
        path.write_bytes(saved[:2])
    else:
        path = fem_velocity_file(tmp_path, 1)
        saved = path.read_bytes()
        if damage == "header":
            path.write_bytes(saved[:4])
        elif damage == "payload":
            path.write_bytes(saved[:-1])
        else:
            # A zero-particle velocity file has a complete header, but cannot
            # describe this one-particle scene.
            path.write_bytes(saved[:8] + bytes(8))
    try:
        assert not world.recover(1)
        assert module._adjoint_method.trajectory_version() == version
        assert_particle_state(world, 2)
    finally:
        path.write_bytes(saved)
    assert world.recover(1)
    assert_particle_state(world, 1)


def test_dump_fails_if_metadata_cannot_be_written(tmp_path):
    engine, world, parameter, module = recovery_world(tmp_path)
    zero, = tmp_path.rglob("state.0.json")
    world.advance()
    marker = zero.with_name("state.1.json")
    marker.mkdir()
    assert not world.dump()
    assert marker.is_dir()
    assert_particle_state(world, 1)
    marker.rmdir()
    assert world.dump()


def test_failed_overwrite_does_not_advertise_mixed_state(tmp_path):
    engine, world, parameter, module = recovery_world(tmp_path)
    world.advance()
    assert world.dump()
    velocity = fem_velocity_file(tmp_path, 1)
    backup = velocity.with_suffix(".original")
    velocity.rename(backup)
    velocity.mkdir()
    try:
        assert not world.dump()
        assert not world.recover(1)
        assert world.recover()
        assert_particle_state(world, 0)
    finally:
        velocity.rmdir()
        backup.rename(velocity)


def test_old_checkpoint_metadata_remains_readable(tmp_path):
    engine, world, parameter, module = recovery_world(tmp_path)
    world.advance()
    assert world.dump()
    marker, = tmp_path.rglob("state.1.json")
    metadata = json.loads(marker.read_bytes())
    assert metadata["integrator"] == "bdf1" and metadata["dt"] == 0.02
    marker.write_text(json.dumps({k: metadata[k] for k in ["backend", "frame"]}))
    world.advance()
    assert world.recover(1)
    assert_particle_state(world, 1)


@pytest.mark.parametrize("integrator,dt", [("bdf2", 0.02), ("bdf1", 0.01)])
def test_checkpoint_history_requires_matching_integrator_and_bdf2_timestep(tmp_path, integrator, dt):
    from uipc import Scene
    from test_solver_history import make_world

    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["integrator"]["type"] = "bdf2"
    source_scene, source_engine, source, slot = make_world(tmp_path, cfg)
    source.advance()
    assert source.is_valid() and source.dump()
    cfg["dt"] = dt
    cfg["integrator"]["type"] = integrator
    scene, engine, destination, slot = make_world(tmp_path, cfg)
    assert destination.is_valid()
    assert not destination.recover(1)
    assert destination.frame() == 0 and destination.is_valid()
