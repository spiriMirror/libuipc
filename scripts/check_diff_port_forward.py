"""Record or compare small ordinary (diff disabled) forward trajectories."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import uipc
from uipc import Engine, Logger, Scene, World, builtin, view
from uipc.constitution import AffineBodyConstitution, Particle
from uipc.geometry import ground, label_surface, pointcloud, tetmesh


def trajectory(directory, case):
    cfg = Scene.default_config()
    assert not cfg["diff_sim"]["enable"]
    cfg["dt"] = 0.02
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol_relative"] = 0.
    cfg["newton"]["velocity_tol"] = 1e-8
    sliding = case == "particle_ground"
    cfg["contact"]["enable"] = sliding
    cfg["contact"]["d_hat"] = 0.01
    cfg["contact"]["d_hat_relative"] = 0.
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.2, 1e5)
    obj = scene.objects().create(case)
    if case == "affine_free":
        mesh = tetmesh(np.vstack((np.zeros(3), np.eye(3))),
                       np.array([[0, 1, 2, 3]], dtype=np.int32))
        AffineBodyConstitution().apply_to(mesh, 1e6, 1000.)
        view(mesh.instances().find(builtin.velocity))[0, 0, 3] = 0.5
    else:
        mesh = pointcloud(np.array([[0., 0.004 if sliding else 1., 0.]]))
        Particle().apply_to(mesh, 1000., .001)
        mesh.vertices().create("mass", 1.)
        view(mesh.vertices().find(builtin.velocity)).reshape(-1, 3)[0] = [.5, -.1, 0.]
    label_surface(mesh)
    slot, _ = obj.geometries().create(mesh)
    if sliding:
        obj.geometries().create(ground(0.))
    directory.mkdir()
    engine = Engine("cuda", str(directory))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    assert world.features().find("diff_sim/adjoint_method") is None
    frames = []
    for _ in range(3):
        world.advance()
        assert world.is_valid() and engine.frame_stats()["converged"]
        world.retrieve()
        geometry = slot.geometry()
        state = geometry.transforms() if case == "affine_free" else geometry.positions()
        frames.append(np.array(state.view()).reshape(-1).tolist())
    return frames


def main():
    parser = argparse.ArgumentParser(__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--save", type=Path)
    mode.add_argument("--compare", type=Path)
    args = parser.parse_args()
    Logger.set_level(Logger.Level.Warn)
    with TemporaryDirectory(prefix="uipc-forward-baseline-") as temp:
        states = {name: trajectory(Path(temp) / name, name)
                  for name in ("particle_free", "affine_free", "particle_ground")}
    native = uipc.pyuipc.__file__
    print("Native module:", native)
    if args.save:
        args.save.write_text(json.dumps({"module": native, "states": states}), encoding="utf8")
    else:
        expected = json.loads(args.compare.read_text(encoding="utf8"))["states"]
        assert expected.keys() == states.keys()
        for name in states:
            np.testing.assert_allclose(states[name], expected[name], atol=1e-9, rtol=1e-10)
            print(name, "max |delta|:", np.max(np.abs(np.array(states[name]) - expected[name])))


if __name__ == "__main__":
    main()
