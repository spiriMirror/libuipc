"""Forward-only Python sessions do not depend on the optional Torch frontend."""
import subprocess
import sys


def test_plain_import_and_empty_scene_do_not_load_torch(tmp_path):
    # Run in a fresh interpreter: other tests import Torch during collection.
    script = """
import sys
from importlib.abc import MetaPathFinder

class NoTorch(MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.', 1)[0] == 'torch':
            raise AssertionError('Forward path attempted to import ' + fullname)
        return None

sys.meta_path.insert(0, NoTorch())
import uipc
from uipc.diff_sim import AdjointMethodFeature
cfg = uipc.Scene.default_config()
assert not cfg['diff_sim']['enable']
cfg['sanity_check']['enable'] = False
scene = uipc.Scene(cfg)
engine = uipc.Engine('none', sys.argv[1])
world = uipc.World(engine)
world.init(scene)
assert world.is_valid() and world.has_scene(scene)
assert world.features().find(AdjointMethodFeature) is None
assert 'torch' not in sys.modules and 'uipc.torch' not in sys.modules
"""
    subprocess.run([sys.executable, "-c", script, str(tmp_path)], check=True)
