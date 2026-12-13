"""Check the public typing files from the actual installed package."""

import ast
from pathlib import Path

import pytest
import uipc
from uipc.core import EngineStatus


@pytest.mark.basic
def test_status_none_has_a_python_identifier():
    assert EngineStatus.None_ == EngineStatus.Type.None_
    assert getattr(EngineStatus, "None") == EngineStatus.None_
    assert EngineStatus.Type.__members__["None"] == EngineStatus.Type.None_


@pytest.mark.basic
def test_package_stubs_are_discoverable_and_valid():
    package = Path(uipc.__file__).parent
    assert (package / "py.typed").is_file()
    core = package / "_native" / "pyuipc" / "core.pyi"
    assert "None_" in core.read_text(encoding="utf-8")
    for stub in package.rglob("*.pyi"):
        ast.parse(stub.read_text(encoding="utf-8"), filename=str(stub))
