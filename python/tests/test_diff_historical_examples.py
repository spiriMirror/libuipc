"""Headless FD and loss-reduction gates adapted from the historical examples."""
import importlib.util
import json
from pathlib import Path
import sys

import pytest
torch = pytest.importorskip("torch")
from uipc import Logger

path = Path(__file__).resolve().parents[1] / "examples/diff_sim/legacy_suite.py"
spec = importlib.util.spec_from_file_location("_uipc_historical_diff_examples", path)
legacy = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = legacy
spec.loader.exec_module(legacy)


@pytest.mark.cuda
@pytest.mark.parametrize("case", legacy.CASES)
def test_historical_example_fd_and_optimization(tmp_path, case):
    Logger.set_level(Logger.Level.Warn)
    example = legacy.build(case, tmp_path / "world")
    fd = legacy.check_fd(example)
    optimization = legacy.optimize(example, iterations=5)
    report = dict(example.metadata, finite_differences=fd, optimization=optimization,
                  completed_forward_evaluations=example.forward_calls,
                  backward_evaluations=example.backward_calls)
    (tmp_path / "results.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    expected = {(axis, h) for axis in range(example.baseline.numel()) for h in (2e-4, 1e-4)}
    assert len(fd) == len(expected) and {(row["axis"], row["step"]) for row in fd} == expected
    assert all(item["passed"] for item in fd), fd
    assert optimization["initial_loss"] > 1e-12
    assert optimization["final_loss"] < optimization["initial_loss"], optimization
    assert example.backward_calls > 0
