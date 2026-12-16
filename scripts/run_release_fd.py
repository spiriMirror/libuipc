"""Run the pinned finite-difference tests in an isolated GPU subprocess."""

import json
from pathlib import Path
import sys

if __package__:
    from .benchmark_runtime import collect_runtime
else:
    from benchmark_runtime import collect_runtime


class Results:
    def __init__(self):
        self.passed = []
        self.rejected = []

    def pytest_runtest_logreport(self, report):
        if not report.passed or hasattr(report, "wasxfail"):
            self.rejected.append(report.nodeid)
        elif report.when == "call":
            self.passed.append(report.nodeid)


def main() -> int:
    import pytest

    results = Results()
    code = pytest.main([
        "-x", "-v", "-p", "no:cacheprovider", "-c", "pytest.ini",
        "--confcutdir=.", *sys.argv[1:],
    ], plugins=[results])
    if code or results.rejected:
        return 1
    # Fingerprint the package imported by the actual tests, in the same process.
    Path("results.json").write_text(json.dumps({
        "runtime": {"available": True, **collect_runtime(sys.modules["uipc"])},
        "passed": sorted(results.passed),
    }), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
