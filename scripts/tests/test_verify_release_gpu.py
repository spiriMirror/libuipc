from __future__ import annotations

import hashlib
import io
import json
import os
import sys
import tempfile
import unittest
import zipfile
from contextlib import ExitStack, redirect_stderr, redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from scripts import run_release_fd as reader, verify_release_gpu as gpu, wheel_release as release


class VerifyReleaseGPUTests(unittest.TestCase):
    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.root = Path(self.stack.enter_context(tempfile.TemporaryDirectory())).resolve()
        self.stack.enter_context(patch.object(gpu.bench, "REPO_ROOT", self.root))
        self.stack.enter_context(patch.object(gpu.sysconfig, "get_platform", return_value="win-amd64"))
        abi = f"cp{sys.version_info.major}{sys.version_info.minor}"
        dist = SimpleNamespace(version="1.0.0", locate_file=self.root.joinpath)
        self.stack.enter_context(patch.object(gpu.importlib.metadata, "distribution", return_value=dist))
        self.wheel = self.root / f"pyuipc-1.0.0-{abi}-{abi}-win_amd64.whl"
        with zipfile.ZipFile(self.wheel, "w") as archive:
            archive.writestr("uipc/_native/uipc_backend_cuda.dll", b"cuda")
            archive.writestr("uipc/__init__.py", b"source")
        hashes = {
            f"pyuipc-1.0.0-{tag}-{tag}-{platform}.whl": "a" * 64
            for tag in gpu.index.DEFAULT_PYTHON_TAGS
            for platform in ("win_amd64", "manylinux_2_34_x86_64")
        }
        hashes[self.wheel.name] = gpu.file_sha256(self.wheel)
        self.manifest = self.root / "manifest.json"
        self.manifest.write_text(json.dumps({
            "version": dist.version, "revision": "b" * 40, "sha256": hashes,
        }), encoding="utf-8")
        self.runtime = {
            "available": True, "packagePath": str(self.root / "uipc"),
            "buildInfo": {"version": dist.version, "python_abi": abi, "cuda_backend": True},
            "nativeFiles": [{"path": str(self.root / "uipc/_native/uipc_backend_cuda.dll"),
                             "sha256": hashlib.sha256(b"cuda").hexdigest()}],
            "pythonSources": [{"path": "__init__.py", "sha256": hashlib.sha256(b"source").hexdigest()}],
        }

    def verify(self):
        return gpu.verify_wheel(self.manifest, self.wheel, self.runtime)

    def test_checks_batch_platform_and_exact_imported_bytes(self):
        self.assertEqual(self.verify()["revision"], "b" * 40)
        with patch.object(gpu.sysconfig, "get_platform", return_value="linux-x86_64"):
            with self.assertRaisesRegex(ValueError, "platform"):
                self.verify()
        with patch.dict(self.runtime["buildInfo"], version="0.0.30"):
            with self.assertRaisesRegex(ValueError, "package"):
                self.verify()
        for key in ("nativeFiles", "pythonSources"):
            with self.subTest(key=key), patch.dict(self.runtime[key][0], sha256="0" * 64):
                with self.assertRaisesRegex(ValueError, "differs from the wheel"):
                    self.verify()
        self.wheel.write_bytes(b"another build")
        with self.assertRaisesRegex(ValueError, "SHA256"):
            self.verify()

    def test_production_requires_the_tested_wheel_and_full_gpu_suite(self):
        registry = gpu.bench.load_manifest()
        wheel = self.verify()
        version, revision = wheel["version"], wheel["revision"]
        hashes = {wheel["filename"]: wheel["sha256"]}
        results = {}
        for name in gpu.SUITE:
            n = registry[name]["defaultFrames"]
            results[name] = dict(frames=n, completed=n, converged=n)
        report = gpu.release_evidence(dict(
            passed=True, wheel=wheel, samplesRevision="c" * 40, benchmarks=results,
            backwardFD=dict(revision=revision, wheelSha256=wheel["sha256"], passed=gpu.FD_NODES),
        ))
        with patch.object(gpu, "samples_revision", return_value="c" * 40):
            gpu.validate_evidence(report, version, revision, hashes)
            for change in (dict(passed=False), dict(samplesRevision="d" * 40), dict(schemaVersion=1),
                           dict(backwardFD=None), dict(schemaVersion=2.0),
                           dict(wheel=dict(report["wheel"], revision="a" * 40)),
                           dict(wheel=dict(report["wheel"], sha256="e" * 64)), dict(benchmarks={})):
                with self.subTest(change=change), self.assertRaises(ValueError):
                    gpu.validate_evidence(dict(report, **change), version, revision, hashes)
            for change in (dict(revision="a" * 40), dict(wheelSha256="c" * 64),
                           dict(passed=gpu.FD_NODES[:-1]), dict(skipped=1),
                           dict(passed=[gpu.FD_NODES[0]] * 10)):
                with self.subTest(change=change), self.assertRaisesRegex(ValueError, "backward FD"):
                    wrong = dict(report["backwardFD"], **change)
                    gpu.validate_evidence(dict(report, backwardFD=wrong), version, revision, hashes)
            report["benchmarks"]["stiff-gipc-case2"]["converged"] -= 1
            with self.assertRaisesRegex(ValueError, "stiff-gipc-case2"):
                gpu.validate_evidence(report, version, revision, hashes)

        public = self.root / "release-gpu.json"
        with (
            patch.object(release, "MANIFEST", self.manifest),
            patch.object(release, "GPU_REPORT", public),
            patch.dict(os.environ, GITHUB_SHA=revision, GITHUB_REF_NAME="v" + version),
            patch.object(sys, "argv", ["wheel_release.py", "stage", "--pypi"]),
            patch.object(release, "stage_upload") as stage,
            patch.object(gpu, "samples_revision", return_value="c" * 40),
        ):
            with self.assertRaises(FileNotFoundError):
                release.main()
            public.write_text(json.dumps(dict(report, backwardFD={})), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "backward FD"):
                release.main()
            public.write_text(json.dumps(report), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "stiff-gipc-case2"):
                release.main()
            stage.assert_not_called()

    def test_fd_worker_rejects_skips_expected_failures_and_teardown_errors(self):
        for phase, passed, extra in (("setup", False, {}), ("call", False, {}),
                                     ("teardown", False, {}), ("call", True, {"wasxfail": "bug"})):
            def simulate_pytest(args, plugins):
                plugins[0].pytest_runtest_logreport(SimpleNamespace(
                    nodeid="test", when=phase, passed=passed, **extra,
                ))
                return 0

            with self.subTest(phase=phase, passed=passed), patch.dict(
                sys.modules, pytest=SimpleNamespace(main=simulate_pytest),
            ):
                self.assertNotEqual(reader.main(), 0)

    def test_fd_rejects_nonzero_exit_changed_runtime_and_incomplete_node_ids(self):
        good = dict(runtime=self.runtime, passed=gpu.FD_NODES)
        report = dict(wheel=self.verify(), runtime=self.runtime, inputSha256={})
        for code, data, reason in (
            (1, good, "failed"), (0, dict(good, runtime={}), "runtime"),
            (0, dict(good, skipped=1), "Invalid"),
            (0, dict(good, passed=gpu.FD_NODES[:-1]), "Incomplete"),
            (0, dict(good, passed=[gpu.FD_NODES[0]] * 10), "Incomplete"),
        ):
            def run(command, *, cwd, **kwargs):
                (cwd / "results.json").write_text(json.dumps(data), encoding="utf-8")
                return SimpleNamespace(returncode=code)

            with (self.subTest(reason=reason), tempfile.TemporaryDirectory() as directory,
                  patch.object(gpu.subprocess, "check_output", return_value=b"pass"),
                  patch.object(gpu.subprocess, "run", side_effect=run),
                  self.assertRaisesRegex(ValueError, reason)):
                gpu.run_backward_fd(Path(directory), {}, self.root / "fd.log", report)

    def test_uses_the_release_gitlink_and_isolated_default_workloads(self):
        sample = b"""import json, os, sys
assert sys.argv[1] == '--headless'
assert 'NO_GRAPH' not in os.environ and 'NO_MAS' not in os.environ
assert os.environ['WB_LOG'] == 'Warn'
n = int(sys.argv[2])
stats = [dict(frame=i+1, backend='cuda', completed=True, converged=True) for i in range(n)]
print('BENCHMARK_RESULT ' + json.dumps(dict(frame_ms=[1]*n, frame_stats=stats, observables=dict(final_frame=n))))
"""
        def git(command):
            if command[3] == "show":
                if ":python/tests/" in command[4]:
                    self.assertTrue(command[4].startswith("b" * 40 + ":python/tests/"))
                    return b"# from the release commit"
                self.assertEqual(command[4], "b" * 40 + ":benchmarks/manifest.json")
                return gpu.bench.DEFAULT_MANIFEST.read_bytes()
            if command[3] == "rev-parse":
                self.assertEqual(command[-1], "b" * 40 + ":libuipc-samples")
                return b"c" * 40
            self.assertEqual(command[3:7], ["archive", "--format=zip", "c" * 40, "--"])
            data = io.BytesIO()
            with zipfile.ZipFile(data, "w") as archive:
                for name in command[7:]:
                    archive.writestr(name, sample if name.endswith("/main.py") else b"")
            return data.getvalue()

        run = gpu.subprocess.run

        def simulate_fd(command, **kwargs):
            if command[1] != "-B":
                return run(command, **kwargs)
            tests = kwargs["cwd"]
            self.assertEqual(Path(command[2]).name, "run_release_fd.py")
            self.assertEqual(command[4:], list(gpu.FD_TESTS))
            self.assertEqual(kwargs["env"]["PYTEST_DISABLE_PLUGIN_AUTOLOAD"], "1")
            self.assertNotIn("PYTEST_ADDOPTS", kwargs["env"])
            self.assertNotIn("PYTHONPATH", kwargs["env"])
            self.assertEqual(len(gpu.FD_NODES), 10)
            for file in gpu.FD_FILES:
                self.assertEqual((tests / file).read_bytes(), b"# from the release commit")
            (tests / "results.json").write_text(json.dumps({
                "runtime": self.runtime, "passed": gpu.FD_NODES,
            }), encoding="utf-8")
            return SimpleNamespace(returncode=0)

        self.stack.enter_context(patch.object(gpu.subprocess, "check_output", side_effect=git))
        self.stack.enter_context(patch.object(gpu.subprocess, "run", side_effect=simulate_fd))
        self.stack.enter_context(patch.object(gpu.bench, "runtime_facts", return_value={}))
        probe = self.stack.enter_context(patch.object(
            gpu.bench, "runtime_fingerprint", return_value=self.runtime,
        ))
        output = self.root / "evidence"
        args = ["--manifest", str(self.manifest), "--wheel", str(self.wheel),
                "--output-dir", str(output)]
        with redirect_stdout(io.StringIO()), patch.dict(
            os.environ, NO_GRAPH="1", NO_MAS="1", PYTEST_ADDOPTS="-k nothing",
        ):
            self.assertEqual(gpu.main(args), 0)
        report = json.loads((output / "report.json").read_text(encoding="utf-8"))
        self.assertTrue(report["passed"])
        self.assertEqual(report["samplesRevision"], "c" * 40)
        self.assertEqual([case["converged"] for case in report["benchmarks"].values()],
                         [250, 100, 100, 100, 100, 100, 120])
        self.assertEqual(len(list(output.glob("*.log"))), 8)
        self.assertFalse((self.root / "libuipc-samples").exists())
        self.assertEqual(list((self.root / "output").iterdir()), [])
        public = output / "release-gpu.json"
        evidence = json.loads(public.read_text(encoding="utf-8"))
        self.assertEqual(set(evidence), {"schemaVersion", "passed", "wheel",
                                         "samplesRevision", "benchmarks", "backwardFD"})
        self.assertEqual(evidence["schemaVersion"], 2)
        self.assertEqual(evidence["backwardFD"], {
            "revision": "b" * 40, "wheelSha256": gpu.file_sha256(self.wheel),
            "passed": gpu.FD_NODES,
        })
        self.assertTrue(evidence["passed"])
        self.assertEqual(set(evidence["wheel"]), {"version", "revision", "filename", "sha256"})
        self.assertEqual(evidence["wheel"]["filename"], self.wheel.name)
        self.assertEqual(evidence["wheel"]["sha256"], gpu.file_sha256(self.wheel))
        for name in gpu.SUITE:
            frames = report["benchmarks"][name]["frames"]
            self.assertEqual(evidence["benchmarks"][name],
                             {"frames": frames, "completed": frames, "converged": frames})
        probe.return_value = {"available": False}
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            self.assertNotEqual(gpu.main(args), 0)
        self.assertFalse(json.loads((output / "report.json").read_text(encoding="utf-8"))["passed"])
        self.assertFalse(public.exists())

    def test_rejects_false_success_and_input_changes(self):
        script = self.root / "main.py"
        entry = {"name": "sample", "entrypoint": "main.py", "workingDirectory": ".",
                 "requiredPaths": ["main.py"], "defaultFrames": 1, "arguments": []}
        good = {"frame": 1, "backend": "cuda", "completed": True, "converged": True}
        for error, stats, tail in (
            ("did not complete", [dict(good, completed=False)], ""),
            ("did not converge", [dict(good, converged=False)], ""),
            ("on CUDA", [dict(good, backend="none")], ""),
            ("frame count", [good, good], ""),
            ("exited with code", [good], "raise SystemExit(7)"),
            ("inputs changed", [good], "open(__file__, 'a').write('# edit')"),
        ):
            with self.subTest(error=error):
                payload = {"frame_ms": [1] * len(stats), "frame_stats": stats,
                           "observables": {"final_frame": 1}}
                line = "BENCHMARK_RESULT " + json.dumps(payload)
                script.write_text(f"print({line!r})\n{tail}\n", encoding="utf-8")
                with self.assertRaisesRegex(ValueError, error):
                    gpu.run_case(entry, dict(os.environ), self.root / "log", {})


if __name__ == "__main__":
    unittest.main()
