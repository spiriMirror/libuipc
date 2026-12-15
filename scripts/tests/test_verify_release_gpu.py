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

from scripts import verify_release_gpu as gpu, wheel_release as release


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
        ))
        with patch.object(gpu, "samples_revision", return_value="c" * 40):
            gpu.validate_evidence(report, version, revision, hashes)
            for change in (dict(passed=False), dict(samplesRevision="d" * 40),
                           dict(wheel=dict(wheel, revision="a" * 40)),
                           dict(wheel=dict(wheel, sha256="e" * 64)), dict(benchmarks={})):
                with self.subTest(change=change), self.assertRaises(ValueError):
                    gpu.validate_evidence(dict(report, **change), version, revision, hashes)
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
            public.write_text(json.dumps(report), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "stiff-gipc-case2"):
                release.main()
            stage.assert_not_called()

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

        self.stack.enter_context(patch.object(gpu.subprocess, "check_output", side_effect=git))
        self.stack.enter_context(patch.object(gpu.bench, "runtime_facts", return_value={}))
        probe = self.stack.enter_context(patch.object(
            gpu.bench, "runtime_fingerprint", return_value=self.runtime,
        ))
        output = self.root / "evidence"
        args = ["--manifest", str(self.manifest), "--wheel", str(self.wheel),
                "--output-dir", str(output)]
        with redirect_stdout(io.StringIO()), patch.dict(os.environ, NO_GRAPH="1", NO_MAS="1"):
            self.assertEqual(gpu.main(args), 0)
        report = json.loads((output / "report.json").read_text(encoding="utf-8"))
        self.assertTrue(report["passed"])
        self.assertEqual(report["samplesRevision"], "c" * 40)
        self.assertEqual([case["converged"] for case in report["benchmarks"].values()],
                         [250, 100, 100, 100, 100, 100, 120])
        self.assertEqual(len(list(output.glob("*.log"))), 7)
        self.assertFalse((self.root / "libuipc-samples").exists())
        self.assertEqual(list((self.root / "output").iterdir()), [])
        public = output / "release-gpu.json"
        evidence = json.loads(public.read_text(encoding="utf-8"))
        self.assertEqual(set(evidence), {"schemaVersion", "passed", "wheel",
                                         "samplesRevision", "benchmarks"})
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
