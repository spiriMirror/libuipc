#!/usr/bin/env python3
"""Run the release GPU suite against an installed, batch-verified pyuipc wheel."""

from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import io
import json
import os
import re
import statistics
import subprocess
import sys
import sysconfig
import tempfile
import zipfile
from pathlib import Path

if __package__:
    from . import run_benchmark as bench, verify_pypi_release as index
    from .benchmark_runtime import file_sha256
else:
    import run_benchmark as bench
    import verify_pypi_release as index
    from benchmark_runtime import file_sha256


SUITE = (
    "stiff-gipc-case2", "mas-bunny", "abd-fem-cube-stack", "pinned-cloth",
    "twisting-bar", "cube-wall-cloth", "rigid-wrecking-balls",
)


def verify_wheel(manifest: Path, wheel: Path, runtime: dict) -> dict:
    dist = importlib.metadata.distribution("pyuipc")
    revision = json.loads(manifest.read_text(encoding="utf-8"))["revision"]
    if not re.fullmatch(r"[0-9a-f]{40}", revision):
        raise ValueError("Expected a full release commit in the wheel manifest")
    hashes = index.read_manifest(manifest, "pyuipc", dist.version, revision)
    digest = file_sha256(wheel)
    if hashes.get(wheel.name) != digest:
        raise ValueError("Wheel filename or SHA256 differs from the release batch")
    abi = f"cp{sys.version_info.major}{sys.version_info.minor}"
    platform = {"win-amd64": "win_amd64", "linux-x86_64": "manylinux"}.get(
        sysconfig.get_platform()
    )
    if index.wheel_variant(wheel.name, "pyuipc", dist.version) != (abi, platform):
        raise ValueError("Wheel ABI or platform differs from the current interpreter")
    build = runtime.get("buildInfo", {})
    package = Path(dist.locate_file("uipc")).resolve()
    if (not runtime.get("nativeFiles") or Path(runtime["packagePath"]) != package
            or build.get("version") != dist.version or build.get("python_abi") != abi
            or build.get("cuda_backend") is not True):
        raise ValueError("Imported CUDA package differs from the installed release")

    # Compare the files the sample interpreter resolves, including stale extras.
    installed = {
        Path(item["path"]).relative_to(package.parent).as_posix(): item["sha256"]
        for item in runtime["nativeFiles"]
    }
    installed.update({
        "uipc/" + Path(item["path"]).as_posix(): item["sha256"]
        for item in runtime["pythonSources"]
    })
    with zipfile.ZipFile(wheel) as archive:
        for name in archive.namelist():
            if not (name.endswith((".dll", ".pyd", ".so", ".dylib", ".py"))
                    or ".so." in name):
                continue
            # auditwheel may place bundled libraries beside the Python package.
            if not name.startswith("uipc/"):
                installed[name] = file_sha256(Path(dist.locate_file(name)))
            with archive.open(name) as stream:
                expected = hashlib.sha256()
                while chunk := stream.read(1 << 20):
                    expected.update(chunk)
            if installed.pop(name, None) != expected.hexdigest():
                raise ValueError(f"Installed file differs from the wheel: {name}")
    if installed:
        raise ValueError(f"Installed files absent from the wheel: {sorted(installed)}")
    return {"version": dist.version, "revision": revision, "filename": wheel.name,
            "sha256": digest, "manifestSha256": file_sha256(manifest)}


def samples_revision(revision: str) -> str:
    return subprocess.check_output([
        "git", "-C", str(bench.REPO_ROOT), "rev-parse", "--verify",
        f"{revision}:libuipc-samples",
    ]).decode().strip()


def stage_samples(revision: str, directory: Path, report: dict) -> dict:
    """Use the release's manifest and gitlink, independent of worktree edits."""
    def git(root: Path, *args: str) -> bytes:
        return subprocess.check_output(["git", "-C", str(root), *args])

    root = bench.REPO_ROOT
    manifest = directory / "benchmarks.json"
    manifest.write_bytes(git(root, "show", f"{revision}:benchmarks/manifest.json"))
    registry = bench.load_manifest(manifest)
    pinned = samples_revision(revision)
    report["samplesRevision"] = pinned
    report["benchmarkManifestSha256"] = file_sha256(manifest)
    files = sorted({
        Path(path).relative_to("libuipc-samples").as_posix()
        for name in SUITE for path in registry[name]["requiredPaths"]
    })
    data = git(root / "libuipc-samples", "archive", "--format=zip", pinned, "--", *files)
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        archive.extractall(directory)
    entries = {name: bench.use_samples_directory(registry[name], directory) for name in SUITE}
    bench.validate_registry(entries)
    report["inputSha256"] = {name: file_sha256(directory / name) for name in files}
    return entries


def run_case(entry: dict, environment: dict, log: Path, result: dict) -> None:
    frames = entry["defaultFrames"]
    command, cwd = bench.build_command(entry, sys.executable, frames)
    inputs = bench.input_fingerprints(entry)
    result.update(frames=frames, log=log.name, arguments=command[2:],
                  environment=entry.get("environment", {}))
    with log.open("wb") as stream:
        process = subprocess.run(
            command, cwd=cwd, env=bench.build_environment(entry, {}, environment),
            stdout=stream, stderr=subprocess.STDOUT,
        )
    result["returnCode"] = process.returncode
    if process.returncode != 0:
        raise ValueError(f"Sample exited with code {process.returncode}, see {log}")
    if bench.input_fingerprints(entry) != inputs:
        raise ValueError(f"Benchmark inputs changed while running {entry['name']}")
    data = bench.parse_reported_benchmark(log.read_text(encoding="utf-8", errors="replace"), frames)
    if data is None:
        raise ValueError(f"Missing BENCHMARK_RESULT in {log}")
    for stats in data["frame_stats"]:
        if stats.get("backend") != "cuda" or stats.get("converged") is not True:
            raise ValueError(f"{entry['name']} frame {stats['frame']} did not converge on CUDA")
    observables = data.get("observables")
    if not isinstance(observables, dict) or observables.get("final_frame") != frames:
        raise ValueError(f"{entry['name']} did not reach frame {frames}")
    result.update(completed=frames, converged=frames, meanFrameMs=statistics.mean(data["frame_ms"]))


def release_evidence(report: dict) -> dict:
    """Allow only portable, public fields in the GitHub release asset."""
    return {
        "schemaVersion": 1,
        "passed": report["passed"],
        "wheel": {key: report["wheel"][key]
                  for key in ("version", "revision", "filename", "sha256")},
        "samplesRevision": report["samplesRevision"],
        "benchmarks": {
            name: {key: report["benchmarks"][name][key]
                   for key in ("frames", "completed", "converged")}
            for name in SUITE
        },
    }


def validate_evidence(evidence: dict, version: str, revision: str, hashes: dict) -> None:
    """Require a complete GPU run of a wheel from this exact release batch."""
    if evidence.get("schemaVersion") != 1 or evidence.get("passed") is not True:
        raise ValueError("Missing successful release GPU verification")
    wheel = evidence.get("wheel", {})
    filename = wheel.get("filename")
    if (wheel.get("version") != version or wheel.get("revision") != revision
            or filename not in hashes or wheel.get("sha256") != hashes[filename]):
        raise ValueError("Tested GPU wheel differs from the release batch")
    if evidence.get("samplesRevision") != samples_revision(revision):
        raise ValueError("GPU verification used a different samples revision")
    registry = bench.load_manifest()
    results = evidence.get("benchmarks", {})
    for name in SUITE:
        frames = registry[name]["defaultFrames"]
        if results.get(name) != dict(frames=frames, completed=frames, converged=frames):
            raise ValueError(f"Missing or incomplete GPU verification for {name}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True, type=Path, help="Original batch manifest.json")
    parser.add_argument("--wheel", required=True, type=Path, help="Exact downloaded TestPyPI wheel")
    parser.add_argument("--output-dir", required=True, type=Path, help="Report and sample logs")
    args = parser.parse_args(argv)
    environment = dict(os.environ, PYTHONUTF8="1", PYTHONDONTWRITEBYTECODE="1")
    for variable in ("PYTHONPATH", "UIPC_ENGINE_DEFAULT_CONFIG", "NO_GRAPH", "NO_MAS"):
        environment.pop(variable, None)
    report = {"schemaVersion": 1, "passed": False, "benchmarks": {}}
    output = args.output_dir / "report.json"
    public = args.output_dir / "release-gpu.json"
    public.unlink(missing_ok=True)
    bench.write_metadata(output, report)
    try:
        scratch = bench.REPO_ROOT / "output"
        scratch.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=scratch, prefix="gpu-") as temp:
            directory = Path(temp)
            runtime = bench.runtime_fingerprint(sys.executable, environment, directory)
            report["wheel"] = verify_wheel(args.manifest, args.wheel, runtime)
            report["runtime"] = runtime
            report["system"] = bench.runtime_facts(sys.executable, environment)
            entries = stage_samples(report["wheel"]["revision"], directory, report)
            for name, entry in entries.items():
                print(f"Checking {name} ({entry['defaultFrames']} frames)", flush=True)
                result = report["benchmarks"][name] = {}
                run_case(entry, environment, args.output_dir / f"{name}.log", result)
                bench.write_metadata(output, report)
            for name, digest in report["inputSha256"].items():
                if file_sha256(directory / name) != digest:
                    raise ValueError(f"Release input changed during verification: {name}")
            if bench.runtime_fingerprint(sys.executable, environment, directory) != runtime:
                raise ValueError("Installed runtime changed during verification")
        report["passed"] = True
    except (OSError, ValueError, TypeError, KeyError, subprocess.CalledProcessError,
            importlib.metadata.PackageNotFoundError, zipfile.BadZipFile) as error:
        report["error"] = str(error)
        print(f"GPU verification failed: {error}", file=sys.stderr)
    bench.write_metadata(output, report)
    print(f"Report: {output}")
    if not report["passed"]:
        return 1
    bench.write_metadata(public, release_evidence(report))
    print(f"Release evidence: {public}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
