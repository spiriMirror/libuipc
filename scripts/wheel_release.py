#!/usr/bin/env python3
"""Coordinate the tested wheel batch shared by tag pushes and GitHub releases."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import urllib.error
import urllib.parse
from pathlib import Path

if __package__:
    from . import verify_pypi_release as index
    from . import verify_release_gpu
else:
    import verify_pypi_release as index
    import verify_release_gpu


PACKAGE = "pyuipc"
TEST_PYPI = "https://test.pypi.org"
PYPI = "https://pypi.org"
MANIFEST = Path("batch/manifest.json")
GPU_REPORT = Path("release-gpu.json")
UPLOAD = Path("upload")


def github_api(path: str) -> dict:
    repo = os.environ["GITHUB_REPOSITORY"]
    return json.loads(subprocess.check_output(["gh", "api", f"repos/{repo}/{path}"]))


def find_batch(tag: str, revision: str) -> int | None:
    """Only reuse manifests from this repo's push/release workflow at this SHA."""
    artifact = f"pyuipc-batch-{tag}-{revision}"
    candidates = github_api(f"actions/artifacts?name={artifact}&per_page=100")
    runs = set()
    for item in candidates["artifacts"]:
        if item["name"] != artifact:
            continue
        run_id = item["workflow_run"]["id"]
        run = github_api(f"actions/runs/{run_id}")
        if (
            run["path"] == ".github/workflows/python-wheels.yml"
            and run["event"] in ("push", "release")
            and run["head_sha"] == revision
            and run.get("head_repository")
            and run["head_repository"]["id"] == run["repository"]["id"]
        ):
            if item["expired"]:
                raise ValueError("Tested wheel artifacts expired. Use a new version.")
            runs.add(run_id)
    if len(runs) > 1:
        raise ValueError(f"Ambiguous tested wheel batches for {tag}: {sorted(runs)}")
    return next(iter(runs), None)


def local_hashes(directory: Path, version: str) -> dict[str, str]:
    wheels = sorted(directory.glob("*.whl"))
    index.check_matrix((path.name for path in wheels), PACKAGE, version)
    hashes = {}
    for path in wheels:
        with path.open("rb") as stream:
            digest = hashlib.sha256()
            while chunk := stream.read(1 << 20):
                digest.update(chunk)
            hashes[path.name] = digest.hexdigest()
    return hashes


def write_manifest(path: Path, version: str, revision: str) -> None:
    data = {
        "version": version,
        "revision": revision,
        "sha256": local_hashes(path.parent, version),
    }
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def verified_index(repository: str, version: str, hashes: dict[str, str]) -> dict:
    return index.wait_for_release(
        repository, PACKAGE, version, timeout=600, poll_interval=10, hashes=hashes
    )


def stage_upload(
    directory: Path, dest: Path, repository: str, version: str, hashes: dict[str, str]
) -> bool:
    """Check all existing entries before staging only the missing files."""
    if local_hashes(directory, version) != hashes:
        raise ValueError("Downloaded wheels differ from the tested batch")
    if repository == PYPI:
        verified_index(TEST_PYPI, version, hashes)
    try:
        payload = index.fetch_release(repository, PACKAGE, version)
    except urllib.error.HTTPError as error:
        if error.code != 404:
            raise
        existing = set()
    else:
        existing = set(
            index.validate_release(
                payload, PACKAGE, version, hashes=hashes, complete=False
            )
        )

    missing = hashes.keys() - existing
    if not missing:
        print(f"{repository} already has the complete tested batch")
        return False
    dest.mkdir()
    for filename in sorted(missing):
        shutil.copyfile(directory / filename, dest / filename)
    return True


def install_verified_wheel(
    repository: str, version: str, hashes: dict[str, str]
) -> None:
    """Install the exact index URL on the Linux verification runner."""
    payload = verified_index(repository, version, hashes)
    abi = f"cp{sys.version_info.major}{sys.version_info.minor}"
    target = (abi, "manylinux")
    for item in payload["urls"]:
        name = item["filename"]
        if name not in hashes or index.wheel_variant(name, PACKAGE, version) != target:
            continue
        url = urllib.parse.urlsplit(item["url"])
        if (
            url.scheme != "https"
            or not url.hostname
            or Path(urllib.parse.unquote(url.path)).name != name
        ):
            raise ValueError(f"Invalid wheel URL for {name}")
        requirement = url._replace(fragment=f"sha256={hashes[name]}").geturl()
        # Resolve dependencies on PyPI. The wheel itself has one pinned URL.
        subprocess.run(
            [
                sys.executable,
                "-m",
                "pip",
                "install",
                "--no-cache-dir",
                "--force-reinstall",
                "--index-url",
                f"{PYPI}/simple/",
                requirement,
            ],
            check=True,
        )
        return
    raise ValueError(f"No verified Linux wheel for {abi}")


def output(key: str, value: object) -> None:
    with Path(os.environ["GITHUB_OUTPUT"]).open("a", encoding="utf-8") as stream:
        print(f"{key}={value}", file=stream)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("resolve", "seal", "stage", "verify"))
    parser.add_argument("--pypi", action="store_true", help="Target production PyPI")
    args = parser.parse_args()
    revision = os.environ["GITHUB_SHA"]
    tag = os.environ["GITHUB_REF_NAME"]
    if not re.fullmatch(r"v[0-9]+\.[0-9]+\.[0-9]+", tag):
        raise ValueError(f"Expected a stable release tag like v1.0.0, got {tag!r}")
    version = tag[1:]
    if args.action == "resolve":
        output("run_id", find_batch(tag, revision) or "")
    elif args.action == "seal":
        write_manifest(MANIFEST, version, revision)
    else:
        hashes = index.read_manifest(MANIFEST, PACKAGE, version, revision)
        repository = PYPI if args.pypi else TEST_PYPI
        if args.action == "stage":
            if args.pypi:
                evidence = json.loads(GPU_REPORT.read_text(encoding="utf-8"))
                verify_release_gpu.validate_evidence(evidence, version, revision, hashes)
            publish = stage_upload(MANIFEST.parent, UPLOAD, repository, version, hashes)
            output("publish", str(publish).lower())
        else:
            install_verified_wheel(repository, version, hashes)


if __name__ == "__main__":
    main()
