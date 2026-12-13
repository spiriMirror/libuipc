#!/usr/bin/env python3
"""Wait for a PyPI release and verify its expected wheel matrix."""

from __future__ import annotations

import argparse
import itertools
import json
import re
import time
import urllib.parse
import urllib.request
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any


POLICY_PATH = (
    Path(__file__).resolve().parents[1]
    / "python"
    / "src"
    / "uipc"
    / "compatibility.json"
)
with POLICY_PATH.open(encoding="utf-8") as policy_stream:
    _POLICY = json.load(policy_stream)

DEFAULT_PYTHON_TAGS = tuple(_POLICY["python"]["abi_tags"])
DEFAULT_PLATFORM_TOKENS = tuple(_POLICY["wheel"]["platform_tokens"])


class IncompleteRelease(ValueError):
    """Expected wheels may still be propagating to the package index."""


def wheel_variant(filename: str, package: str, version: str) -> tuple[str, str]:
    """Parse the native CPython filenames this project actually ships."""
    prefix = f"{package.replace('-', '_')}-{version}-"
    if not filename.startswith(prefix):
        raise ValueError(f"Expected a {package}=={version} wheel, got {filename!r}")
    match = re.fullmatch(r"(cp\d+)-\1-(.+)\.whl", filename[len(prefix) :])
    if match:
        abi, platform = match.groups()
        if platform == "win_amd64":
            return abi, platform
        # auditwheel may emit several equivalent manylinux tags.
        if all(
            re.fullmatch(r"manylinux(?:_2_\d+|2014|2010|1)_x86_64", tag)
            for tag in platform.split(".")
        ):
            return abi, "manylinux"
    raise ValueError(f"Unsupported Python ABI or platform in {filename!r}")


def check_matrix(
    filenames: Iterable[str],
    package: str,
    version: str,
    python_tags: Iterable[str] = DEFAULT_PYTHON_TAGS,
    platform_tokens: Iterable[str] = DEFAULT_PLATFORM_TOKENS,
    *,
    complete: bool = True,
) -> None:
    expected = set(itertools.product(python_tags, platform_tokens))
    for filename in filenames:
        variant = wheel_variant(filename, package, version)
        if variant not in expected:
            raise ValueError(f"Duplicate or unexpected wheel variant: {filename}")
        expected.remove(variant)
    if complete and expected:
        missing = ", ".join(f"{abi}/{platform}" for abi, platform in sorted(expected))
        raise IncompleteRelease(
            f"Package release {package}=={version} is missing wheel variants: {missing}"
        )


def read_manifest(
    path: Path, package: str, version: str, revision: str | None = None
) -> dict[str, str]:
    data = json.loads(path.read_text(encoding="utf-8"))
    if data["version"] != version or (
        revision is not None and data["revision"] != revision
    ):
        raise ValueError("Wheel batch version or commit differs from the release")
    hashes = data["sha256"]
    check_matrix(hashes, package, version)
    if not all(re.fullmatch(r"[0-9a-f]{64}", digest) for digest in hashes.values()):
        raise ValueError("Invalid SHA256 in the release manifest")
    return hashes


def validate_release(
    payload: Mapping[str, Any],
    package: str,
    version: str,
    python_tags: Iterable[str] = DEFAULT_PYTHON_TAGS,
    platform_tokens: Iterable[str] = DEFAULT_PLATFORM_TOKENS,
    *,
    hashes: Mapping[str, str] | None = None,
    complete: bool = True,
) -> list[str]:
    info = payload.get("info", {})
    actual_version = str(info.get("version", ""))
    if actual_version != version:
        raise ValueError(
            f"Package index returned version {actual_version!r} for {package}, "
            f"expected {version!r}"
        )
    if info.get("yanked"):
        raise ValueError(f"Release {package}=={version} was yanked")

    names = []
    for item in payload.get("urls", []):
        name = item.get("filename", "")
        if not name.endswith(".whl"):
            continue
        if item.get("yanked"):
            raise ValueError(f"Wheel was yanked: {name}")
        digest = item.get("digests", {}).get("sha256", "")
        if not re.fullmatch(r"[0-9a-f]{64}", digest):
            raise ValueError(f"Missing or invalid SHA256 for {name}")
        if hashes is not None and hashes.get(name) != digest:
            raise ValueError(
                f"{name} does not match the tested filename and SHA256. "
                "Restore the original wheel batch or use a new version."
            )
        names.append(name)

    check_matrix(
        names, package, version, python_tags, platform_tokens, complete=complete
    )
    return sorted(names)


def fetch_release(repository_url: str, package: str, version: str) -> Mapping[str, Any]:
    package_path = urllib.parse.quote(package, safe="")
    version_path = urllib.parse.quote(version, safe="")
    url = f"{repository_url.rstrip('/')}/pypi/{package_path}/{version_path}/json"
    request = urllib.request.Request(
        url,
        headers={"Accept": "application/json", "User-Agent": "libuipc-release-check"},
    )
    with urllib.request.urlopen(request, timeout=30) as response:
        return json.load(response)


def wait_for_release(
    repository_url: str,
    package: str,
    version: str,
    timeout: float,
    poll_interval: float,
    python_tags: Iterable[str] = DEFAULT_PYTHON_TAGS,
    platform_tokens: Iterable[str] = DEFAULT_PLATFORM_TOKENS,
    *,
    hashes: Mapping[str, str] | None = None,
) -> Mapping[str, Any]:
    deadline = time.monotonic() + timeout
    while True:
        try:
            payload = fetch_release(repository_url, package, version)
            validate_release(
                payload, package, version, python_tags, platform_tokens, hashes=hashes
            )
            return payload
        except (OSError, IncompleteRelease) as error:
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f"Package release {package}=={version} did not become complete "
                    f"within {timeout:g}s"
                ) from error
            print(f"Waiting for package-index propagation: {error}", flush=True)
            time.sleep(poll_interval)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--repository-url", default="https://pypi.org")
    parser.add_argument("--package", default="pyuipc")
    parser.add_argument("--version", required=True)
    parser.add_argument(
        "--manifest",
        type=Path,
        help="Check exact filenames and SHA256 against the tested manifest.json",
    )
    parser.add_argument("--python-tags", nargs="+", default=DEFAULT_PYTHON_TAGS)
    parser.add_argument("--platform-tokens", nargs="+", default=DEFAULT_PLATFORM_TOKENS)
    parser.add_argument("--timeout", type=float, default=600.0)
    parser.add_argument("--poll-interval", type=float, default=10.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    hashes = (
        read_manifest(args.manifest, args.package, args.version)
        if args.manifest
        else None
    )
    payload = wait_for_release(
        args.repository_url,
        args.package,
        args.version,
        timeout=args.timeout,
        poll_interval=args.poll_interval,
        python_tags=args.python_tags,
        platform_tokens=args.platform_tokens,
        hashes=hashes,
    )
    print(
        f"Verified {args.package}=={args.version} on "
        f"{args.repository_url.rstrip('/')}:"
    )
    for entry in payload["urls"]:
        if entry["filename"].endswith(".whl"):
            print(f"  {entry['digests']['sha256']}  {entry['filename']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
