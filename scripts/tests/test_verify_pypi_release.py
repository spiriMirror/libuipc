from __future__ import annotations

import hashlib
import tempfile
import unittest
import urllib.error
from pathlib import Path
from unittest.mock import patch

from scripts import verify_pypi_release as index
from scripts import wheel_release as release
from scripts.verify_pypi_release import validate_release


def release_payload(version: str = "0.0.26") -> dict:
    urls = []
    for abi in ("cp310", "cp311", "cp312", "cp313", "cp314"):
        for platform in ("manylinux_2_34_x86_64", "win_amd64"):
            name = f"pyuipc-{version}-{abi}-{abi}-{platform}.whl"
            urls.append(
                {
                    "filename": name,
                    "digests": {"sha256": hashlib.sha256(name.encode()).hexdigest()},
                    "url": f"https://test-files.pythonhosted.org/packages/{name}",
                    "yanked": False,
                }
            )
    return {"info": {"version": version}, "urls": urls}


class VerifyPyPIReleaseTests(unittest.TestCase):
    def test_accepts_complete_release_matrix(self) -> None:
        wheels = validate_release(release_payload(), "pyuipc", "0.0.26")
        self.assertEqual(len(wheels), 10)

    def test_rejects_missing_platform_variant(self) -> None:
        payload = release_payload()
        payload["urls"].pop()
        with self.assertRaisesRegex(ValueError, "cp314/win_amd64"):
            validate_release(payload, "pyuipc", "0.0.26")

    def test_rejects_unexpected_release_version(self) -> None:
        with self.assertRaisesRegex(ValueError, "expected '0.0.27'"):
            validate_release(release_payload(), "pyuipc", "0.0.27")

    def test_exact_python_abi_platform_and_version(self) -> None:
        for token, replacement in (
            ("x86_64", "aarch64"),
            ("win_amd64", "win32"),
            ("win_amd64", "win_amd64extra"),
            ("x86_64", "x86_64.manylinux_2_34_aarch64"),
            ("cp310-cp310", "cp310-abi3"),
            ("pyuipc", "another_pyuipc"),
            ("0.0.26", "0.0.27"),
        ):
            with self.subTest(replacement=replacement):
                payload = release_payload()
                for item in payload["urls"]:
                    item["filename"] = item["filename"].replace(token, replacement)
                with self.assertRaises(ValueError):
                    validate_release(payload, "pyuipc", "0.0.26")

    def test_multitag_linux_matches_only_one_slot(self) -> None:
        payload = release_payload()
        linux = payload["urls"][0]
        linux["filename"] = linux["filename"].replace(
            ".whl", ".manylinux_2_35_x86_64.whl"
        )
        validate_release(payload, "pyuipc", "0.0.26")
        payload["urls"][1] = linux
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            validate_release(payload, "pyuipc", "0.0.26")

    def test_rejects_yanked_release_or_wheel_and_no_digest(self) -> None:
        for field in ("release", "wheel", "digest"):
            with self.subTest(field=field):
                payload = release_payload()
                if field == "release":
                    payload["info"]["yanked"] = True
                elif field == "wheel":
                    payload["urls"][-1]["yanked"] = True
                else:
                    del payload["urls"][0]["digests"]
                with self.assertRaises(ValueError):
                    validate_release(payload, "pyuipc", "0.0.26")


class WheelBatchTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        self.manifest = self.directory / "manifest.json"
        self.dest = self.directory / "upload"
        self.payload = release_payload("1.0.0")
        for item in self.payload["urls"]:
            name = item["filename"]
            (self.directory / name).write_bytes(name.encode())
        release.write_manifest(self.manifest, "1.0.0", "sha")
        self.hashes = index.read_manifest(self.manifest, "pyuipc", "1.0.0", "sha")

    def stage(self, repository=release.TEST_PYPI):
        return release.stage_upload(
            self.directory, self.dest, repository, "1.0.0", self.hashes
        )

    def test_rejects_wrong_commit_version_and_rebuilt_files(self):
        for version, sha in (("1.0.1", "sha"), ("1.0.0", "other")):
            with self.assertRaisesRegex(ValueError, "version or commit"):
                index.read_manifest(self.manifest, "pyuipc", version, sha)
        with self.assertRaisesRegex(ValueError, "1.0.1"):
            release.write_manifest(self.manifest, "1.0.1", "sha")
        next(self.directory.glob("*.whl")).write_bytes(b"rebuilt")
        with patch.object(index, "fetch_release") as fetch:
            with self.assertRaisesRegex(ValueError, "tested batch"):
                self.stage()
            fetch.assert_not_called()

    def test_initial_upload_and_partial_retry(self):
        missing = urllib.error.HTTPError("url", 404, "missing", {}, None)
        with patch.object(index, "fetch_release", side_effect=missing):
            self.assertTrue(self.stage())
        self.assertEqual(release.local_hashes(self.dest, "1.0.0"), self.hashes)
        self.dest = self.directory / "retry"
        removed = self.payload["urls"].pop()
        with patch.object(index, "fetch_release", return_value=self.payload):
            self.assertTrue(self.stage())
        self.assertEqual([p.name for p in self.dest.iterdir()], [removed["filename"]])

    def test_existing_complete_batch_skips_upload(self):
        with patch.object(index, "fetch_release", return_value=self.payload):
            self.assertFalse(self.stage())
        self.assertFalse(self.dest.exists())

    def test_conflict_blocks_test_and_production_upload(self):
        self.payload["urls"][-1]["digests"]["sha256"] = "0" * 64
        for repository in (release.TEST_PYPI, release.PYPI):
            with patch.object(
                index, "fetch_release", return_value=self.payload
            ) as fetch:
                with self.assertRaisesRegex(ValueError, "SHA256"):
                    self.stage(repository)
                fetch.assert_called_once_with(release.TEST_PYPI, "pyuipc", "1.0.0")
        self.assertFalse(self.dest.exists())

    def test_production_rechecks_test_batch_before_publish(self):
        missing = urllib.error.HTTPError("url", 404, "missing", {}, None)
        with patch.object(
            index, "fetch_release", side_effect=[self.payload, missing]
        ) as fetch:
            self.assertTrue(self.stage(release.PYPI))
        self.assertEqual(
            [c.args[0] for c in fetch.call_args_list], [release.TEST_PYPI, release.PYPI]
        )
        self.assertEqual(release.local_hashes(self.dest, "1.0.0"), self.hashes)

    def test_verified_install_pins_exact_index_url_and_sha256(self):
        partial = {**self.payload, "urls": self.payload["urls"][:-1]}
        with (
            patch.object(index, "fetch_release", side_effect=[partial, self.payload]),
            patch.object(index.time, "sleep") as sleep,
            patch.object(release.subprocess, "run") as run,
        ):
            release.install_verified_wheel(release.TEST_PYPI, "1.0.0", self.hashes)
        sleep.assert_called_once()
        command = run.call_args.args[0]
        self.assertNotIn("--extra-index-url", command)
        expected = next(
            item
            for item in self.payload["urls"]
            if f"cp{release.sys.version_info.major}{release.sys.version_info.minor}-manylinux"
            in item["filename"]
        )
        self.assertEqual(
            command[-1], f"{expected['url']}#sha256={expected['digests']['sha256']}"
        )

    def test_index_error_never_means_empty_release(self):
        refused = urllib.error.HTTPError("url", 403, "denied", {}, None)
        with patch.object(index, "fetch_release", side_effect=refused):
            with self.assertRaises(urllib.error.HTTPError):
                self.stage()
        self.assertFalse(self.dest.exists())

    def test_rejects_mismatched_verification_url(self):
        for item in self.payload["urls"]:
            item["url"] = "https://example.org/another.whl"
        with (
            patch.object(index, "fetch_release", return_value=self.payload),
            patch.object(release.subprocess, "run") as run,
        ):
            with self.assertRaisesRegex(ValueError, "Invalid wheel URL"):
                release.install_verified_wheel(release.TEST_PYPI, "1.0.0", self.hashes)
        run.assert_not_called()

    def test_reuses_only_same_workflow_and_revision(self):
        item = {
            "name": "pyuipc-batch-v1.0.0-sha",
            "workflow_run": {"id": 123},
            "expired": False,
        }
        run = {
            "event": "push",
            "path": ".github/workflows/python-wheels.yml",
            "head_sha": "sha",
            "head_repository": {"id": 1},
            "repository": {"id": 1},
        }
        with patch.object(release, "github_api", return_value={"artifacts": []}):
            self.assertIsNone(release.find_batch("v1.0.0", "sha"))
        for change, expected in (
            ({}, 123),
            ({"event": "release"}, 123),
            ({"path": "other.yml"}, None),
            ({"event": "pull_request"}, None),
            ({"head_sha": "other"}, None),
            ({"head_repository": {"id": 2}}, None),
        ):
            with patch.object(
                release,
                "github_api",
                side_effect=[{"artifacts": [item]}, {**run, **change}],
            ):
                self.assertEqual(release.find_batch("v1.0.0", "sha"), expected)
        other = {**item, "workflow_run": {"id": 124}}
        with patch.object(
            release, "github_api", side_effect=[{"artifacts": [item, other]}, run, run]
        ):
            with self.assertRaisesRegex(ValueError, "Ambiguous"):
                release.find_batch("v1.0.0", "sha")
        item["expired"] = True
        with patch.object(
            release, "github_api", side_effect=[{"artifacts": [item]}, run]
        ):
            with self.assertRaisesRegex(ValueError, "expired"):
                release.find_batch("v1.0.0", "sha")


if __name__ == "__main__":
    unittest.main()
