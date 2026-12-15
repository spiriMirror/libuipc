# Publishing the tested Python wheels

The release workflow uses one batch of ten wheels for a stable tag and commit.
Push the tag and wait for the TestPyPI jobs. Verify a downloaded wheel on
a GPU and attach the report to a draft GitHub Release before publishing it.
Publication triggers the production PyPI jobs. Both events share a concurrency
group for the tag.

## How the workflow selects files

1. Each Windows and Linux job builds, installs and tests one native wheel.
   Each wheel must pass the CUDA Toolkit dependency audit.
2. The first run checks the filenames against the tag and the CPython
   3.10–3.14 matrix. It records the commit, version, filenames and SHA256
   digests in the `pyuipc-batch-<tag>-<commit>` artifact before any upload.
   The artifact identifies the run containing the original ten wheel files.
   A later event or rerun reuses those files after checking the source
   workflow, event, repository, commit and manifest.
3. Before each upload, the workflow hashes the downloaded files again and
   checks existing index entries. Only missing wheels enter the upload
   directory. Existing files must match exactly. A fully published batch
   needs no upload.
4. The verification job waits for all ten digests on the target index. It
   installs the Linux CPython 3.11 file from the exact URL in that index
   with the manifest SHA256 pinned and runs the smoke test. Dependencies
   come from PyPI. The production upload also rechecks the entire TestPyPI
   matrix before it stages any files.

## Verify the TestPyPI wheel on a GPU

Check out the tag and initialize `libuipc-samples`. Extract `manifest.json`
from the tag run's batch artifact. Use an isolated Python environment on a
CUDA machine. Select the affected Python and platform for a regression
(for v1.0.1 use Windows CPython 3.12). Set `VERSION` to the numeric version
and `WHEEL` to the path of the downloaded file.

```bash
git submodule update --init libuipc-samples
python scripts/verify_pypi_release.py --version "$VERSION" --manifest manifest.json --repository-url https://test.pypi.org
python -m pip download --no-cache-dir --only-binary=:all: --no-deps --index-url https://test.pypi.org/simple "pyuipc==$VERSION" -d output/test-wheel
python -m pip install "$WHEEL"
python scripts/verify_release_gpu.py --manifest manifest.json --wheel "$WHEEL" --output-dir output/release-check
```

The script compares the installed package with the batch wheel, extracts the
tag's pinned sample inputs, and requires completed, converged CUDA frames for
forward samples 46 through 51 and Wrecking Balls (870 frames). Keep the detailed
`report.json` and logs private. Attach only `output/release-check/release-gpu.json`
to the draft. This maintainer-provided report identifies the tested wheel and
sample revision. The production workflow validates it against the original
batch and checks each benchmark's frame counts before staging any files.

## Recovering a failed run

- If the release was published early, wait for TestPyPI verification, complete
  the GPU check, attach the passing report and rerun the failed production jobs.
  A failed simulation blocks publication. Fix the issue and cut a new version.
- For a failed build or temporary index outage, retry failed jobs on the
  original run. The manual hotfix workflow accepts a GitHub Release run ID.
  Repeating a partial upload stages only the remaining matching batch files.
- A changed digest, a yanked file, a mismatched version, an unexpected ABI or
  architecture, or multiple candidate manifests stops publication. Inspect
  the original run and index entries before retrying. Use a new version for
  changed binaries.
- Preserve the original wheel and manifest artifacts until both indexes have
  passed verification. If the originals expired and the existing index files
  cannot be matched, prepare a new version.

For an independent check, download and extract the manifest artifact from
the original run. From the source checkout, replace `VERSION` with the
numeric version without the leading `v`.

```bash
python scripts/verify_pypi_release.py --version VERSION --manifest manifest.json --repository-url https://test.pypi.org
python scripts/verify_pypi_release.py --version VERSION --manifest manifest.json
```

These commands read index metadata. The workflow also verifies the local
wheel bytes and the digest of the file installed on the smoke-test runner.
