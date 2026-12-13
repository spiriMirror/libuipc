# Workspace paths and scene files

Engine workspaces and SceneIO filenames cross the string API as UTF-8.
Use `uipc::detail::path_from_utf8` and `path_to_utf8` from
`include/uipc/common/utf8_path.h` when crossing the filesystem boundary.
On Windows, implicit conversions through narrow paths can reinterpret
the bytes using the system code page. On POSIX, the helpers keep the
original bytes. Use native paths for stream construction and joins.

## Filesystem boundaries

- The engine creates the entire workspace before backend initialization.
  A conflicting regular file leaves the directory tree unchanged and raises
  an engine error.
- `SceneIO` shares the JSON and BSON readers and writers between scene
  snapshots and commits. Its OBJ exporter calls the mesh writer. That
  writer opens a wide filename on Windows. Snapshot content and commit
  semantics are independent of the host filesystem encoding.
- `BackendPathTool` derives subsystem directories. The checkpoint API
  carries filenames as UTF-8 strings, including the trailing separator
  expected by per-system format strings. Both CUDA buffer dumps and the
  vertex refresh flags convert these names at the final file open.
- The checkpoint success marker stays at
  `dump/common/sim_engine.cpp/state.<frame>.json`. Metadata, payload headers,
  and frame selection are unchanged. Files saved under a misencoded sibling
  by an older build must be located separately. Keep a checkpoint's entire
  directory tree together.

## Regression checks

Run `python -m pytest python/tests/test_utf8_paths.py` with the target build
on the import path. The tests inspect actual on-disk names using pathlib.
A round trip through the library alone can succeed even if both operations
use the same unintended path. The CUDA test checks the metadata, FEM
payload and vertex update flag, then restores the frame by number and by
latest-frame selection.

Run the suite on Windows with a non-UTF-8 ANSI code page as well as a POSIX
host. The nested workspace and scene serialization tests work without a GPU.
