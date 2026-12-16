---
name: push-tag
description: Push a version tag and optionally create a GitHub release
disable-model-invocation: true
---

# Push Tag

## Overview

Push a new tag to the upstream repository. Optionally create a GitHub release.

## Steps

1. **Verify branch**
   ```bash
   git branch --show-current
   ```
   - Follow the [owner working agreements](../../../agent_docs/rule.md). Use the owner-selected release ref;
     do not switch to `main` automatically. Verify the intended commit before tagging.

2. **Determine tag version**
   ```bash
   git tag --list
   ```
   - If user provides a tag: validate it doesn't exist and is greater than latest
   - If no tag provided: auto-increment patch version (e.g., `v1.2.3` → `v1.2.4`)

3. **Create and push tag**
   ```bash
   git tag <TAG> <VERIFIED_COMMIT>
   git push origin refs/tags/<TAG>
   ```

4. **Verify the downloaded TestPyPI wheel on a GPU before publication**
   - Wait for the tag workflow and follow the [release GPU check](../../../agent_docs/python-wheel-release.md#verify-the-testpypi-wheel-on-a-gpu).
   - Require all ten backward finite-difference cases and seven pinned samples to pass. Keep the full report and logs local.

5. **Create release (if requested)**
   - **Generate structured release notes** (do not use `--generate-notes`):
     1. Get commits between previous tag and `<TAG>`:
        ```bash
        git log <PREV_TAG>..<TAG> --pretty=format:'%s' --no-merges
        ```
     2. **Summarize and structure** the changes into clear sections, e.g.:
        - **Features** – new functionality
        - **Fixes** – bug fixes
        - **Documentation** – docs, examples, guides
        - **Refactor / Chore** – internal changes, deps, tooling
     3. **Write an overall summary** at the top of the release notes: a short paragraph describing the key themes, goals, or highlights of this release compared to the previous one. This gives readers a quick understanding of what changed and why.
     4. Use concise, user-facing language. Group related changes. Avoid raw commit hashes or jargon unless helpful.
     5. Write notes to a temp file (e.g. `release_notes.md`) and create the release:
        ```bash
        gh release create <TAG> output/release-check/release-gpu.json --verify-tag --draft --repo spiriMirror/libuipc --notes-file release_notes.md
        gh release edit <TAG> --repo spiriMirror/libuipc --draft=false
        ```

**Note:** Always use `--repo spiriMirror/libuipc` to reference the upstream repository.
