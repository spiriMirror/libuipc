"""Guard the CUDA backend's raw launch convention without a GPU or CUDA SDK."""

from pathlib import Path
import re
import unittest


BACKEND = Path(__file__).resolve().parents[2] / "src/backends/cuda"
# Preserve line breaks for diagnostics. Several engine logs contain literal <<<.
NON_CODE = re.compile(
    r'//[^\n]*|/\*.*?\*/|R"(?P<delim>\w*)\(.*?\)(?P=delim)"|"(?:\\.|[^"\\])*"',
    re.DOTALL,
)
KERNEL = re.compile(r"(\w+)\s*$")
ARGS = re.compile(r"\s*\(")
END = re.compile(r"\s*;")
CHECK = re.compile(r"\s*CUDA_TOOL_CHECK\s*\(\s*cudaGetLastError\s*\(\s*\)\s*\)\s*;")


def launch_errors(text):
    """Inspect raw statement launches, including multiline configurations."""
    code = NON_CODE.sub(lambda m: "\n" * m[0].count("\n") + " ", text)
    for launch in re.finditer(r"<<<", code):
        line = code.count("\n", 0, launch.start()) + 1
        config_end = code.find(">>>", launch.end())
        args = ARGS.match(code, config_end + 3)
        if config_end < 0 or not args:
            yield line, "unrecognized CUDA launch"
            continue

        # Check direct symbol references. Local aliases and precomputed sizes
        # still require runtime coverage on the released binary.
        kernel = KERNEL.search(code, max(0, launch.start() - 256), launch.start())
        config = code[launch.end():config_end]
        block = re.search(r"\bbest_block_dim\s*\(\s*(\w+)\s*[,)]", config)
        grid = re.search(r"\bbest_grid_dim\s*\([^,()]+,\s*(\w+)\s*[,)]", config)
        if kernel and any(query and query[1] != kernel[1] for query in (grid, block)):
            yield line, "occupancy query names a different kernel"

        # A launch can contain nested calls in its arguments.
        depth = 1
        pos = args.end()
        while pos < len(code) and depth:
            depth += (code[pos] == "(") - (code[pos] == ")")
            pos += 1
        end = END.match(code, pos)
        if depth or not end or not CHECK.match(code, end.end()):
            yield line, "follow the launch immediately with CUDA_TOOL_CHECK(cudaGetLastError());"


class CudaLaunchTests(unittest.TestCase):
    def test_production_launches(self):
        errors = []
        for path in sorted(BACKEND.rglob("*")):
            if path.suffix not in {".cu", ".cuh", ".cpp", ".h", ".hpp", ".inl"}:
                continue
            source = path.read_text(encoding="utf-8")
            if "<<<" in source:
                errors.extend(f"{path.relative_to(BACKEND)}:{line}: {message}"
                              for line, message in launch_errors(source))
        self.assertFalse(errors, "\n".join(errors))

    def test_comments_strings_and_intervening_operations(self):
        call = "k<<<grid, best_block_dim(k), 0,\n stream>>>(view(x), f(2));"
        check = "CUDA_TOOL_CHECK(cudaGetLastError());"
        self.assertEqual(list(launch_errors(f'logger(R"(<<<)"); // <<<\n{call} /* ok */ {check}')), [])
        for gap in ("// " + check, "(void)cudaGetLastError(); " + check, "consume(); " + check):
            with self.subTest(gap=gap):
                self.assertEqual(len(list(launch_errors(call + gap))), 1)
        for wrong in (call.replace("dim(k)", "dim(d)"), call.replace("grid,", "best_grid_dim(n,d),")):
            self.assertEqual(len(list(launch_errors(wrong + check))), 1)
