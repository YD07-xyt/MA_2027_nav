"""Isolated justfile tests: real just, copied justfile, fake PATH tools only."""

from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

JUST = shutil.which("just")
SH = shutil.which("sh") or "/bin/sh"
SCRIPTS = Path(__file__).resolve().parents[1]
JUSTFILE = SCRIPTS.parent / "justfile"


@unittest.skipUnless(JUST, "just is not installed; skipping isolated justfile tests")
class JustfileTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        shutil.copyfile(JUSTFILE, self.root / "justfile")
        self.bin = self.root / "bin"
        self.bin.mkdir()
        (self.bin / "sh").symlink_to(SH)
        self.log = self.root / "tool_calls.jsonl"
        stub = f'''#!{sys.executable}
import json, os, pathlib, sys
name = pathlib.Path(sys.argv[0]).name
args = sys.argv[1:]
with open(os.environ["TOOL_LOG"], "a", encoding="utf-8") as handle:
    handle.write(json.dumps([name, *args]) + "\\n")
if name == "bash" and os.environ.get("REAL_VERIFY_STATIC"):
    os.execv(sys.executable,
             [sys.executable, os.environ["REAL_VERIFY_STATIC"], *args[1:]])
if os.environ.get("FAIL_TOOL") == name and os.environ.get("FAIL_MATCH", "") in " ".join(args):
    print("fake failure: " + name, file=sys.stderr)
    sys.exit(int(os.environ.get("FAIL_CODE", "7")))
'''
        for name in ("bash", "python3", "cmake", "ctest"):
            path = self.bin / name
            path.write_text(stub)
            path.chmod(0o755)
        self.env = {
            "PATH": str(self.bin),
            "HOME": str(self.root),
            "TOOL_LOG": str(self.log),
            "PYTHONDONTWRITEBYTECODE": "1",
        }

    def snapshot(self):
        entries = {}
        for path in sorted(self.root.rglob("*")):
            rel = path.relative_to(self.root).as_posix()
            if path.is_symlink():
                entries[rel] = ("symlink", os.readlink(path))
            elif path.is_dir():
                entries[rel] = ("dir", None)
            else:
                entries[rel] = ("file", path.read_bytes())
        return entries

    def invoke(self, *args, fail_tool=None, fail_match=None, fail_code=7,
               env_extra=None):
        if self.log.exists():
            self.log.unlink()
        before = self.snapshot()
        env = dict(self.env)
        if fail_tool is not None:
            env.update({"FAIL_TOOL": fail_tool, "FAIL_MATCH": fail_match or "",
                        "FAIL_CODE": str(fail_code)})
        if env_extra:
            env.update(env_extra)
        result = subprocess.run([JUST, *args], cwd=self.root, env=env,
                                capture_output=True, text=True)
        after = self.snapshot()
        allowed = {"tool_calls.jsonl"}
        self.assertEqual({key: value for key, value in after.items() if key not in allowed},
                         {key: value for key, value in before.items() if key not in allowed},
                         "justfile recipe modified fixture tree")
        calls = ([json.loads(line) for line in self.log.read_text().splitlines()]
                 if self.log.exists() else [])
        return result, calls

    def test_list_exposes_exactly_ten_public_tasks(self):
        result = subprocess.run([JUST, "--list"], cwd=self.root, env=self.env,
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        tasks = [line.strip().split()[0] for line in result.stdout.splitlines()
                 if line.startswith("    ") and line.strip()]
        self.assertEqual(set(tasks), {
            "verify", "verify-full", "docs", "format", "configure", "build",
            "test", "check-core", "bench", "compare"})

    def test_bare_just_runs_only_static_verify(self):
        result, calls = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls, [["bash", "scripts/verify.sh", "--static-only"]])

    def test_verify_and_verify_full_pass_arguments_literally(self):
        arguments = ["--report", ".cache/verify/latest.json", "with space",
                     "$(touch sentinel)", "*", "semi;colon", "`touch sentinel`",
                     "'single'", "line1\nline2"]
        result, calls = self.invoke("verify", *arguments)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls, [[
            "bash", "scripts/verify.sh", "--static-only", *arguments]])
        self.assertFalse((self.root / "sentinel").exists())
        result, calls = self.invoke("verify-full", "--report", ".cache/verify/full.json")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls, [[
            "bash", "scripts/verify.sh", "--full-scan", "--report", ".cache/verify/full.json"]])

    def test_verify_rejects_format_and_write_baseline_via_original_parser(self):
        parser_dir = self.root / "parser"
        parser_dir.mkdir()
        for name in ("verify_static.py", "check_boundaries.py", "check_docs.py"):
            shutil.copyfile(SCRIPTS / name, parser_dir / name)
        entry = str(parser_dir / "verify_static.py")
        cases = [
            ("verify", ["--format", "src/input.cpp"], "--format cannot be combined"),
            ("verify", ["--write-baseline", "reason"], "--write-baseline cannot be combined"),
            ("verify-full", ["--format", "src/input.cpp"], "--format cannot be combined"),
            ("verify-full", ["--write-baseline", "reason"], "--write-baseline cannot be combined"),
        ]
        for recipe, arguments, message in cases:
            with self.subTest(recipe=recipe, arguments=arguments):
                result, calls = self.invoke(recipe, *arguments,
                                            env_extra={"REAL_VERIFY_STATIC": entry})
                self.assertEqual(result.returncode, 2)
                self.assertIn(message, result.stderr)
                flag = "--static-only" if recipe == "verify" else "--full-scan"
                self.assertEqual(calls, [[
                    "bash", "scripts/verify.sh", flag, *arguments]])

    def test_docs_invokes_original_checker(self):
        result, calls = self.invoke("docs")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls, [["python3", "scripts/check_docs.py"]])

    def test_format_requires_explicit_files_and_preserves_arguments(self):
        result, calls = self.invoke("format")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(calls, [])
        files = ["src/a b.cpp", "src/$(touch sentinel).cpp", "src/*.cpp"]
        result, calls = self.invoke("format", *files)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls, [["bash", "scripts/format.sh", *files]])
        self.assertFalse((self.root / "sentinel").exists())

    def test_core_commands_use_expected_literals(self):
        cases = {
            "configure": [["cmake", "-S", ".", "-B", "build/nav-core-release",
                           "-DMA_NAV_WITH_ROS2=OFF", "-DBUILD_TESTING=ON",
                           "-DCMAKE_BUILD_TYPE=Release"]],
            "build": [["cmake", "--build", "build/nav-core-release",
                       "--target", "bench_nav_pipeline", "-j"]],
            "test": [["ctest", "--test-dir", "build/nav-core-release",
                      "-R", "^nav_pipeline_sanity$", "--no-tests=error",
                      "--output-on-failure"]],
        }
        for recipe, expected in cases.items():
            with self.subTest(recipe=recipe):
                result, calls = self.invoke(recipe)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(calls, expected)

    def test_check_core_runs_configure_build_test_in_order_and_stops_on_failure(self):
        result, calls = self.invoke("check-core")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual([call[0] for call in calls], ["cmake", "cmake", "ctest"])
        self.assertEqual(calls[0][1:3], ["-S", "."])
        self.assertEqual(calls[1][1:3], ["--build", "build/nav-core-release"])
        self.assertEqual(calls[2][1:3], ["--test-dir", "build/nav-core-release"])

        result, calls = self.invoke("check-core", fail_tool="cmake",
                                    fail_match="-B", fail_code=7)
        self.assertEqual(result.returncode, 7)
        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0][1:3], ["-S", "."])

        result, calls = self.invoke("check-core", fail_tool="cmake",
                                    fail_match="--build", fail_code=7)
        self.assertEqual(result.returncode, 7)
        self.assertEqual([call[0] for call in calls], ["cmake", "cmake"])

        result, calls = self.invoke("check-core", fail_tool="ctest", fail_code=7)
        self.assertEqual(result.returncode, 7)
        self.assertEqual([call[0] for call in calls], ["cmake", "cmake", "ctest"])

    def test_bench_requires_out_uses_defaults_and_does_not_build(self):
        result, calls = self.invoke("bench")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(calls, [])
        result, calls = self.invoke("bench", ".cache/bench/before/new.json")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls, [[
            "python3", "scripts/run_bench.py",
            "--build-dir", "build/nav-core-release",
            "--out", ".cache/bench/before/new.json",
            "--filter=.*", "--repetitions", "5"]])
        filter_text = "-Needle.*$(touch sentinel)"
        result, calls = self.invoke("bench", ".cache/bench/after/new.json", filter_text)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls, [[
            "python3", "scripts/run_bench.py",
            "--build-dir", "build/nav-core-release",
            "--out", ".cache/bench/after/new.json",
            "--filter=" + filter_text, "--repetitions", "5"]])
        self.assertFalse((self.root / "sentinel").exists())

    def test_compare_is_strict_read_only_and_rejects_extra_switches(self):
        result, calls = self.invoke("compare")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(calls, [])
        result, calls = self.invoke("compare", "before.json")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(calls, [])
        result, calls = self.invoke("compare", "before.json", "after.json",
                                    "--fail-on-regression")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(calls, [])
        result, calls = self.invoke("compare", "before.json", "after.json")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls, [[
            "python3", "scripts/compare_bench.py", "--strict", "--",
            "before.json", "after.json"]])

    def test_compare_propagates_exit_1_and_2_with_diagnostic(self):
        expected = [[
            "python3", "scripts/compare_bench.py", "--strict", "--",
            "before.json", "after.json"]]
        for code in (1, 2):
            with self.subTest(code=code):
                result, calls = self.invoke("compare", "before.json", "after.json",
                                            fail_tool="python3", fail_code=code)
                self.assertEqual(result.returncode, code)
                self.assertIn("fake failure: python3", result.stderr)
                self.assertEqual(calls, expected)

    def test_tool_failures_propagate(self):
        cases = [
            (("verify",), "bash"),
            (("verify-full",), "bash"),
            (("docs",), "python3"),
            (("format", "src/a.cpp"), "bash"),
            (("configure",), "cmake"),
            (("build",), "cmake"),
            (("test",), "ctest"),
            (("bench", ".cache/bench/new.json"), "python3"),
            (("compare", "before.json", "after.json"), "python3"),
        ]
        for args, tool in cases:
            with self.subTest(args=args):
                result, calls = self.invoke(*args, fail_tool=tool, fail_code=7)
                self.assertEqual(result.returncode, 7)
                self.assertIn("fake failure: " + tool, result.stderr)
                self.assertTrue(calls)


if __name__ == "__main__":
    unittest.main()
