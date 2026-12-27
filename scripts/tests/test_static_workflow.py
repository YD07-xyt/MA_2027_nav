"""Isolated NAV fixtures; fake Git/tools, no compilation, ROS, or Git writes."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_boundaries import collect, compare_baseline, local_file


class StaticWorkflowTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        (self.root / ".git").mkdir()
        for name in ("src/ros2", "config", "launch", "scripts/tests", "bin"):
            (self.root / name).mkdir(parents=True)
        for name in ("verify_static.py", "check_boundaries.py", "check_docs.py", "verify.sh", "format.sh"):
            shutil.copyfile(Path(__file__).resolve().parents[1] / name, self.root / "scripts" / name)
        (self.root / "src/input.hpp").write_text("int value;\n")
        (self.root / "config/input.yml").write_text("value: 1\n")
        (self.root / "launch/run.launch.py").write_text("raise RuntimeError('must not execute launch')\n")
        (self.root / "package.xml").write_text("<package/>\n")
        (self.root / ".clang-format").write_text("BasedOnStyle: LLVM\n")
        (self.root / "CMakeLists.txt").write_text("project(nav)\n")
        (self.root / "README.md").write_text("# fixture\n")
        (self.root / "scripts/static_baseline.json").write_text(
            '{"schema":1,"entries":{},"revision":"fixture","reason":"isolated test"}')
        fixture_tests = {
            "test_static_workflow.py": (
                "import unittest\n"
                "class StaticWorkflowTest(unittest.TestCase):\n"
                "    def test_default_static_is_read_only_and_does_not_execute_launch(self): pass\n"),
            "test_compare_bench.py": (
                "import unittest\n"
                "class CompareBenchTest(unittest.TestCase):\n"
                "    def test_compare_aggregates_and_unit_normalization(self): pass\n"),
            "test_run_bench.py": (
                "import unittest\n"
                "class RunBenchTest(unittest.TestCase):\n"
                "    def test_default_run_writes_enriched_report(self): pass\n"),
        }
        for name, text in fixture_tests.items():
            (self.root / "scripts/tests" / name).write_text(text)
        self.log = self.root / "tool_calls.jsonl"
        stub = f'''#!{sys.executable}
import json, os, pathlib, sys
name=pathlib.Path(sys.argv[0]).name
with open(os.environ["TOOL_LOG"], "a") as f:
    f.write(json.dumps([name, *sys.argv[1:]])+"\\n")
if name == "clang-format":
    if "--version" in sys.argv:
        print("clang-format version " + os.environ.get("FORMAT_VERSION", "18.1.8"))
    elif os.environ.get("FAIL_FORMAT"):
        sys.exit(7)
    elif "-i" not in sys.argv:
        path=pathlib.Path(sys.argv[-1])
        offset=os.environ.get("FORMAT_OFFSET")
        print("<replacements>" + (f'<replacement offset="{{offset}}" length="0"> </replacement>' if offset else "") + "</replacements>")
elif name == "git":
    if sys.argv[1] == "show":
        old=os.environ.get("HEAD_TEXT")
        if old is None: sys.exit(128)
        print(old, end="")
    elif sys.argv[1] == "log": print("a"*40)
    elif sys.argv[1] not in {{"status", "ls-tree"}}: sys.exit(99)
else:
    sys.exit(98)
'''
        for name in ("git", "clang-format", "cmake", "ninja", "colcon", "make", "clang-tidy"):
            path = self.root / "bin" / name
            path.write_text(stub)
            path.chmod(0o755)
        self.env = dict(os.environ, PATH=f"{self.root / 'bin'}:{os.environ['PATH']}",
                        TOOL_LOG=str(self.log), PYTHONDONTWRITEBYTECODE="1")
        for key in ("HEAD_TEXT", "FORMAT_OFFSET", "FAIL_FORMAT", "FORMAT_VERSION"):
            self.env.pop(key, None)

    def invoke(self, *args, **env):
        protected = {str(p.relative_to(self.root)): p.read_bytes() for name in ("src", "config", "launch")
                     for p in (self.root / name).rglob("*") if p.is_file() and not p.is_symlink()}
        result = subprocess.run(["bash", str(self.root / "scripts/verify.sh"), *args],
                                cwd=self.root.parent, env=dict(self.env, **env), capture_output=True, text=True)
        for name, content in protected.items():
            self.assertEqual((self.root / name).read_bytes(), content)
        calls = [json.loads(line) for line in self.log.read_text().splitlines()] if self.log.exists() else []
        self.assertFalse(any(call[0] in {"cmake", "ninja", "colcon", "make", "clang-tidy"} for call in calls))
        return result

    def test_default_static_is_read_only_and_does_not_execute_launch(self):
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("build/runtime/sanitizers NOT_VERIFIED", result.stdout)

    def test_empty_cpp_is_valid_and_parent_git_is_not_discovered(self):
        (self.root / "src/empty.cpp").touch()
        self.assertEqual(self.invoke("--full-scan").returncode, 0)
        (self.root / ".git").rmdir()
        self.assertEqual(self.invoke().returncode, 1)

    def test_rejects_build_options_before_invoking_tools(self):
        for option in ("--with-ros2", "--tsan", "--benchmark", "--build"):
            result = self.invoke(option)
            self.assertEqual(result.returncode, 2)
        self.assertFalse(self.log.exists())

    def test_duplicate_yaml_and_invalid_launch_or_xml_fail(self):
        cases = {"config/input.yml": "key: 1\nkey: 2\n", "launch/run.launch.py": "def (\n",
                 "package.xml": "<package>"}
        for name, broken in cases.items():
            with self.subTest(name=name):
                path = self.root / name
                original = path.read_text()
                path.write_text(broken)
                self.assertEqual(self.invoke().returncode, 1)
                path.write_text(original)

    def test_empty_or_missing_scope_fails(self):
        (self.root / "src/input.hpp").unlink()
        self.assertEqual(self.invoke().returncode, 1)
        shutil.rmtree(self.root / "src")
        self.assertEqual(self.invoke().returncode, 1)

    def test_core_ros_is_rejected_but_ros_entry_is_allowed(self):
        (self.root / "src/ma_nav.cpp").write_text('#include <rclcpp/rclcpp.hpp>\n')
        (self.root / "src/ros2/node.cpp").write_text('#include <nav_msgs/msg/path.hpp>\n')
        self.assertEqual(self.invoke().returncode, 0)
        (self.root / "src/input.hpp").write_text('#include <sensor_msgs/msg/point_cloud2.hpp>\n')
        self.assertEqual(self.invoke().returncode, 1)

    def test_parent_and_external_symlink_are_rejected(self):
        with self.assertRaises(ValueError):
            local_file(self.root, "src/../../external.hpp")
        (self.root / "src/external.hpp").symlink_to(Path(__file__))
        self.assertEqual(self.invoke().returncode, 1)

    def test_excluded_build_tree_is_not_scanned(self):
        path = self.root / "src/build"
        path.mkdir()
        (path / "invalid.yaml").write_text("x: [")
        self.assertEqual(self.invoke().returncode, 0)

    def test_baseline_records_debt_and_full_scan_still_fails(self):
        (self.root / "src/input.hpp").write_text('#include <rclcpp/rclcpp.hpp>\n')
        self.assertEqual(self.invoke("--write-baseline", "test fixture only").returncode, 0)
        self.assertEqual(self.invoke().returncode, 0)
        self.assertEqual(self.invoke("--full-scan").returncode, 1)
        with (self.root / "src/input.hpp").open("a") as stream:
            stream.write('#include <rclcpp/rclcpp.hpp>\n')
        self.assertEqual(self.invoke().returncode, 1)

    def test_baseline_handles_moved_lines_without_allowing_new_duplicates(self):
        finding = {"key": "rule:path:hash", "line": 3}
        self.assertEqual(compare_baseline([finding], {finding["key"]: 1}), [])
        self.assertEqual(len(compare_baseline([finding, finding], {finding["key"]: 1})), 1)

    def test_new_and_changed_line_formatting_fail_but_untouched_lines_do_not(self):
        self.assertEqual(self.invoke(FORMAT_OFFSET="1").returncode, 1)
        path = self.root / "src/input.hpp"
        path.write_text("int value;\nint next;\n")
        self.assertEqual(self.invoke(HEAD_TEXT="int value;\n", FORMAT_OFFSET="1").returncode, 0)
        self.assertEqual(self.invoke(HEAD_TEXT="int value;\n", FORMAT_OFFSET="12").returncode, 1)
        self.assertEqual(self.invoke("--full-scan", HEAD_TEXT="int value;\nint next;\n", FORMAT_OFFSET="1").returncode, 1)

    def test_tool_failure_and_wrong_version_propagate(self):
        self.assertEqual(self.invoke(FAIL_FORMAT="1").returncode, 1)
        self.assertEqual(self.invoke(FORMAT_VERSION="14.0.0").returncode, 1)

    def test_missing_local_style_and_test_suite_fail(self):
        path = self.root / ".clang-format"
        path.unlink()
        self.assertEqual(self.invoke().returncode, 1)
        path.write_text("BasedOnStyle: LLVM\n")
        (self.root / "scripts/tests/test_run_bench.py").unlink()
        self.assertEqual(self.invoke().returncode, 1)

    def test_report_must_stay_in_local_artifact_directory(self):
        self.assertEqual(self.invoke("--report", "report.json").returncode, 1)
        self.assertFalse(self.log.exists())
        self.assertEqual(self.invoke("--report", "").returncode, 1)
        self.assertFalse(self.log.exists())
        self.assertEqual(self.invoke("--report", ".cache/verify/report.json").returncode, 0)
        self.assertTrue((self.root / ".cache/verify/report.json").is_file())

    def test_failed_tool_replaces_existing_report_with_non_pass_status(self):
        report = self.root / ".cache/verify/report.json"
        report.parent.mkdir(parents=True)
        for key in ("FAIL_FORMAT", "FORMAT_VERSION"):
            with self.subTest(key=key):
                report.write_text('{"status": "PASS"}\n')
                result = self.invoke("--report", ".cache/verify/report.json", **{key: "1" if key == "FAIL_FORMAT" else "14.0.0"})
                self.assertEqual(result.returncode, 1)
                self.assertEqual(json.loads(report.read_text())["status"], "NOT_VERIFIED")

    def test_report_empty_cannot_mix_with_write_baseline_or_format(self):
        for args in (
            ("--write-baseline", "reason", "--report", ""),
            ("--format", "src/input.hpp", "--report", ""),
        ):
            with self.subTest(args=args):
                self.assertEqual(self.invoke(*args).returncode, 2)
        self.assertFalse(self.log.exists())

    def test_format_requires_explicit_local_source_files(self):
        for args in ([], ["../external.hpp"], ["config/input.yml"]):
            result = subprocess.run(["bash", str(self.root / "scripts/format.sh"), *args],
                                    env=self.env, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)

    def test_write_baseline_rejects_mixed_options_and_blank_reason(self):
        baseline = self.root / "scripts/static_baseline.json"
        original = baseline.read_bytes()
        for args in (
            ("--write-baseline", "   "),
            ("--write-baseline", ""),
            ("--write-baseline", "reason", "--static-only"),
            ("--write-baseline", "reason", "--full-scan"),
            ("--write-baseline", "reason", "--report", ".cache/verify/report.json"),
            ("--write-baseline", "reason", "--format", "src/input.hpp"),
            ("--format", "src/input.hpp", "--write-baseline", "reason"),
        ):
            with self.subTest(args=args):
                self.assertEqual(self.invoke(*args).returncode, 2)
        self.assertFalse(self.log.exists())
        self.assertEqual(baseline.read_bytes(), original)
        for overrides in ({"reason": "   "}, {"reason": None}, {"reason": 123},
                          {"revision": None}, {"revision": 42}):
            with self.subTest(overrides=overrides):
                payload = {"schema": 1, "entries": {}, "revision": "fixture", "reason": "ok"}
                payload.update(overrides)
                baseline.write_text(json.dumps(payload))
                self.assertEqual(self.invoke().returncode, 1)

    def test_missing_baseline_entries_reported_without_rewriting_baseline(self):
        baseline = self.root / "scripts/static_baseline.json"
        key = "core-ros-reference:src/gone.hpp:dead"
        baseline.write_text(json.dumps({
            "schema": 1, "entries": {key: 2}, "revision": "fixture", "reason": "isolated test"}))
        before = baseline.read_bytes()
        result = self.invoke("--report", ".cache/verify/report.json")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(baseline.read_bytes(), before)
        self.assertIn(key, result.stdout)
        report = json.loads((self.root / ".cache/verify/report.json").read_text())
        self.assertEqual(report["missing_baseline"], [{"key": key, "count": 2}])

    def test_workspace_digest_tracks_uncommitted_checked_content(self):
        report = self.root / ".cache/verify/report.json"
        self.assertEqual(self.invoke("--report", ".cache/verify/report.json").returncode, 0)
        first = json.loads(report.read_text())["workspace_digest"]
        self.assertEqual(len(first), 64)
        (self.root / "src/input.hpp").write_text("int value;\nint changed;\n")
        self.assertEqual(self.invoke("--report", ".cache/verify/report.json").returncode, 0)
        second = json.loads(report.read_text())["workspace_digest"]
        self.assertNotEqual(first, second)
        (self.root / "README.md").write_text("# NAV\n")
        self.assertEqual(self.invoke("--report", ".cache/verify/report.json").returncode, 0)
        third = json.loads(report.read_text())["workspace_digest"]
        self.assertNotEqual(second, third)

    def test_tool_tests_must_execute_and_failures_propagate(self):
        fixture = self.root / "scripts/tests/test_run_bench.py"
        prefix = "import unittest\nclass RunBenchTest(unittest.TestCase):\n"
        method = "    def test_default_run_writes_enriched_report(self): "
        fixture.write_text(prefix + "    def test_other(self): pass\n")
        self.assertEqual(self.invoke().returncode, 1)
        fixture.write_text(prefix + "    @unittest.skip('skipped')\n" + method + "pass\n")
        result = self.invoke()
        self.assertEqual(result.returncode, 1)
        self.assertIn("skipped", result.stderr.lower())
        fixture.write_text(prefix + method + "self.fail('native failure')\n")
        result = self.invoke()
        self.assertEqual(result.returncode, 1)
        self.assertIn("native failure", result.stderr)
        fixture.write_text(
            prefix
            + "    @classmethod\n"
            + "    def setUpClass(cls): raise unittest.SkipTest('class skipped')\n"
            + method + "pass\n")
        result = self.invoke()
        self.assertEqual(result.returncode, 1)
        self.assertIn("did not succeed", result.stderr)

    def test_markdown_links_checked_for_selected_navigation_docs_only(self):
        docs = self.root / "docs"
        (docs / "rules").mkdir(parents=True)
        (docs / "engineering").mkdir()
        (self.root / "images").mkdir()
        (self.root / "images/pic.png").write_bytes(b"png")
        (self.root / "AGENTS.md").write_text("[workflow](docs/WORKFLOW.md#section)\n")
        (self.root / "README.md").write_text(
            "![image](images/pic.png)\n"
            "[workflow](docs/开发工作流.md#section)\n"
            "[external](https://example.com/missing.md)\n"
            "[anchor](#local)\n"
            "```md\n[broken in fence](missing.md)\n```\n"
            "`[broken inline](missing.md)`\n")
        (self.root / "src/AGENTS.md").write_text("[root](../AGENTS.md)\n")
        (self.root / "src/ros2/AGENTS.md").write_text("[root](../../AGENTS.md#x)\n")
        (docs / "WORKFLOW.md").write_text("[rules](rules/interfaces.md)\n")
        (docs / "ARCHITECTURE.md").write_text("[code](../src/input.hpp)\n")
        (docs / "TOOLCHAIN.md").write_text("[workflow](WORKFLOW.md)\n")
        (docs / "STANDARD_GAPS.md").write_text("[workflow](../docs/WORKFLOW.md)\n")
        (docs / "开发工作流.md").write_text("[root](../AGENTS.md)\n")
        (docs / "rules/interfaces.md").write_text("[architecture](../ARCHITECTURE.md)\n")
        (docs / "rules/yaml_params.md").write_text("[toolchain](../TOOLCHAIN.md)\n")
        (docs / "engineering/broken.md").write_text("[broken](missing.md)\n")
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_markdown_link_failures_reject_broken_escape_and_symlink(self):
        docs = self.root / "docs"
        (docs / "rules").mkdir(parents=True)
        (self.root / "AGENTS.md").write_text("# root\n")
        workflow = docs / "WORKFLOW.md"
        valid = "[root](../AGENTS.md)\n"
        workflow.write_text(valid)
        self.assertEqual(self.invoke().returncode, 0)
        for text in ("[missing](missing.md)\n", "[escape](../../external.md)\n"):
            with self.subTest(text=text):
                workflow.write_text(text)
                self.assertEqual(self.invoke().returncode, 1)
        target = docs / "target.md"
        target.write_text("# target\n")
        link = docs / "linked.md"
        link.symlink_to(target.name)
        workflow.write_text("[symlink](linked.md)\n")
        self.assertEqual(self.invoke().returncode, 1)
        link.unlink()
        (docs / "rules/interfaces.md").write_text("[missing](missing.md)\n")
        workflow.write_text(valid)
        self.assertEqual(self.invoke().returncode, 1)

    def test_all_required_navigation_docs_missing_fails(self):
        (self.root / "README.md").unlink()
        self.assertEqual(self.invoke().returncode, 1)


if __name__ == "__main__":
    unittest.main()
