#!/usr/bin/env python3
"""Self-contained static entry point. Every subprocess is a read-only tool or Python test."""

import argparse
from collections import Counter
import difflib
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

from check_boundaries import (CPP_SUFFIXES, ROOT, collect, compare_baseline, local_file)
from check_docs import check_docs

BASELINE = ROOT / "scripts/static_baseline.json"
REQUIRED_TOOL_TESTS = (
    "test_static_workflow.StaticWorkflowTest.test_default_static_is_read_only_and_does_not_execute_launch",
    "test_compare_bench.CompareBenchTest.test_compare_aggregates_and_unit_normalization",
    "test_run_bench.RunBenchTest.test_default_run_writes_enriched_report",
)


def missing_baseline_entries(findings, baseline):
    remaining = Counter(baseline)
    for finding in findings:
        if remaining[finding["key"]] > 0:
            remaining[finding["key"]] -= 1
    return [{"key": key, "count": count}
            for key, count in sorted(remaining.items()) if count > 0]


def flatten_suite(suite):
    for item in suite:
        if isinstance(item, unittest.TestSuite):
            yield from flatten_suite(item)
        else:
            yield item


class RecordingTestResult(unittest.TextTestResult):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.successful_ids = set()

    def addSuccess(self, test):
        self.successful_ids.add(test.id())
        super().addSuccess(test)


def run_tool_tests():
    tests_dir = local_file(ROOT, "scripts/tests")
    if not tests_dir.is_dir():
        raise ValueError("no verification tool tests found")
    added = []
    for path in (local_file(ROOT, "scripts"), tests_dir):
        value = str(path)
        if value not in sys.path:
            sys.path.insert(0, value)
            added.append(value)
    previous_cwd = Path.cwd()
    try:
        os.chdir(ROOT)
        suite = unittest.defaultTestLoader.discover(
            str(tests_dir), pattern="test_*.py", top_level_dir=str(tests_dir))
        collected = {test.id() for test in flatten_suite(suite)}
        missing = [test_id for test_id in REQUIRED_TOOL_TESTS if test_id not in collected]
        if missing:
            raise ValueError("required verification tool tests not collected: " + ", ".join(missing))
        result = unittest.TextTestRunner(
            verbosity=1, resultclass=RecordingTestResult).run(suite)
    finally:
        os.chdir(previous_cwd)
        for value in added:
            if value in sys.path:
                sys.path.remove(value)
    not_succeeded = [test_id for test_id in REQUIRED_TOOL_TESTS
                     if test_id not in result.successful_ids]
    if not_succeeded:
        raise ValueError("required verification tool tests did not succeed: "
                         + ", ".join(not_succeeded))
    if result.testsRun == 0:
        raise ValueError("no verification tool tests executed")
    if not result.wasSuccessful():
        raise ValueError("verification tool tests failed")


def valid_baseline_text(value):
    return isinstance(value, str) and bool(value.strip())


def local_report_path(report):
    if not isinstance(report, str) or not report.strip():
        raise ValueError("report path must be under .cache/verify/")
    path = local_file(ROOT, report)
    path.relative_to(ROOT / ".cache/verify")
    return path


def write_report(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n")


def workspace_digest(revision, paths):
    digest = hashlib.sha256()
    digest.update(b"revision\0" + revision.encode("utf-8") + b"\n")
    unique = {}
    for path in paths:
        relative = path.relative_to(ROOT).as_posix()
        unique[relative] = path
    for relative in sorted(unique):
        data = unique[relative].read_bytes()
        digest.update(relative.encode("utf-8") + b"\0" + hashlib.sha256(data).digest() + b"\n")
    return digest.hexdigest()


def run(args, **kwargs):
    return subprocess.run(args, cwd=ROOT, check=True, **kwargs)


def require_format():
    if not local_file(ROOT, ".clang-format").is_file():
        raise ValueError("NAV .clang-format missing; parent configuration discovery is disabled")
    executable = shutil.which("clang-format")
    if not executable:
        raise ValueError("required tool missing: clang-format 18")
    version = run([executable, "--version"], capture_output=True, text=True).stdout
    if not re.search(r"version 18\.", version):
        raise ValueError(f"expected clang-format 18, got: {version.strip()}")
    return executable


def git_bytes(*args):
    return run(["git", *args], capture_output=True).stdout


def changed_lines(path, text):
    relative = path.relative_to(ROOT).as_posix()
    # Compare the final working tree with HEAD, covering staged and unstaged edits.
    proc = subprocess.run(["git", "show", f"HEAD:{relative}"], cwd=ROOT, capture_output=True)
    if proc.returncode:
        # Only a genuinely new file may use whole-file checking; Git failure is fatal.
        git_bytes("log", "-1", "--format=%H")
        tracked = git_bytes("ls-tree", "-z", "HEAD", "--", relative)
        if tracked:
            raise ValueError(f"cannot read HEAD version: {relative}")
        return None
    old = proc.stdout.decode("utf-8").splitlines(keepends=True)
    new = text.splitlines(keepends=True)
    changed = set()
    for kind, _, _, start, end in difflib.SequenceMatcher(None, old, new, autojunk=False).get_opcodes():
        if kind != "equal":
            changed.update(range(max(1, start + 1), max(start + 1, end) + 1))
    return changed


def format_findings(executable, path, full):
    data = path.read_bytes()
    if not data:
        return [], 0
    lines = None if full else changed_lines(path, data.decode("utf-8"))
    if lines == set():
        return [], 0
    xml = run([executable, "--output-replacements-xml", str(path)], capture_output=True).stdout
    document = ET.fromstring(xml)
    if document.get("incomplete_format") == "true":
        raise ValueError(f"incomplete clang-format result: {path.relative_to(ROOT)}")
    problems, historical = [], 0
    for replacement in document.findall("replacement"):
        offset, length = int(replacement.attrib["offset"]), int(replacement.attrib["length"])
        start = data[:offset].count(b"\n") + 1
        end = start + data[offset:offset + length].count(b"\n")
        if lines is None or any(line in lines for line in range(start, end + 1)):
            problems.append(f"{path.relative_to(ROOT)}:{start}: formatting")
        else:
            historical += 1
    return problems, historical


def main():
    parser = argparse.ArgumentParser(description="NAV static checks; builds are not implemented or authorized here")
    parser.add_argument("--static-only", action="store_true")
    parser.add_argument("--full-scan", action="store_true")
    parser.add_argument("--report", help="JSON output under .cache/verify/")
    parser.add_argument("--write-baseline", metavar="REASON", help="explicitly record current heuristic debt")
    parser.add_argument("--format", nargs="+", metavar="FILE", help="explicitly format named NAV C++ files")
    args = parser.parse_args()
    verification = args.static_only or args.full_scan or args.report is not None
    if args.format and (verification or args.write_baseline is not None):
        parser.error("--format cannot be combined with verification options")
    if args.write_baseline is not None and verification:
        parser.error("--write-baseline cannot be combined with verification options")
    if args.write_baseline is not None and not args.write_baseline.strip():
        parser.error("--write-baseline requires a non-blank reason")
    report = None
    if args.report is not None:
        report = local_report_path(args.report)
        write_report(report, {
            "status": "NOT_VERIFIED",
            "scope": "full" if args.full_scan else "incremental",
            "revision": None,
            "workspace_digest": None,
            "runtime_tests": "NOT_VERIFIED",
            "build": "NOT_VERIFIED",
        })
    if not (ROOT / ".git").exists():
        raise ValueError("NAV root must contain its own .git; parent repository discovery is disabled")
    executable = require_format()
    if args.format:
        paths = [local_file(ROOT, path) for path in args.format]
        for path in paths:
            if not path.is_file() or path.suffix not in CPP_SUFFIXES or path.relative_to(ROOT).parts[0] != "src":
                raise ValueError(f"format expects explicit src/ C++ files: {path}")
            if any(part in {"3rd", "third_party", "build", "install", "log"} for part in path.relative_to(ROOT).parts):
                raise ValueError(f"excluded format path: {path}")
        run([executable, "-i", *map(str, paths)])
        return 0
    files, errors, findings = collect(ROOT)
    git_bytes("status", "--porcelain")  # Root must be a usable Git repository.
    revision = git_bytes("log", "-1", "--format=%H").decode().strip()
    if args.write_baseline is not None:
        local_file(ROOT, BASELINE)
        if errors:
            raise ValueError("syntax errors cannot be baselined: " + "\n".join(errors))
        payload = {"schema": 1, "revision": revision, "reason": args.write_baseline.strip(),
                   "entries": dict(Counter(item["key"] for item in findings)), "findings": findings}
        BASELINE.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n")
        print(f"Recorded {len(findings)} heuristic findings in scripts/static_baseline.json; no format/syntax exemptions.")
        return 0
    local_file(ROOT, BASELINE)
    baseline = json.loads(BASELINE.read_text())
    if (baseline.get("schema") != 1 or not isinstance(baseline.get("entries"), dict)
            or any(not isinstance(value, int) or value < 1 for value in baseline["entries"].values())
            or not valid_baseline_text(baseline.get("reason"))
            or not valid_baseline_text(baseline.get("revision"))):
        raise ValueError("invalid baseline schema")
    new = compare_baseline(findings, baseline["entries"])
    missing = missing_baseline_entries(findings, baseline["entries"])
    doc_paths, doc_errors = check_docs(ROOT)
    format_errors, historical = [], 0
    for path in files:
        if path.suffix in CPP_SUFFIXES:
            problems, old = format_findings(executable, path, args.full_scan)
            format_errors.extend(problems)
            historical += old
    # Parse Python without executing launch/doc extraction or generating bytecode.
    import ast
    script_paths = sorted((ROOT / "scripts").rglob("*.py"))
    for path in script_paths:
        local_file(ROOT, path)
        ast.parse(path.read_text(), filename=str(path))
    run_tool_tests()
    digest = workspace_digest(revision, [*files, *doc_paths, *script_paths,
                                         BASELINE, ROOT / ".clang-format"])
    blocked_findings = findings if args.full_scan else new
    passed = not errors and not doc_errors and not format_errors and not blocked_findings
    result = {"status": "PASS" if passed else "NEEDS_FIX", "scope": "full" if args.full_scan else "incremental",
              "revision": revision, "workspace_digest": digest, "scanned_files": len(files),
              "docs_checked": len(doc_paths), "syntax_errors": errors, "doc_errors": doc_errors,
              "heuristic_findings": findings, "new_findings": new,
              "missing_baseline": missing, "format_errors": format_errors,
              "historical_format_replacements_in_changed_files": historical,
              "runtime_tests": "NOT_VERIFIED", "build": "NOT_VERIFIED"}
    print(f"Scanned {len(files)} NAV files; docs checked={len(doc_paths)}; heuristic debt={len(findings)}, "
          f"new={len(new)}, missing baseline={sum(item['count'] for item in missing)}, "
          f"format failures={len(format_errors)}, doc failures={len(doc_errors)}")
    print(f"Heuristic baseline: {baseline['revision']}; {baseline['reason']}")
    print(f"Workspace digest: {digest}")
    if missing:
        print("Baseline entries no longer observed (baseline not modified):")
        for item in missing[:30]:
            print(f"  {item['key']} x{item['count']}")
    for error in errors + doc_errors + format_errors[:30]:
        print(error)
    for finding in findings[:30]:
        state = "NEW" if finding in new else "BASELINE"
        print(f"[{state}] {finding['path']}:{finding['line']}: {finding['rule']}: {finding['code']}")
    if report is not None:
        write_report(report, result)
    print(f"{result['status']}: {result['scope']} static gate only; build/runtime/sanitizers NOT_VERIFIED.")
    return 0 if passed else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, subprocess.CalledProcessError, ET.ParseError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        sys.exit(1)
