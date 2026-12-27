#!/usr/bin/env python3
"""Collect a validated, protocol-tagged Google Benchmark report.

Invokes an already-built <build-dir>/src/test/bench_nav_pipeline without
building anything. Raw benchmark JSON is written to a fresh temporary directory
under .cache/bench, validated, enriched with context metadata, and only then
written to a new path under .cache/bench. Standard library only.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
from typing import Any
import uuid

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_BUILD_DIR = "build/ma_nav"
DEFAULT_FILTER = ".*"
DEFAULT_REPETITIONS = 5
BENCH_REL = Path("src/test/bench_nav_pipeline")
BENCH_SOURCE = "src/test/src/bench_nav_pipeline.cpp"
HASH_FILES = {
    "config": ("config/map.yaml", "config/planner.yaml"),
    "map": ("images/rmuc2024.png", "map/rmuc2027.pgm", "map/rmuc2027.yaml"),
}
OPTIONAL_HASH_FILES = {"map": ("map/rmuc2027.terrain.bin",)}
CXX_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx"}
KEY_CMAKE_FILES = (
    "CMakeLists.txt",
    "src/utils/CMakeLists.txt",
    "src/map/CMakeLists.txt",
    "src/test/CMakeLists.txt",
)


class RunBenchError(RuntimeError):
    """Raised for invalid inputs, build metadata, reports, or output paths."""


def positive_int(text: str) -> int:
    try:
        value = int(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"expected positive integer, got {text!r}") from exc
    if value <= 0:
        raise argparse.ArgumentTypeError(f"expected positive integer, got {text!r}")
    return value


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    try:
        with path.open("rb") as handle:
            for chunk in iter(lambda: handle.read(1 << 20), b""):
                digest.update(chunk)
    except OSError as exc:
        raise RunBenchError(f"cannot read {path}: {exc}") from exc
    return digest.hexdigest()


def compute_nav_protocol(inputs: dict[str, Any]) -> str:
    canonical = json.dumps(inputs, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    return "sha256:" + hashlib.sha256(canonical).hexdigest()


def current_cpu_affinity() -> list[int] | None:
    try:
        return sorted(os.sched_getaffinity(0))
    except (AttributeError, OSError):
        return None


def reject_symlinks(root: Path, path: Path, label: str) -> Path:
    root = Path(os.path.normpath(str(root)))
    candidate = path if path.is_absolute() else root / path
    candidate = Path(os.path.normpath(str(candidate)))
    try:
        rel = candidate.relative_to(root)
    except ValueError as exc:
        raise RunBenchError(f"{label} escapes repository root: {candidate}") from exc
    if root.is_symlink():
        raise RunBenchError(f"symlink not allowed for repository root: {root}")
    cur = root
    for part in rel.parts:
        cur = cur / part
        if cur.is_symlink():
            raise RunBenchError(f"symlink not allowed in {label}: {cur}")
    return candidate


def collect_git_state(root: Path) -> dict[str, Any]:
    env = dict(os.environ)
    for key in (
        "GIT_DIR",
        "GIT_WORK_TREE",
        "GIT_COMMON_DIR",
        "GIT_OBJECT_DIRECTORY",
        "GIT_ALTERNATE_OBJECT_DIRECTORIES",
        "GIT_INDEX_FILE",
    ):
        env.pop(key, None)
    env["GIT_OPTIONAL_LOCKS"] = "0"
    env["GIT_DISCOVERY_ACROSS_FILESYSTEM"] = "0"
    env["GIT_CEILING_DIRECTORIES"] = str(root.parent)

    def git(*args: str) -> subprocess.CompletedProcess[bytes]:
        return subprocess.run(
            ["git", "-C", str(root), *args],
            capture_output=True,
            check=False,
            env=env,
        )

    revision = None
    workspace_dirty = None
    workspace_status: list[str] = []
    rev = git("rev-parse", "HEAD")
    if rev.returncode == 0:
        text = rev.stdout.decode("utf-8", errors="replace").strip()
        if text:
            revision = text
    status = git("status", "--porcelain=v1")
    if status.returncode == 0:
        workspace_status = status.stdout.decode("utf-8", errors="replace").splitlines()
        workspace_dirty = bool(workspace_status)
    return {
        "revision": revision,
        "workspace_dirty": workspace_dirty,
        "workspace_status": workspace_status,
    }


def validate_out_path(root: Path, raw_out: str) -> Path:
    if not raw_out or not raw_out.strip():
        raise RunBenchError("--out must not be empty")
    raw = Path(raw_out)
    candidate = raw if raw.is_absolute() else root / raw
    candidate = Path(os.path.normpath(str(candidate)))
    allowed = root / ".cache" / "bench"
    try:
        rel = candidate.relative_to(allowed)
    except ValueError as exc:
        raise RunBenchError(f"--out must stay under {allowed}: {candidate}") from exc
    if not rel.parts:
        raise RunBenchError(f"--out must name a file under {allowed}")
    reject_symlinks(root, candidate, "--out")
    cur = allowed
    for part in rel.parts[:-1]:
        cur = cur / part
        if cur.exists() and not cur.is_dir():
            raise RunBenchError(f"--out parent is not a directory: {cur}")
    if os.path.lexists(candidate):
        raise RunBenchError(f"refusing to overwrite existing output: {candidate}")
    return candidate


def write_new_output(root: Path, path: Path, report: dict[str, Any]) -> None:
    content = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        raise RunBenchError(f"cannot create output directory {path.parent}: {exc}") from exc
    reject_symlinks(root, path, "--out")
    if os.path.lexists(path):
        raise RunBenchError(f"refusing to overwrite existing output: {path}")
    created = False
    try:
        with path.open("x", encoding="utf-8") as handle:
            created = True
            handle.write(content)
            handle.flush()
    except FileExistsError as exc:
        raise RunBenchError(f"refusing to overwrite existing output: {path}") from exc
    except OSError as exc:
        if created:
            try:
                path.unlink(missing_ok=True)
            except OSError:
                pass
        raise RunBenchError(f"failed to write output {path}: {exc}") from exc


def read_cmake_cache(root: Path, path: Path) -> dict[str, str]:
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise RunBenchError(f"cannot read CMakeCache.txt {path}: {exc}") from exc
    values: dict[str, str] = {}
    for line in text.splitlines():
        if not line or line.startswith(("//", "#")) or "=" not in line:
            continue
        left, value = line.split("=", 1)
        if ":" in left:
            values[left.split(":", 1)[0]] = value
    raw_home = values.get("CMAKE_HOME_DIRECTORY")
    if not raw_home:
        raise RunBenchError("CMakeCache.txt missing CMAKE_HOME_DIRECTORY")
    home = Path(raw_home)
    if not home.is_absolute():
        home = root / home
    expected = Path(os.path.realpath(str(root)))
    actual = Path(os.path.realpath(str(home)))
    if actual != expected:
        raise RunBenchError(f"CMakeCache source directory mismatch: cache={actual}, expected={expected}")
    return values


def validate_build(root: Path, raw_build_dir: str) -> tuple[Path, Path]:
    if not raw_build_dir or not raw_build_dir.strip():
        raise RunBenchError("--build-dir must not be empty")
    raw = Path(raw_build_dir)
    build_dir = Path(os.path.normpath(str(raw if raw.is_absolute() else root / raw)))
    allowed = root / "build"
    try:
        build_dir.relative_to(allowed)
    except ValueError as exc:
        raise RunBenchError(f"--build-dir must stay under {allowed}: {build_dir}") from exc
    reject_symlinks(root, build_dir, "--build-dir")
    if not build_dir.is_dir():
        raise RunBenchError(f"build directory not found: {build_dir}")
    binary = build_dir / BENCH_REL
    for path, label in (
        (build_dir / "CMakeCache.txt", "CMakeCache.txt"),
        (build_dir / "compile_commands.json", "compile_commands.json"),
        (binary, "benchmark binary"),
    ):
        reject_symlinks(root, path, label)
    if not (build_dir / "CMakeCache.txt").is_file():
        raise RunBenchError(f"CMakeCache.txt not found: {build_dir / 'CMakeCache.txt'}")
    if not (build_dir / "compile_commands.json").is_file():
        raise RunBenchError(f"compile_commands.json not found: {build_dir / 'compile_commands.json'}")
    if not binary.is_file():
        raise RunBenchError(f"benchmark binary not found: {binary}")
    if not os.access(binary, os.X_OK):
        raise RunBenchError(f"benchmark binary is not executable: {binary}")
    return build_dir, binary


def build_metadata(cache: dict[str, str]) -> dict[str, Any]:
    build_type = cache.get("CMAKE_BUILD_TYPE", "")
    suffix = build_type.upper()
    return {
        "build_type": build_type,
        "generator": cache.get("CMAKE_GENERATOR", ""),
        "c_compiler": cache.get("CMAKE_C_COMPILER", ""),
        "cxx_compiler": cache.get("CMAKE_CXX_COMPILER", ""),
        "c_flags": cache.get("CMAKE_C_FLAGS", ""),
        "cxx_flags": cache.get("CMAKE_CXX_FLAGS", ""),
        "config_flags": {
            "c": cache.get(f"CMAKE_C_FLAGS_{suffix}", "") if suffix else "",
            "cxx": cache.get(f"CMAKE_CXX_FLAGS_{suffix}", "") if suffix else "",
            "exe_linker": cache.get(f"CMAKE_EXE_LINKER_FLAGS_{suffix}", "") if suffix else "",
        },
        "exe_linker_flags": cache.get("CMAKE_EXE_LINKER_FLAGS", ""),
        "cmake_options": {key: cache[key] for key in sorted(cache) if key.startswith("MA_NAV_")},
    }


def collect_compile_options(root: Path, path: Path) -> list[dict[str, Any]]:
    try:
        entries = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise RunBenchError(f"cannot parse compile_commands.json {path}: {exc}") from exc
    if not isinstance(entries, list):
        raise RunBenchError(f"compile_commands.json must contain a list: {path}")
    root_real = Path(os.path.realpath(str(root)))
    collected: list[dict[str, Any]] = []
    found_bench = False
    for index, entry in enumerate(entries):
        if not isinstance(entry, dict):
            raise RunBenchError(f"compile_commands.json entry {index} is not an object")
        raw_file = entry.get("file")
        if not isinstance(raw_file, str) or not raw_file:
            raise RunBenchError(f"compile_commands.json entry {index} missing file")
        directory = entry.get("directory")
        if directory is not None and (not isinstance(directory, str) or not directory):
            raise RunBenchError(f"compile_commands.json entry {index} has invalid directory")
        source_path = Path(raw_file)
        if not source_path.is_absolute():
            if not directory:
                raise RunBenchError(f"relative compile_commands.json file without directory at entry {index}")
            source_path = Path(directory) / source_path
        real_source = Path(os.path.realpath(str(source_path)))
        try:
            rel = real_source.relative_to(root_real).as_posix()
        except ValueError:
            continue
        if rel != BENCH_SOURCE and not rel.startswith(("src/utils/", "src/map/", "src/planner/")):
            continue
        args = entry.get("arguments")
        if args is not None:
            if not isinstance(args, list) or not args or not all(isinstance(arg, str) and arg for arg in args):
                raise RunBenchError(f"invalid compile_commands.json arguments at entry {index}")
        else:
            command = entry.get("command")
            if not isinstance(command, str) or not command.strip():
                raise RunBenchError(f"invalid compile_commands.json command at entry {index}")
            try:
                args = shlex.split(command)
            except ValueError as exc:
                raise RunBenchError(f"invalid compile_commands.json command at entry {index}: {exc}") from exc
            if not args:
                raise RunBenchError(f"empty compile_commands.json command at entry {index}")
        source_tokens = {raw_file, str(source_path), rel, str(real_source)}
        options: list[str] = []
        i = 1
        while i < len(args):
            token = args[i]
            if token == "-o":
                i += 2
                continue
            if token.startswith("-o") and len(token) > 2:
                i += 1
                continue
            if token == "-c":
                if i + 1 < len(args) and args[i + 1] in source_tokens:
                    i += 2
                else:
                    i += 1
                continue
            if token in source_tokens:
                i += 1
                continue
            options.append(token)
            i += 1
        collected.append({"file": rel, "compiler": args[0], "options": options})
        found_bench = found_bench or rel == BENCH_SOURCE
    if not collected or not found_bench:
        raise RunBenchError(f"compile_commands.json lacks benchmark compile entry for {BENCH_SOURCE}")
    return collected


def collect_hashes(root: Path) -> dict[str, dict[str, str | None]]:
    result: dict[str, dict[str, str | None]] = {group: {} for group in HASH_FILES}
    for group, rels in HASH_FILES.items():
        for rel in rels:
            path = reject_symlinks(root, root / rel, f"input {rel}")
            if not path.is_file():
                raise RunBenchError(f"required input file missing: {rel}")
            result[group][rel] = sha256_file(path)
    for group, rels in OPTIONAL_HASH_FILES.items():
        for rel in rels:
            path = reject_symlinks(root, root / rel, f"input {rel}")
            if os.path.lexists(path):
                if not path.is_file():
                    raise RunBenchError(f"optional input is not a regular file: {rel}")
                result[group][rel] = sha256_file(path)
            else:
                result[group][rel] = None
    return result


def check_binary_freshness(root: Path, binary: Path, build_dir: Path) -> dict[str, Any]:
    binary_mtime = binary.stat().st_mtime_ns
    candidates: set[Path] = {
        build_dir / "CMakeCache.txt",
        build_dir / "compile_commands.json",
    }
    key_cmake = [root / rel for rel in KEY_CMAKE_FILES]
    key_cmake.extend(sorted((root / "src" / "planner").glob("*/CMakeLists.txt")))
    for path in key_cmake:
        if path.is_symlink():
            raise RunBenchError(f"symlink not allowed in source freshness check: {path}")
        if path.is_file():
            candidates.add(path)
    bench_source = root / BENCH_SOURCE
    if bench_source.is_file() and not bench_source.is_symlink():
        candidates.add(bench_source)
    for rel in ("src/utils", "src/map", "src/planner", "src/test/include"):
        base = root / rel
        if base.is_symlink():
            raise RunBenchError(f"symlink not allowed in source freshness check: {base}")
        if not base.is_dir():
            continue
        for dirpath, dirnames, filenames in os.walk(base, followlinks=False):
            dirnames[:] = [name for name in dirnames if not (Path(dirpath) / name).is_symlink()]
            for filename in filenames:
                path = Path(dirpath) / filename
                if path.suffix in CXX_SUFFIXES and not path.is_symlink():
                    candidates.add(path)
    newer = sorted(
        path.relative_to(root).as_posix()
        for path in candidates
        if path.stat().st_mtime_ns > binary_mtime
    )
    if newer:
        raise RunBenchError(
            "stale benchmark binary: newer source/header/CMakeLists/metadata than binary: "
            + ", ".join(newer[:10])
        )
    return {
        "checked_files": len(candidates),
        "match_proven": False,
        "note": "mtime precheck passed only; binary/source build match is not proven",
    }


def invoke_checked(root: Path, cmd: list[str], label: str) -> subprocess.CompletedProcess:
    try:
        proc = subprocess.run(cmd, cwd=root, capture_output=True, text=True, check=False)
    except OSError as exc:
        raise RunBenchError(f"failed to launch {label}: {exc}") from exc
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout or "").strip()
        suffix = f": {detail[-1000:]}" if detail else ""
        raise RunBenchError(f"{label} exited with status {proc.returncode}{suffix}")
    return proc


def list_benchmarks(root: Path, binary: Path, filter_value: str) -> list[str]:
    cmd = [str(binary), f"--benchmark_filter={filter_value}", "--benchmark_list_tests=true"]
    proc = invoke_checked(root, cmd, "list")
    names = [line.strip() for line in proc.stdout.splitlines() if line.strip()]
    if not names:
        raise RunBenchError("benchmark list matched zero benchmarks")
    if len(names) != len(set(names)):
        raise RunBenchError("benchmark list contains duplicate names")
    return names


def execute_benchmark(
    root: Path,
    binary: Path,
    filter_value: str,
    repetitions: int,
) -> dict[str, Any]:
    bench_root = root / ".cache" / "bench"
    reject_symlinks(root, bench_root, "temporary directory root")
    try:
        bench_root.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        raise RunBenchError(f"cannot create temporary directory root {bench_root}: {exc}") from exc
    reject_symlinks(root, bench_root, "temporary directory root")
    if not bench_root.is_dir():
        raise RunBenchError(f"temporary directory root is not a directory: {bench_root}")
    with tempfile.TemporaryDirectory(prefix="nav_bench_", dir=bench_root) as tmp:
        raw_path = Path(tmp) / "benchmark_raw.json"
        reject_symlinks(root, raw_path, "raw report")
        if raw_path.exists() or raw_path.is_symlink():
            raise RunBenchError(f"temporary raw report path is not fresh: {raw_path}")
        cmd = [
            str(binary),
            f"--benchmark_filter={filter_value}",
            f"--benchmark_repetitions={repetitions}",
            f"--benchmark_out={raw_path}",
            "--benchmark_out_format=json",
        ]
        invoke_checked(root, cmd, "benchmark")
        reject_symlinks(root, raw_path, "raw report")
        if not raw_path.is_file():
            raise RunBenchError("benchmark produced no regular JSON report")
        try:
            return json.loads(raw_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise RunBenchError(f"invalid benchmark JSON report: {exc}") from exc


def validate_report(report: Any, expected_names: list[str], repetitions: int) -> None:
    if not isinstance(report, dict):
        raise RunBenchError("invalid benchmark JSON: top-level value is not an object")
    if not isinstance(report.get("context"), dict):
        raise RunBenchError("invalid benchmark JSON: missing or non-object 'context'")
    benchmarks = report.get("benchmarks")
    if not isinstance(benchmarks, list):
        raise RunBenchError("invalid benchmark JSON: missing or non-list 'benchmarks'")
    if not benchmarks:
        raise RunBenchError("benchmark filter matched zero benchmarks")
    expected = set(expected_names)
    iterations: dict[str, dict[int, None]] = {name: {} for name in expected_names}
    for index, entry in enumerate(benchmarks):
        if not isinstance(entry, dict):
            raise RunBenchError(f"invalid benchmark entry at index {index}: not an object")
        if entry.get("error_occurred"):
            message = entry.get("error_message", "unknown error")
            raise RunBenchError(f"benchmark entry {index} reported error: {message}")
        name = entry.get("run_name") or entry.get("name")
        if not isinstance(name, str) or not name.strip():
            raise RunBenchError(f"invalid benchmark entry at index {index}: missing name")
        if name not in expected:
            raise RunBenchError(f"unexpected benchmark entry not in list output: {name!r}")
        run_type = entry.get("run_type")
        if run_type == "iteration":
            total = entry.get("repetitions")
            if type(total) is not int or total != repetitions:
                raise RunBenchError(
                    f"invalid repetition count for {name!r}: expected {repetitions}, got {total!r}"
                )
            rep_index = entry.get("repetition_index")
            if type(rep_index) is not int or not 0 <= rep_index < repetitions:
                raise RunBenchError(f"invalid repetition_index for {name!r}: {rep_index!r}")
            if rep_index in iterations[name]:
                raise RunBenchError(f"duplicate repetition_index {rep_index} for {name!r}")
            iterations[name][rep_index] = None
        elif run_type == "aggregate":
            if not isinstance(entry.get("aggregate_name"), str) or not entry["aggregate_name"]:
                raise RunBenchError(f"aggregate entry for {name!r} missing aggregate_name")
        else:
            raise RunBenchError(f"unexpected run_type {run_type!r} for {name!r}")
    for name in expected_names:
        missing = sorted(set(range(repetitions)) - set(iterations[name]))
        if missing:
            raise RunBenchError(
                f"incomplete iteration samples for {name!r}: missing repetition_index {missing}"
            )


def run(args: argparse.Namespace) -> tuple[Path, dict[str, Any]]:
    root = Path(ROOT)
    out_path = validate_out_path(root, args.out)
    build_dir, binary = validate_build(root, args.build_dir)
    cache = read_cmake_cache(root, build_dir / "CMakeCache.txt")
    freshness = check_binary_freshness(root, binary, build_dir)
    compile_options = collect_compile_options(root, build_dir / "compile_commands.json")
    hashes = collect_hashes(root)
    expected_names = list_benchmarks(root, binary, args.filter)
    nav_inputs = {
        "schema": 1,
        "filter": args.filter,
        "repetitions": args.repetitions,
        "expected_names": expected_names,
        "config_hashes": hashes["config"],
        "map_hashes": hashes["map"],
        "compile_options": compile_options,
        "build": build_metadata(cache),
        "cpu_affinity": current_cpu_affinity(),
    }
    report = execute_benchmark(root, binary, args.filter, args.repetitions)
    validate_report(report, expected_names, args.repetitions)
    context = report["context"]
    context["nav_run_id"] = str(uuid.uuid4())
    context["nav_protocol"] = compute_nav_protocol(nav_inputs)
    context["nav_inputs"] = nav_inputs
    try:
        binary_path = binary.relative_to(root).as_posix()
    except ValueError:
        binary_path = str(binary)
    context["nav_provenance"] = {
        "binary_path": binary_path,
        "binary_sha256": sha256_file(binary),
        "source": collect_git_state(root),
        "build_freshness": freshness,
    }
    write_new_output(root, out_path, report)
    return out_path, report


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run the compiled bench_nav_pipeline and write a protocol-tagged report under .cache/bench."
    )
    parser.add_argument("--build-dir", default=DEFAULT_BUILD_DIR, help="Build directory under build/ (default: build/ma_nav)")
    parser.add_argument("--filter", default=DEFAULT_FILTER, help="Google Benchmark filter regex (default: .*)")
    parser.add_argument(
        "--repetitions",
        type=positive_int,
        default=DEFAULT_REPETITIONS,
        help="Positive benchmark repetition count (default: 5)",
    )
    parser.add_argument("--out", required=True, help="New output JSON path under .cache/bench")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        out_path, report = run(args)
    except (RunBenchError, OSError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    print(f"Wrote {out_path} (benchmarks={len(report['benchmarks'])}, nav_run_id={report['context']['nav_run_id']})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
