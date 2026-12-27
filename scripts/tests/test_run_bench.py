"""Isolated unit tests for scripts/run_bench.py (no real benchmark execution)."""

from __future__ import annotations

import contextlib
import copy
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import run_bench

COLLECT_GIT_STATE = run_bench.collect_git_state


class RunBenchTest(unittest.TestCase):
    OLD_TIME = 1_000_000_000

    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name).resolve()
        (self.root / ".cache" / "bench").mkdir(parents=True)
        self.input_bytes = {
            "config/map.yaml": b"map_config: 1\n",
            "config/planner.yaml": b"planner_config: 2\n",
            "images/rmuc2024.png": b"png-map-bytes",
            "map/rmuc2027.pgm": b"pgm-map-bytes",
            "map/rmuc2027.yaml": b"image: rmuc2027.pgm\n",
            "map/rmuc2027.terrain.bin": b"terrain-bytes",
        }
        for rel, data in self.input_bytes.items():
            self.write_input(rel, data)

        self.build = self.root / "build" / "ma_nav"
        self.binary = self.build / "src" / "test" / "bench_nav_pipeline"
        self.source_paths = (
            "CMakeLists.txt",
            "src/utils/CMakeLists.txt",
            "src/map/CMakeLists.txt",
            "src/test/CMakeLists.txt",
            "src/planner/replan/CMakeLists.txt",
            "src/utils/src/utils.cpp",
            "src/map/src/ma_map.cpp",
            "src/map/include/example.hpp",
            "src/planner/replan/src/fsm_replanner.cpp",
            "src/test/src/bench_nav_pipeline.cpp",
            "src/test/include/test_common.hpp",
        )
        for rel in self.source_paths:
            path = self.root / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("// fixture\n", encoding="utf-8")
            os.utime(path, (self.OLD_TIME, self.OLD_TIME))

        self.compile_commands = [
            {
                "directory": str(self.build / "src" / "utils"),
                "file": str(self.root / "src/utils/src/utils.cpp"),
                "command": "/usr/bin/c++ -DFOO -flto=auto -flto=auto -isystem /usr/include/eigen3 "
                "-o CMakeFiles/utils.dir/src/utils.cpp.o -c "
                + str(self.root / "src/utils/src/utils.cpp"),
            },
            {
                "directory": str(self.build / "src" / "map"),
                "file": str(self.root / "src/map/src/ma_map.cpp"),
                "command": f"/usr/bin/c++ -DMAP -O3 -o CMakeFiles/map.o -c {self.root}/src/map/src/ma_map.cpp",
            },
            {
                "directory": str(self.build / "src" / "planner" / "replan"),
                "file": str(self.root / "src/planner/replan/src/fsm_replanner.cpp"),
                "arguments": [
                    "/usr/bin/c++",
                    "-DPLAN",
                    "-O3",
                    "-O3",
                    "-I/inc",
                    "-o",
                    "replan.o",
                    "-c",
                    str(self.root / "src/planner/replan/src/fsm_replanner.cpp"),
                ],
            },
            {
                "directory": str(self.root),
                "file": str(self.root / "src/ros2/src/ros2_node.cpp"),
                "command": f"/usr/bin/c++ -DIGNORED -c {self.root}/src/ros2/src/ros2_node.cpp",
            },
            {
                "directory": str(self.build / "src" / "test"),
                "file": str(self.root / "src/test/src/bench_nav_pipeline.cpp"),
                "command": "/usr/bin/c++ -O3 -DNDEBUG -flto=auto -flto=auto -isystem /sys -std=c++20 "
                "-o CMakeFiles/bench.o -c "
                + str(self.root / "src/test/src/bench_nav_pipeline.cpp"),
            },
            {
                "directory": str(self.root),
                "file": str(self.root / "src/ma_nav.cpp"),
                "command": f"/usr/bin/c++ -DMAIN -c {self.root}/src/ma_nav.cpp",
            },
        ]
        self.expected_names = ["GridMap/Example"]
        self.list_returncode = 0
        self.list_output: str | None = None
        self.raw_report = self.make_report(5, self.expected_names)
        self.git_state = {
            "revision": "1" * 40,
            "workspace_dirty": True,
            "workspace_status": [" M src/example.cpp"],
        }
        self.affinity = [0, 2]
        self.calls: list[tuple[list[str], dict]] = []
        self.raw_parents: list[Path] = []
        self.run_returncode = 0
        self.write_raw = True
        self.raw_payload_bytes: bytes | None = None
        self.reset_build_files()

        for patcher in (
            mock.patch.object(run_bench, "ROOT", self.root),
            mock.patch.object(run_bench, "collect_git_state", side_effect=lambda root: copy.deepcopy(self.git_state)),
            mock.patch.object(run_bench, "current_cpu_affinity", side_effect=lambda: list(self.affinity)),
            mock.patch.object(run_bench.subprocess, "run", side_effect=self.fake_run),
        ):
            patcher.start()
            self.addCleanup(patcher.stop)

    def reset_build_files(self) -> None:
        self.build.mkdir(parents=True, exist_ok=True)
        self.write_cache()
        self.write_compile_commands()
        self.binary.parent.mkdir(parents=True, exist_ok=True)
        self.binary.write_bytes(b"fake-binary-v1")
        self.binary.chmod(0o755)
        os.utime(self.binary, (self.OLD_TIME + 1000, self.OLD_TIME + 1000))

    def write_input(self, rel: str, data: bytes) -> None:
        path = self.root / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)

    def write_cache(self) -> None:
        cache = "\n".join(
            [
                f"CMAKE_HOME_DIRECTORY:INTERNAL={self.root}",
                "CMAKE_BUILD_TYPE:STRING=Release",
                "CMAKE_GENERATOR:STRING=Unix Makefiles",
                "CMAKE_C_COMPILER:FILEPATH=/usr/bin/cc",
                "CMAKE_CXX_COMPILER:FILEPATH=/usr/bin/c++",
                "CMAKE_C_FLAGS:STRING=",
                "CMAKE_CXX_FLAGS:STRING=",
                "CMAKE_C_FLAGS_RELEASE:STRING=-O3 -DNDEBUG",
                "CMAKE_CXX_FLAGS_RELEASE:STRING=-O3 -DNDEBUG",
                "CMAKE_EXE_LINKER_FLAGS:STRING=",
                "CMAKE_EXE_LINKER_FLAGS_RELEASE:STRING=-flto=auto",
                "MA_NAV_ENABLE_LTO:BOOL=ON",
                "MA_NAV_WITH_ROS2:BOOL=OFF",
            ]
        ) + "\n"
        cache_path = self.build / "CMakeCache.txt"
        cache_path.write_text(cache, encoding="utf-8")
        os.utime(cache_path, (self.OLD_TIME, self.OLD_TIME))

    def write_compile_commands(self) -> None:
        commands_path = self.build / "compile_commands.json"
        commands_path.write_text(json.dumps(self.compile_commands, indent=2) + "\n", encoding="utf-8")
        os.utime(commands_path, (self.OLD_TIME, self.OLD_TIME))

    def make_report(self, repetitions: int = 5, names: list[str] | tuple[str, ...] | None = None) -> dict:
        names = self.expected_names if names is None else names
        benchmarks = []
        for name in names:
            for index in range(repetitions):
                benchmarks.append(
                    {
                        "name": name,
                        "run_name": name,
                        "run_type": "iteration",
                        "repetitions": repetitions,
                        "repetition_index": index,
                        "threads": 1,
                        "iterations": 10,
                        "real_time": 1.5 + index * 0.01,
                        "cpu_time": 1.4 + index * 0.01,
                        "time_unit": "ms",
                        "items_per_second": 100.0,
                    }
                )
            benchmarks.append(
                {
                    "name": f"{name}_median",
                    "run_name": name,
                    "run_type": "aggregate",
                    "aggregate_name": "median",
                    "repetitions": repetitions,
                    "threads": 1,
                    "iterations": repetitions,
                    "real_time": 1.5,
                    "cpu_time": 1.4,
                    "time_unit": "ms",
                }
            )
        return {
            "context": {
                "date": "2026-12-27T00:00:00+08:00",
                "host_name": "fixture-host",
                "executable": "fake-bench",
                "num_cpus": 4,
                "mhz_per_cpu": 4000,
                "cpu_scaling_enabled": False,
                "library_build_type": "release",
            },
            "benchmarks": benchmarks,
        }

    def fake_run(self, cmd: list[str], **kwargs) -> subprocess.CompletedProcess:
        self.calls.append((list(cmd), dict(kwargs)))
        if "--benchmark_list_tests=true" in cmd:
            stdout = self.list_output
            if stdout is None:
                stdout = "\n".join(self.expected_names) + "\n"
            return subprocess.CompletedProcess(cmd, self.list_returncode, stdout, "list stderr")
        raw_arg = next((arg for arg in cmd if arg.startswith("--benchmark_out=")), None)
        if raw_arg is None:
            raise AssertionError("missing --benchmark_out argument")
        raw_path = Path(raw_arg.split("=", 1)[1])
        self.raw_parents.append(raw_path.parent)
        if not raw_path.parent.is_dir():
            raise AssertionError("raw report directory was not created")
        if raw_path.exists() or raw_path.is_symlink():
            raise AssertionError("raw report path must be fresh")
        if self.write_raw:
            if self.raw_payload_bytes is not None:
                raw_path.write_bytes(self.raw_payload_bytes)
            else:
                raw_path.write_text(json.dumps(self.raw_report), encoding="utf-8")
        if self.run_returncode != 0:
            return subprocess.CompletedProcess(cmd, self.run_returncode, "stdout text", "stderr text")
        return subprocess.CompletedProcess(cmd, 0, "", "")

    def invoke(self, out: str = ".cache/bench/out.json", extra: list[str] | None = None) -> tuple[int, str, str]:
        argv = ["--out", out, *(extra or [])]
        stdout, stderr = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            code = run_bench.main(argv)
        return code, stdout.getvalue(), stderr.getvalue()

    def load_output(self, rel: str) -> dict:
        return json.loads((self.root / rel).read_text(encoding="utf-8"))

    def test_default_run_writes_enriched_report(self) -> None:
        code, stdout, stderr = self.invoke()
        self.assertEqual(code, 0, stderr)
        self.assertEqual(stderr, "")
        self.assertIn("Wrote", stdout)
        output = self.load_output(".cache/bench/out.json")
        self.assertEqual(output["benchmarks"], self.raw_report["benchmarks"])
        context = output["context"]
        for key, value in self.raw_report["context"].items():
            self.assertEqual(context[key], value)

        run_id = context["nav_run_id"]
        uuid.UUID(run_id)
        inputs = context["nav_inputs"]
        canonical = json.dumps(inputs, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        self.assertEqual(context["nav_protocol"], "sha256:" + hashlib.sha256(canonical).hexdigest())
        self.assertEqual(inputs["filter"], ".*")
        self.assertEqual(inputs["repetitions"], 5)
        self.assertEqual(inputs["expected_names"], ["GridMap/Example"])
        self.assertEqual(inputs["config_hashes"]["config/map.yaml"], hashlib.sha256(self.input_bytes["config/map.yaml"]).hexdigest())
        self.assertEqual(inputs["config_hashes"]["config/planner.yaml"], hashlib.sha256(self.input_bytes["config/planner.yaml"]).hexdigest())
        self.assertEqual(inputs["map_hashes"]["images/rmuc2024.png"], hashlib.sha256(self.input_bytes["images/rmuc2024.png"]).hexdigest())
        self.assertEqual(inputs["map_hashes"]["map/rmuc2027.pgm"], hashlib.sha256(self.input_bytes["map/rmuc2027.pgm"]).hexdigest())
        self.assertEqual(inputs["map_hashes"]["map/rmuc2027.yaml"], hashlib.sha256(self.input_bytes["map/rmuc2027.yaml"]).hexdigest())
        self.assertEqual(
            inputs["map_hashes"]["map/rmuc2027.terrain.bin"],
            hashlib.sha256(self.input_bytes["map/rmuc2027.terrain.bin"]).hexdigest(),
        )
        self.assertEqual(inputs["cpu_affinity"], [0, 2])

        compile_options = inputs["compile_options"]
        self.assertEqual(
            [entry["file"] for entry in compile_options],
            [
                "src/utils/src/utils.cpp",
                "src/map/src/ma_map.cpp",
                "src/planner/replan/src/fsm_replanner.cpp",
                "src/test/src/bench_nav_pipeline.cpp",
            ],
        )
        self.assertEqual(
            compile_options[0]["options"],
            ["-DFOO", "-flto=auto", "-flto=auto", "-isystem", "/usr/include/eigen3"],
        )
        self.assertEqual(compile_options[2]["options"], ["-DPLAN", "-O3", "-O3", "-I/inc"])
        self.assertEqual(
            compile_options[3]["options"],
            ["-O3", "-DNDEBUG", "-flto=auto", "-flto=auto", "-isystem", "/sys", "-std=c++20"],
        )
        build = inputs["build"]
        self.assertEqual(build["build_type"], "Release")
        self.assertEqual(build["cxx_compiler"], "/usr/bin/c++")
        self.assertEqual(build["config_flags"]["cxx"], "-O3 -DNDEBUG")
        self.assertEqual(build["cmake_options"], {"MA_NAV_ENABLE_LTO": "ON", "MA_NAV_WITH_ROS2": "OFF"})

        provenance = context["nav_provenance"]
        self.assertEqual(provenance["binary_path"], "build/ma_nav/src/test/bench_nav_pipeline")
        self.assertEqual(provenance["binary_sha256"], hashlib.sha256(b"fake-binary-v1").hexdigest())
        self.assertEqual(provenance["source"], self.git_state)
        self.assertFalse(provenance["build_freshness"]["match_proven"])
        self.assertIn("not proven", provenance["build_freshness"]["note"])
        self.assertGreater(provenance["build_freshness"]["checked_files"], 0)
        inputs_text = json.dumps(inputs)
        self.assertNotIn(provenance["binary_sha256"], inputs_text)
        self.assertNotIn(self.git_state["revision"], inputs_text)

        self.assertEqual(len(self.calls), 2)
        list_cmd, list_kwargs = self.calls[0]
        self.assertEqual(list_cmd[0], str(self.binary))
        self.assertIn("--benchmark_filter=.*", list_cmd)
        self.assertIn("--benchmark_list_tests=true", list_cmd)
        self.assertEqual(Path(list_kwargs["cwd"]), self.root)
        cmd, kwargs = self.calls[1]
        self.assertEqual(cmd[0], str(self.binary))
        self.assertIn("--benchmark_filter=.*", cmd)
        self.assertIn("--benchmark_repetitions=5", cmd)
        self.assertIn("--benchmark_out_format=json", cmd)
        self.assertEqual(Path(kwargs["cwd"]), self.root)
        raw_path = Path(next(arg for arg in cmd if arg.startswith("--benchmark_out=")).split("=", 1)[1])
        self.assertTrue(raw_path.is_relative_to(self.root / ".cache" / "bench"))
        self.assertNotEqual(raw_path, self.root / ".cache" / "bench" / "out.json")
        self.assertEqual(len(self.raw_parents), 1)
        self.assertFalse(self.raw_parents[0].exists())

    def test_protocol_stable_across_runs_but_excludes_binary_and_source(self) -> None:
        code1, _, err1 = self.invoke(".cache/bench/first.json")
        self.assertEqual(code1, 0, err1)
        first = self.load_output(".cache/bench/first.json")["context"]

        self.binary.write_bytes(b"fake-binary-v2")
        self.git_state["revision"] = "3" * 40
        self.git_state["workspace_dirty"] = False
        self.git_state["workspace_status"] = []
        code2, _, err2 = self.invoke(".cache/bench/second.json")
        self.assertEqual(code2, 0, err2)
        second = self.load_output(".cache/bench/second.json")["context"]

        self.assertEqual(first["nav_protocol"], second["nav_protocol"])
        self.assertNotEqual(first["nav_run_id"], second["nav_run_id"])
        uuid.UUID(first["nav_run_id"])
        uuid.UUID(second["nav_run_id"])
        self.assertNotEqual(first["nav_provenance"]["binary_sha256"], second["nav_provenance"]["binary_sha256"])
        self.assertEqual(second["nav_provenance"]["source"]["revision"], "3" * 40)

    def test_protocol_changes_with_inputs(self) -> None:
        code, _, err = self.invoke(".cache/bench/base.json")
        self.assertEqual(code, 0, err)
        base_protocol = self.load_output(".cache/bench/base.json")["context"]["nav_protocol"]

        default_report = self.raw_report
        self.raw_report = self.make_report(3, self.expected_names)
        code, _, err = self.invoke(
            ".cache/bench/filtered.json", ["--filter", "GridMap.*", "--repetitions", "3"]
        )
        self.assertEqual(code, 0, err)
        self.raw_report = default_report
        filtered = self.load_output(".cache/bench/filtered.json")["context"]
        self.assertNotEqual(filtered["nav_protocol"], base_protocol)
        self.assertEqual(filtered["nav_inputs"]["filter"], "GridMap.*")
        self.assertEqual(filtered["nav_inputs"]["repetitions"], 3)

        self.write_input("config/map.yaml", b"map_config: changed\n")
        code, _, err = self.invoke(".cache/bench/changed_config.json")
        self.assertEqual(code, 0, err)
        changed_config = self.load_output(".cache/bench/changed_config.json")["context"]
        self.assertNotEqual(changed_config["nav_protocol"], base_protocol)

        self.write_input("map/rmuc2027.terrain.bin", b"changed-terrain")
        code, _, err = self.invoke(".cache/bench/changed_terrain.json")
        self.assertEqual(code, 0, err)
        changed_terrain = self.load_output(".cache/bench/changed_terrain.json")["context"]
        self.assertNotEqual(changed_terrain["nav_protocol"], base_protocol)

        (self.root / "map/rmuc2027.terrain.bin").unlink()
        code, _, err = self.invoke(".cache/bench/missing_terrain.json")
        self.assertEqual(code, 0, err)
        missing_terrain = self.load_output(".cache/bench/missing_terrain.json")["context"]
        self.assertIsNone(missing_terrain["nav_inputs"]["map_hashes"]["map/rmuc2027.terrain.bin"])
        self.assertNotEqual(missing_terrain["nav_protocol"], base_protocol)

        self.compile_commands[4]["command"] = self.compile_commands[4]["command"].replace(
            "-flto=auto -flto=auto", "-flto=auto"
        )
        self.write_compile_commands()
        code, _, err = self.invoke(".cache/bench/changed_compile.json")
        self.assertEqual(code, 0, err)
        changed_compile = self.load_output(".cache/bench/changed_compile.json")["context"]
        self.assertNotEqual(changed_compile["nav_protocol"], base_protocol)
        self.assertEqual(changed_compile["nav_inputs"]["compile_options"][3]["options"].count("-flto=auto"), 1)

        cache_path = self.build / "CMakeCache.txt"
        cache_text = cache_path.read_text(encoding="utf-8")
        cache_path.write_text(
            cache_text.replace("CMAKE_BUILD_TYPE:STRING=Release", "CMAKE_BUILD_TYPE:STRING=Debug"),
            encoding="utf-8",
        )
        os.utime(cache_path, (self.OLD_TIME, self.OLD_TIME))
        code, _, err = self.invoke(".cache/bench/changed_build.json")
        self.assertEqual(code, 0, err)
        changed_build = self.load_output(".cache/bench/changed_build.json")["context"]
        self.assertNotEqual(changed_build["nav_protocol"], base_protocol)
        self.assertEqual(changed_build["nav_inputs"]["build"]["build_type"], "Debug")

        self.affinity = [1]
        code, _, err = self.invoke(".cache/bench/changed_affinity.json")
        self.assertEqual(code, 0, err)
        changed_affinity = self.load_output(".cache/bench/changed_affinity.json")["context"]
        self.assertNotEqual(changed_affinity["nav_protocol"], base_protocol)

        self.expected_names = ["GridMap/Example", "MaMap/New"]
        self.raw_report = self.make_report(5, self.expected_names)
        code, _, err = self.invoke(".cache/bench/changed_list.json")
        self.assertEqual(code, 0, err)
        changed_list = self.load_output(".cache/bench/changed_list.json")["context"]
        self.assertEqual(changed_list["nav_inputs"]["expected_names"], self.expected_names)
        self.assertNotEqual(changed_list["nav_protocol"], base_protocol)

    def test_existing_output_refused_without_running(self) -> None:
        existing = self.root / ".cache" / "bench" / "existing.json"
        existing.write_text("keep-me", encoding="utf-8")
        code, _, stderr = self.invoke(".cache/bench/existing.json")
        self.assertNotEqual(code, 0)
        self.assertIn("refusing to overwrite", stderr)
        self.assertEqual(existing.read_text(encoding="utf-8"), "keep-me")
        self.assertEqual(self.calls, [])

    def test_rejects_outside_and_symlink_output_paths(self) -> None:
        outside = self.root / "outside.json"
        for out in ("../outside.json", ".cache/bench/../../outside.json", str(outside)):
            self.calls.clear()
            code, _, stderr = self.invoke(out)
            self.assertNotEqual(code, 0, out)
            self.assertIn("must stay under", stderr)
            self.assertFalse(outside.exists())
            self.assertEqual(self.calls, [])

        target = self.root / "outside_target.json"
        target.write_text("untouched", encoding="utf-8")
        link = self.root / ".cache" / "bench" / "link.json"
        link.symlink_to(target)
        code, _, stderr = self.invoke(".cache/bench/link.json")
        self.assertNotEqual(code, 0)
        self.assertIn("symlink", stderr)
        self.assertEqual(target.read_text(encoding="utf-8"), "untouched")
        self.assertEqual(self.calls, [])

        external_dir = self.root / "external_dir"
        external_dir.mkdir()
        parent_link = self.root / ".cache" / "bench" / "sub"
        parent_link.symlink_to(external_dir)
        code, _, stderr = self.invoke(".cache/bench/sub/out.json")
        self.assertNotEqual(code, 0)
        self.assertIn("symlink", stderr)
        self.assertFalse((external_dir / "out.json").exists())
        self.assertEqual(self.calls, [])

        shutil.rmtree(self.root / ".cache" / "bench")
        external_bench = self.root / "external_bench"
        external_bench.mkdir()
        (self.root / ".cache" / "bench").symlink_to(external_bench)
        code, _, stderr = self.invoke(".cache/bench/out.json")
        self.assertNotEqual(code, 0)
        self.assertIn("symlink", stderr)
        self.assertFalse((external_bench / "out.json").exists())
        self.assertEqual(self.calls, [])

    def test_invalid_cli_arguments(self) -> None:
        for reps in ("0", "-1", "abc"):
            with contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as raised:
                    run_bench.main(["--repetitions", reps, "--out", ".cache/bench/bad.json"])
            self.assertNotEqual(raised.exception.code, 0)
            self.assertFalse((self.root / ".cache" / "bench" / "bad.json").exists())
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit) as raised:
                run_bench.main([])
        self.assertNotEqual(raised.exception.code, 0)
        self.assertEqual(self.calls, [])

    def test_build_validation_failures(self) -> None:
        cases = [
            "wrong_source",
            "missing_cache",
            "missing_binary",
            "not_executable",
            "missing_compile_commands",
            "bad_compile_commands",
            "missing_bench_entry",
        ]
        for case in cases:
            with self.subTest(case=case):
                self.calls.clear()
                self.reset_build_files()
                if case == "wrong_source":
                    text = (self.build / "CMakeCache.txt").read_text(encoding="utf-8")
                    (self.build / "CMakeCache.txt").write_text(
                        text.replace(f"CMAKE_HOME_DIRECTORY:INTERNAL={self.root}", "CMAKE_HOME_DIRECTORY:INTERNAL=/tmp/other"),
                        encoding="utf-8",
                    )
                elif case == "missing_cache":
                    (self.build / "CMakeCache.txt").unlink()
                elif case == "missing_binary":
                    self.binary.unlink()
                elif case == "not_executable":
                    self.binary.chmod(0o644)
                elif case == "missing_compile_commands":
                    (self.build / "compile_commands.json").unlink()
                elif case == "bad_compile_commands":
                    commands_path = self.build / "compile_commands.json"
                    commands_path.write_text("{broken", encoding="utf-8")
                    os.utime(commands_path, (self.OLD_TIME, self.OLD_TIME))
                elif case == "missing_bench_entry":
                    commands_path = self.build / "compile_commands.json"
                    commands_path.write_text(json.dumps(self.compile_commands[:2]), encoding="utf-8")
                    os.utime(commands_path, (self.OLD_TIME, self.OLD_TIME))
                out_name = f".cache/bench/failure_{case}.json"
                code, _, stderr = self.invoke(out_name)
                self.assertNotEqual(code, 0, case)
                self.assertIn("ERROR:", stderr)
                self.assertFalse((self.root / out_name).exists(), case)
                self.assertEqual(self.calls, [], case)

    def test_build_dir_escape_and_symlink_metadata_binary_rejected(self) -> None:
        other_build = self.root / "other_build"
        other_build.mkdir()
        code, _, stderr = self.invoke(".cache/bench/escape_build.json", ["--build-dir", str(other_build)])
        self.assertNotEqual(code, 0)
        self.assertIn("must stay under", stderr)
        self.assertEqual(self.calls, [])
        self.assertFalse((self.root / ".cache/bench/escape_build.json").exists())

        external_build = self.root / "external_build"
        shutil.copytree(self.build, external_build, symlinks=True)
        self.binary.write_bytes(b"fake-binary-v1")
        self.binary.chmod(0o755)
        os.utime(self.binary, (self.OLD_TIME + 1000, self.OLD_TIME + 1000))
        link_build = self.root / "build" / "linked"
        link_build.symlink_to(external_build)
        code, _, stderr = self.invoke(".cache/bench/symlink_build.json", ["--build-dir", "build/linked"])
        self.assertNotEqual(code, 0)
        self.assertIn("symlink", stderr)
        self.assertEqual(self.calls, [])
        self.assertFalse((self.root / ".cache/bench/symlink_build.json").exists())

        for rel in ("CMakeCache.txt", "compile_commands.json"):
            with self.subTest(symlink=rel):
                self.reset_build_files()
                original = self.build / rel
                outside = self.root / f"outside_{rel}"
                outside.write_bytes(original.read_bytes())
                original.unlink()
                original.symlink_to(outside)
                out_name = f".cache/bench/symlink_{rel}.json"
                code, _, stderr = self.invoke(out_name)
                self.assertNotEqual(code, 0)
                self.assertIn("symlink", stderr)
                self.assertEqual(self.calls, [])
                self.assertFalse((self.root / out_name).exists())
                original.unlink()
                original.write_bytes(outside.read_bytes())

        with self.subTest(symlink="binary"):
            self.reset_build_files()
            outside_binary = self.root / "outside_binary"
            outside_binary.write_bytes(self.binary.read_bytes())
            outside_binary.chmod(0o755)
            self.binary.unlink()
            self.binary.symlink_to(outside_binary)
            code, _, stderr = self.invoke(".cache/bench/symlink_binary.json")
            self.assertNotEqual(code, 0)
            self.assertIn("symlink", stderr)
            self.assertEqual(self.calls, [])
            self.assertFalse((self.root / ".cache/bench/symlink_binary.json").exists())

    def test_stale_sources_block_before_run(self) -> None:
        binary_mtime = self.binary.stat().st_mtime_ns
        for rel in ("src/map/src/ma_map.cpp", "src/test/include/test_common.hpp", "CMakeLists.txt"):
            with self.subTest(file=rel):
                self.calls.clear()
                path = self.root / rel
                os.utime(path, ns=(binary_mtime + 100, binary_mtime + 100))
                out_name = f".cache/bench/stale_{Path(rel).name}.json"
                code, _, stderr = self.invoke(out_name)
                self.assertNotEqual(code, 0)
                self.assertIn("stale benchmark binary", stderr)
                self.assertEqual(self.calls, [])
                self.assertFalse((self.root / out_name).exists())
                os.utime(path, (self.OLD_TIME, self.OLD_TIME))

    def test_stale_build_metadata_blocks_after_reconfigure(self) -> None:
        binary_mtime = self.binary.stat().st_mtime_ns
        for rel in ("CMakeCache.txt", "compile_commands.json"):
            with self.subTest(file=rel):
                self.calls.clear()
                path = self.build / rel
                os.utime(path, ns=(binary_mtime + 100, binary_mtime + 100))
                out_name = f".cache/bench/stale_{rel}.json"
                code, _, stderr = self.invoke(out_name)
                self.assertNotEqual(code, 0)
                self.assertIn("stale benchmark binary", stderr)
                self.assertIn(rel, stderr)
                self.assertEqual(self.calls, [])
                self.assertFalse((self.root / out_name).exists())
                os.utime(path, (self.OLD_TIME, self.OLD_TIME))

    def test_benchmark_process_failure_and_missing_report(self) -> None:
        self.run_returncode = 3
        code, _, stderr = self.invoke(".cache/bench/exit_failure.json")
        self.assertNotEqual(code, 0)
        self.assertIn("status 3", stderr)
        self.assertFalse((self.root / ".cache/bench/exit_failure.json").exists())
        self.assertEqual(len(self.raw_parents), 1)
        self.assertTrue(self.raw_parents[0].is_relative_to(self.root / ".cache" / "bench"))
        self.assertFalse(self.raw_parents[0].exists())

        self.calls.clear()
        self.raw_parents.clear()
        self.run_returncode = 0
        self.write_raw = False
        code, _, stderr = self.invoke(".cache/bench/no_raw.json")
        self.assertNotEqual(code, 0)
        self.assertIn("regular JSON report", stderr)
        self.assertFalse((self.root / ".cache/bench/no_raw.json").exists())
        self.assertEqual(len(self.raw_parents), 1)
        self.assertFalse(self.raw_parents[0].exists())

        with mock.patch.object(run_bench.subprocess, "run", side_effect=OSError("launch failed")):
            code, _, stderr = self.invoke(".cache/bench/launch_failure.json")
        self.assertNotEqual(code, 0)
        self.assertIn("launch failed", stderr)
        self.assertFalse((self.root / ".cache/bench/launch_failure.json").exists())

    def test_benchmark_list_failures_and_expected_names_reconciliation(self) -> None:
        self.list_returncode = 4
        code, _, stderr = self.invoke(".cache/bench/list_failure.json")
        self.assertNotEqual(code, 0)
        self.assertIn("list exited with status 4", stderr)
        self.assertEqual(len(self.calls), 1)
        self.assertEqual(self.raw_parents, [])
        self.assertFalse((self.root / ".cache/bench/list_failure.json").exists())

        self.calls.clear()
        self.list_returncode = 0
        self.list_output = ""
        code, _, stderr = self.invoke(".cache/bench/list_empty.json")
        self.assertNotEqual(code, 0)
        self.assertIn("zero benchmarks", stderr)
        self.assertEqual(len(self.calls), 1)
        self.assertFalse((self.root / ".cache/bench/list_empty.json").exists())

        self.calls.clear()
        self.list_output = "GridMap/Example\nGridMap/Example\n"
        code, _, stderr = self.invoke(".cache/bench/list_duplicate.json")
        self.assertNotEqual(code, 0)
        self.assertIn("duplicate", stderr)
        self.assertEqual(len(self.calls), 1)
        self.assertFalse((self.root / ".cache/bench/list_duplicate.json").exists())

        self.calls.clear()
        self.list_output = "GridMap/Example\nExtra/NotInReport\n"
        code, _, stderr = self.invoke(".cache/bench/list_missing_in_report.json")
        self.assertNotEqual(code, 0)
        self.assertIn("Extra/NotInReport", stderr)
        self.assertFalse((self.root / ".cache/bench/list_missing_in_report.json").exists())
        self.assertEqual(len(self.raw_parents), 1)
        self.assertFalse(self.raw_parents[0].exists())

        self.calls.clear()
        self.list_output = None
        extra_report = copy.deepcopy(self.raw_report)
        extra = copy.deepcopy(extra_report["benchmarks"][0])
        extra["name"] = "Unexpected/Name"
        extra["run_name"] = "Unexpected/Name"
        extra_report["benchmarks"].append(extra)
        self.raw_payload_bytes = json.dumps(extra_report).encode()
        code, _, stderr = self.invoke(".cache/bench/report_extra_name.json")
        self.assertNotEqual(code, 0)
        self.assertIn("Unexpected/Name", stderr)
        self.assertFalse((self.root / ".cache/bench/report_extra_name.json").exists())

    def test_invalid_reports_rejected_without_output(self) -> None:
        zero = copy.deepcopy(self.raw_report)
        zero["benchmarks"] = []
        error_entry = copy.deepcopy(self.raw_report)
        error_entry["benchmarks"][0]["error_occurred"] = True
        error_entry["benchmarks"][0]["error_message"] = "sanity check failed"
        missing_benchmarks = copy.deepcopy(self.raw_report)
        del missing_benchmarks["benchmarks"]
        non_list = copy.deepcopy(self.raw_report)
        non_list["benchmarks"] = {"bad": True}
        non_dict_entry = copy.deepcopy(self.raw_report)
        non_dict_entry["benchmarks"].append("not-an-object")
        missing_name = copy.deepcopy(self.raw_report)
        missing_name["benchmarks"][0].pop("name")
        missing_name["benchmarks"][0].pop("run_name")
        bad_context = copy.deepcopy(self.raw_report)
        bad_context["context"] = []
        missing_iteration = copy.deepcopy(self.raw_report)
        missing_iteration["benchmarks"] = [
            entry
            for entry in missing_iteration["benchmarks"]
            if not (entry.get("run_type") == "iteration" and entry.get("repetition_index") == 4)
        ]
        duplicate_index = copy.deepcopy(self.raw_report)
        duplicate_index["benchmarks"].append(copy.deepcopy(duplicate_index["benchmarks"][0]))
        wrong_repetitions = copy.deepcopy(self.raw_report)
        wrong_repetitions["benchmarks"][0]["repetitions"] = 4
        wrong_index = copy.deepcopy(self.raw_report)
        wrong_index["benchmarks"][0]["repetition_index"] = 5
        bad_run_type = copy.deepcopy(self.raw_report)
        bad_run_type["benchmarks"][0]["run_type"] = "bogus"

        cases = [
            ("zero_matches", json.dumps(zero).encode(), "zero benchmarks"),
            ("error_entry", json.dumps(error_entry).encode(), "reported error"),
            ("missing_benchmarks", json.dumps(missing_benchmarks).encode(), "benchmarks"),
            ("non_list", json.dumps(non_list).encode(), "benchmarks"),
            ("non_dict_entry", json.dumps(non_dict_entry).encode(), "not an object"),
            ("missing_name", json.dumps(missing_name).encode(), "missing name"),
            ("bad_context", json.dumps(bad_context).encode(), "context"),
            ("missing_iteration", json.dumps(missing_iteration).encode(), "incomplete iteration samples"),
            ("duplicate_index", json.dumps(duplicate_index).encode(), "duplicate repetition_index"),
            ("wrong_repetitions", json.dumps(wrong_repetitions).encode(), "invalid repetition count"),
            ("wrong_index", json.dumps(wrong_index).encode(), "invalid repetition_index"),
            ("bad_run_type", json.dumps(bad_run_type).encode(), "unexpected run_type"),
            ("bad_json", b"{not-json", "invalid benchmark JSON"),
        ]
        for name, payload, expected in cases:
            with self.subTest(case=name):
                self.calls.clear()
                self.raw_parents.clear()
                self.list_output = None
                self.write_raw = True
                self.raw_payload_bytes = payload
                out_name = f".cache/bench/report_{name}.json"
                code, _, stderr = self.invoke(out_name)
                self.assertNotEqual(code, 0, name)
                self.assertIn(expected, stderr, name)
                self.assertFalse((self.root / out_name).exists(), name)
                self.assertEqual(len(self.raw_parents), 1)
                self.assertFalse(self.raw_parents[0].exists(), name)

    def test_git_state_blocks_parent_discovery_and_avoids_binary_diff(self) -> None:
        calls = []

        def fake_git(cmd, **kwargs):
            calls.append((cmd, kwargs))
            if "rev-parse" in cmd:
                return subprocess.CompletedProcess(cmd, 0, b"a" * 40 + b"\n", b"")
            if "status" in cmd:
                return subprocess.CompletedProcess(cmd, 0, b" M src/example.cpp\n", b"")
            raise AssertionError(f"unexpected git call: {cmd}")

        with mock.patch.object(run_bench.subprocess, "run", side_effect=fake_git):
            state = COLLECT_GIT_STATE(self.root)
        self.assertEqual(state["revision"], "a" * 40)
        self.assertEqual(state["workspace_status"], [" M src/example.cpp"])
        self.assertTrue(state["workspace_dirty"])
        self.assertNotIn("workspace_diff_sha256", state)
        self.assertEqual(len(calls), 2)
        for cmd, kwargs in calls:
            self.assertNotIn("--binary", cmd)
            env = kwargs["env"]
            self.assertEqual(env["GIT_CEILING_DIRECTORIES"], str(self.root.parent))
            self.assertEqual(env["GIT_OPTIONAL_LOCKS"], "0")
            self.assertEqual(env["GIT_DISCOVERY_ACROSS_FILESYSTEM"], "0")
            for key in ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE"):
                self.assertNotIn(key, env)


if __name__ == "__main__":
    unittest.main()
