"""Isolated unit tests for scripts/compare_bench.py."""

from __future__ import annotations

import contextlib
import hashlib
import io
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import compare_bench
from compare_bench import CompareError, compare_reports, main, render_markdown


class CompareBenchTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def write_json(self, name: str, payload: dict) -> Path:
        path = self.root / name
        path.write_text(json.dumps(payload), encoding="utf-8")
        return path

    @staticmethod
    def make_nav_protocol(inputs: dict) -> str:
        canonical = json.dumps(inputs, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
        return "sha256:" + hashlib.sha256(canonical.encode()).hexdigest()

    def strict_payload(
        self,
        run_id: str,
        samples: dict[str, list[float]],
        protocol: str | None = None,
        nav_inputs_overrides: dict | None = None,
        **context_overrides: object,
    ) -> dict:
        default_repetitions = len(next(iter(samples.values()))) if samples else 1
        nav_inputs: dict[str, object] = {
            "expected_names": list(samples.keys()),
            "repetitions": default_repetitions,
            "filter": ".*",
            "config": "unit-config-配置",
            "map": "unit-map",
            "compile": "release",
        }
        if nav_inputs_overrides:
            nav_inputs.update(nav_inputs_overrides)
        context: dict[str, object] = {
            "host_name": "box",
            "num_cpus": 8,
            "library_build_type": "release",
            "cpu_scaling_enabled": False,
            "nav_protocol": protocol if protocol is not None else self.make_nav_protocol(nav_inputs),
            "nav_run_id": run_id,
            "nav_inputs": nav_inputs,
        }
        context.update(context_overrides)
        benchmarks: list[dict[str, object]] = []
        for run_name, values in samples.items():
            repetitions = len(values)
            for index, value in enumerate(values):
                benchmarks.append(
                    {
                        "name": run_name,
                        "run_name": run_name,
                        "run_type": "iteration",
                        "repetitions": repetitions,
                        "repetition_index": index,
                        "real_time": value,
                        "cpu_time": value,
                        "time_unit": "ms",
                    }
                )
            mean_value = statistics.fmean(values)
            aggregates = (
                ("mean", mean_value),
                ("median", statistics.median(values)),
                ("stddev", statistics.pstdev(values)),
                ("cv", statistics.pstdev(values) / mean_value if mean_value > 0.0 else 0.0),
            )
            for agg_name, agg_value in aggregates:
                benchmarks.append(
                    {
                        "name": f"{run_name}_{agg_name}",
                        "run_name": run_name,
                        "run_type": "aggregate",
                        "aggregate_name": agg_name,
                        "aggregate_unit": "time" if agg_name != "cv" else "percentage",
                        "repetitions": repetitions,
                        "real_time": agg_value,
                        "cpu_time": agg_value,
                        "time_unit": "ms",
                    }
                )
        return {"context": context, "benchmarks": benchmarks}

    def assert_compare_error_contains(self, needle: str, *args: object, **kwargs: object) -> str:
        with self.assertRaises(CompareError) as cm:
            compare_reports(*args, **kwargs)
        message = str(cm.exception)
        self.assertIn(needle, message)
        return message

    def test_compare_aggregates_and_unit_normalization(self) -> None:
        base = self.write_json(
            "before.json",
            {
                "context": {"library_build_type": "release", "host_name": "box", "num_cpus": 8},
                "benchmarks": [
                    {
                        "name": "GridMap/UpdateESDF_median",
                        "run_name": "GridMap/UpdateESDF",
                        "run_type": "aggregate",
                        "aggregate_name": "median",
                        "real_time": 10.0,
                        "cpu_time": 10.0,
                        "time_unit": "ms",
                    },
                    {
                        "name": "MaMap/GetSnapshot",
                        "run_name": "MaMap/GetSnapshot",
                        "run_type": "iteration",
                        "real_time": 100.0,
                        "cpu_time": 95.0,
                        "time_unit": "ns",
                    },
                    {
                        "name": "Removed/Case",
                        "run_name": "Removed/Case",
                        "run_type": "iteration",
                        "real_time": 5.0,
                        "cpu_time": 5.0,
                        "time_unit": "us",
                    },
                ],
            },
        )
        cand = self.write_json(
            "after.json",
            {
                "context": {"library_build_type": "release", "host_name": "box", "num_cpus": 8},
                "benchmarks": [
                    {
                        "name": "GridMap/UpdateESDF_median",
                        "run_name": "GridMap/UpdateESDF",
                        "run_type": "aggregate",
                        "aggregate_name": "median",
                        "real_time": 5000.0,  # 5.0 ms in us
                        "cpu_time": 5000.0,
                        "time_unit": "us",
                    },
                    {
                        "name": "MaMap/GetSnapshot",
                        "run_name": "MaMap/GetSnapshot",
                        "run_type": "iteration",
                        "real_time": 102.0,
                        "cpu_time": 96.0,
                        "time_unit": "ns",
                    },
                    {
                        "name": "Added/Case",
                        "run_name": "Added/Case",
                        "run_type": "iteration",
                        "real_time": 2.0,
                        "cpu_time": 2.0,
                        "time_unit": "ms",
                    },
                ],
            },
        )

        report = compare_reports(base, cand, threshold=5.0)
        self.assertEqual(report["verdict"], "PASS")
        self.assertEqual(report["counts"]["matched"], 2)
        self.assertEqual(report["counts"]["improved"], 1)
        self.assertEqual(report["counts"]["neutral"], 1)
        self.assertEqual(report["counts"]["regressed"], 0)
        self.assertEqual(report["counts"]["added"], 1)
        self.assertEqual(report["counts"]["removed"], 1)

        by_name = {row["name"]: row for row in report["rows"]}
        self.assertAlmostEqual(by_name["GridMap/UpdateESDF"]["speedup"], 2.0, places=5)
        self.assertEqual(by_name["GridMap/UpdateESDF"]["status"], "IMPROVED")
        self.assertEqual(by_name["MaMap/GetSnapshot"]["status"], "NEUTRAL")
        self.assertEqual(by_name["Added/Case"]["status"], "ADDED")
        self.assertEqual(by_name["Removed/Case"]["status"], "REMOVED")

        md = render_markdown(report)
        self.assertIn("| `GridMap/UpdateESDF` |", md)
        self.assertIn("verdict=PASS", md)

    def test_regression_detection_and_exit_code(self) -> None:
        base = self.write_json(
            "before.json",
            {
                "context": {"library_build_type": "release"},
                "benchmarks": [
                    {
                        "name": "FsmReplan/FullReplan",
                        "run_name": "FsmReplan/FullReplan",
                        "run_type": "iteration",
                        "real_time": 10.0,
                        "cpu_time": 10.0,
                        "time_unit": "ms",
                    }
                ],
            },
        )
        cand = self.write_json(
            "after.json",
            {
                "context": {"library_build_type": "debug"},
                "benchmarks": [
                    {
                        "name": "FsmReplan/FullReplan",
                        "run_name": "FsmReplan/FullReplan",
                        "run_type": "iteration",
                        "real_time": 12.0,
                        "cpu_time": 12.0,
                        "time_unit": "ms",
                    }
                ],
            },
        )

        report = compare_reports(base, cand, threshold=5.0)
        self.assertEqual(report["verdict"], "REGRESSION_DETECTED")
        self.assertEqual(report["counts"]["regressed"], 1)
        self.assertTrue(any("library_build_type" in w for w in report["warnings"]))

        # Default mode prints report and exits 0; --fail-on-regression exits 1
        with contextlib.redirect_stdout(io.StringIO()) as buf:
            self.assertEqual(main([str(base), str(cand)]), 0)
        self.assertIn("REGRESSION_DETECTED", buf.getvalue())
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main([str(base), str(cand), "--fail-on-regression"]), 1)

    def test_iteration_fallback_mean_and_filter(self) -> None:
        base = self.write_json(
            "iter_base.json",
            {
                "benchmarks": [
                    {
                        "name": "GridMap/A",
                        "run_name": "GridMap/A",
                        "run_type": "iteration",
                        "real_time": 10.0,
                        "cpu_time": 10.0,
                        "time_unit": "ms",
                    },
                    {
                        "name": "GridMap/A",
                        "run_name": "GridMap/A",
                        "run_type": "iteration",
                        "real_time": 20.0,
                        "cpu_time": 14.0,
                        "time_unit": "ms",
                    },
                    {
                        "name": "MaMap/B",
                        "run_name": "MaMap/B",
                        "run_type": "iteration",
                        "real_time": 5.0,
                        "cpu_time": 5.0,
                        "time_unit": "ms",
                    },
                ]
            },
        )
        cand = self.write_json(
            "iter_cand.json",
            {
                "benchmarks": [
                    {
                        "name": "GridMap/A",
                        "run_name": "GridMap/A",
                        "run_type": "iteration",
                        "real_time": 10.0,
                        "cpu_time": 6.0,
                        "time_unit": "ms",
                    },
                    {
                        "name": "GridMap/A",
                        "run_name": "GridMap/A",
                        "run_type": "iteration",
                        "real_time": 10.0,
                        "cpu_time": 6.0,
                        "time_unit": "ms",
                    },
                ]
            },
        )
        report = compare_reports(
            base,
            cand,
            metric="cpu_time",
            aggregate="mean",
            threshold=5.0,
            filter_pattern="^GridMap/",
        )
        self.assertEqual(report["verdict"], "PASS")
        self.assertEqual(len(report["rows"]), 1)
        self.assertAlmostEqual(report["rows"][0]["speedup"], 2.0, places=5)
        self.assertEqual(report["rows"][0]["status"], "IMPROVED")

    def test_rejects_error_occurred_and_invalid_inputs(self) -> None:
        good = self.write_json(
            "good.json",
            {
                "benchmarks": [
                    {
                        "name": "Controller/Mpc_Solve",
                        "run_name": "Controller/Mpc_Solve",
                        "run_type": "iteration",
                        "real_time": 50.0,
                        "cpu_time": 50.0,
                        "time_unit": "us",
                    }
                ]
            },
        )
        errored = self.write_json(
            "errored.json",
            {
                "benchmarks": [
                    {
                        "name": "Controller/Mpc_Solve",
                        "run_name": "Controller/Mpc_Solve",
                        "run_type": "iteration",
                        "error_occurred": True,
                        "error_message": "MPC solve failed",
                    }
                ]
            },
        )
        with self.assertRaises(CompareError):
            compare_reports(good, errored)
        with self.assertRaises(CompareError):
            compare_reports(self.root / "missing.json", good)
        with self.assertRaises(CompareError):
            compare_reports(good, good, threshold=-1.0)
        with self.assertRaises(CompareError):
            compare_reports(good, good, filter_pattern="[unclosed")

    def test_cli_readonly_and_json_out(self) -> None:
        base = self.write_json(
            "b.json",
            {
                "benchmarks": [
                    {
                        "name": "PathPlanning/JPS",
                        "run_name": "PathPlanning/JPS",
                        "run_type": "iteration",
                        "real_time": 1.0,
                        "cpu_time": 1.0,
                        "time_unit": "ms",
                    }
                ]
            },
        )
        before_files = set(self.root.iterdir())
        script = Path(__file__).resolve().parents[1] / "compare_bench.py"
        proc = subprocess.run(
            [sys.executable, str(script), str(base), str(base)],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("PathPlanning/JPS", proc.stdout)
        self.assertEqual(before_files, set(self.root.iterdir()))

        out_json = self.root / "out" / "diff.json"
        proc_out = subprocess.run(
            [sys.executable, str(script), str(base), str(base), "--json-out", str(out_json)],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_out.returncode, 0, proc_out.stderr)
        parsed = json.loads(out_json.read_text(encoding="utf-8"))
        self.assertEqual(parsed["verdict"], "PASS")

    def test_strict_pass_uses_raw_samples_and_ignores_aggregates(self) -> None:
        base_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 12.0, 11.0]})
        cand_payload = self.strict_payload("run-after", {"Bench/A": [10.0, 12.0, 11.0]})
        # Aggregates deliberately disagree with raw samples; strict must compute from raw samples.
        for entry in base_payload["benchmarks"]:
            if entry.get("aggregate_name") == "median":
                entry["real_time"] = 1.0
                entry["cpu_time"] = 1.0
        for entry in cand_payload["benchmarks"]:
            if entry.get("aggregate_name") == "median":
                entry["real_time"] = 1000.0
                entry["cpu_time"] = 1000.0
        base = self.write_json("strict_base.json", base_payload)
        cand = self.write_json("strict_cand.json", cand_payload)

        report = compare_reports(base, cand, strict=True)
        self.assertEqual(report["verdict"], "PASS")
        self.assertTrue(report["strict"])
        self.assertAlmostEqual(report["rows"][0]["baseline_ns"], 11e6, places=3)
        self.assertAlmostEqual(report["rows"][0]["candidate_ns"], 11e6, places=3)
        self.assertEqual(report["rows"][0]["status"], "NEUTRAL")

        out_json = self.root / "strict_out.json"
        with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(cand), "--strict", "--json-out", str(out_json)])
        self.assertEqual(rc, 0, err.getvalue())
        self.assertIn("Mode     : strict", out.getvalue())
        parsed = json.loads(out_json.read_text(encoding="utf-8"))
        self.assertEqual(parsed["verdict"], "PASS")
        self.assertTrue(parsed["strict"])

    def test_strict_both_cpu_scaling_enabled_warns_only(self) -> None:
        base = self.write_json(
            "scaling_base.json",
            self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]}, cpu_scaling_enabled=True),
        )
        cand = self.write_json(
            "scaling_cand.json",
            self.strict_payload("run-after", {"Bench/A": [10.0, 11.0]}, cpu_scaling_enabled=True),
        )
        report = compare_reports(base, cand, strict=True)
        self.assertEqual(report["verdict"], "PASS")
        self.assertTrue(any("cpu_scaling_enabled" in warning for warning in report["warnings"]))

    def test_strict_threshold_boundary_regression_exits_nonzero(self) -> None:
        base = self.write_json(
            "boundary_base.json",
            self.strict_payload("run-before", {"Bench/A": [3.0, 3.0]}),
        )
        cand = self.write_json(
            "boundary_cand.json",
            self.strict_payload("run-after", {"Bench/A": [3.15, 3.15]}),
        )
        report = compare_reports(base, cand, threshold=5.0, strict=True)
        self.assertEqual(report["verdict"], "REGRESSION_DETECTED")
        self.assertEqual(report["counts"]["regressed"], 1)

        out_json = self.root / "boundary_out.json"
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(cand), "--strict", "--json-out", str(out_json)])
        self.assertEqual(rc, 1)
        self.assertIn("STRICT_REGRESSION", err.getvalue())
        self.assertNotIn("STRICT_INVALID", err.getvalue())
        parsed = json.loads(out_json.read_text(encoding="utf-8"))
        self.assertEqual(parsed["verdict"], "REGRESSION_DETECTED")
        self.assertNotEqual(parsed["verdict"], "PASS")

    def test_strict_rejects_same_file_with_distinct_invalid_error_and_no_json(self) -> None:
        base = self.write_json(
            "same_base.json",
            self.strict_payload("run-before", {"Bench/A": [10.0, 10.0]}),
        )
        self.assert_compare_error_contains("STRICT_INVALID", base, base, strict=True)
        out_json = self.root / "invalid_out.json"
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(base), "--strict", "--json-out", str(out_json)])
        self.assertEqual(rc, 2)
        self.assertIn("STRICT_INVALID", err.getvalue())
        self.assertNotIn("STRICT_REGRESSION", err.getvalue())
        self.assertFalse(out_json.exists())

    def test_strict_rejects_empty_missing_extra_sample_count_and_shared_omission(self) -> None:
        base_samples = {"Bench/A": [10.0, 10.0], "Bench/B": [20.0, 20.0]}
        base_expected = ["Bench/A", "Bench/B"]
        base = self.write_json("set_base.json", self.strict_payload("run-before", base_samples))

        empty_payload = self.strict_payload("run-after", base_samples)
        empty_payload["benchmarks"] = []
        empty = self.write_json("set_empty.json", empty_payload)
        missing = self.write_json(
            "set_missing.json",
            self.strict_payload(
                "run-after",
                {"Bench/A": [10.0, 10.0]},
                nav_inputs_overrides={"expected_names": base_expected},
            ),
        )
        extra = self.write_json(
            "set_extra.json",
            self.strict_payload(
                "run-after",
                {"Bench/A": [10.0, 10.0], "Bench/B": [20.0, 20.0], "Bench/C": [1.0, 1.0]},
                nav_inputs_overrides={"expected_names": base_expected},
            ),
        )
        more_samples = self.write_json(
            "set_more.json",
            self.strict_payload(
                "run-after",
                {"Bench/A": [10.0, 10.0, 10.0], "Bench/B": [20.0, 20.0, 20.0]},
                nav_inputs_overrides={"repetitions": 2},
            ),
        )
        omitted_base = self.write_json(
            "set_omit_base.json",
            self.strict_payload(
                "run-before",
                base_samples,
                nav_inputs_overrides={"expected_names": ["Bench/A"]},
            ),
        )
        omitted_cand = self.write_json(
            "set_omit_cand.json",
            self.strict_payload(
                "run-after",
                base_samples,
                nav_inputs_overrides={"expected_names": ["Bench/A"]},
            ),
        )

        self.assert_compare_error_contains("empty benchmark result", base, empty, strict=True)
        self.assert_compare_error_contains("missing in report", base, missing, strict=True)
        self.assert_compare_error_contains("extra in report", base, extra, strict=True)
        self.assert_compare_error_contains("raw sample count mismatch", base, more_samples, strict=True)
        # Both reports omit Bench/B from expected_names; reconciliation must still catch it.
        self.assert_compare_error_contains("extra in report", omitted_base, omitted_cand, strict=True)

    def test_strict_rejects_bad_repetition_index_and_inconsistent_repetitions(self) -> None:
        cand = self.write_json(
            "rep_cand.json",
            self.strict_payload("run-after", {"Bench/A": [10.0, 11.0]}),
        )

        duplicate_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
        duplicate_iterations = [
            entry for entry in duplicate_payload["benchmarks"] if entry["run_type"] == "iteration"
        ]
        duplicate_iterations[1]["repetition_index"] = 0
        duplicate = self.write_json("rep_duplicate.json", duplicate_payload)
        self.assert_compare_error_contains("duplicate repetition_index", duplicate, cand, strict=True)

        incomplete_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
        incomplete_entries = incomplete_payload["benchmarks"]
        incomplete_entries.remove(
            next(entry for entry in incomplete_entries if entry.get("repetition_index") == 1)
        )
        incomplete = self.write_json("rep_incomplete.json", incomplete_payload)
        self.assert_compare_error_contains("incomplete repetition_index", incomplete, cand, strict=True)

        missing_index_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
        next(
            entry for entry in missing_index_payload["benchmarks"] if entry.get("repetition_index") == 0
        ).pop("repetition_index")
        missing_index = self.write_json("rep_missing_index.json", missing_index_payload)
        self.assert_compare_error_contains("invalid repetition_index", missing_index, cand, strict=True)

        inconsistent_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
        inconsistent_payload["benchmarks"][-1]["repetitions"] = 1
        inconsistent = self.write_json("rep_inconsistent.json", inconsistent_payload)
        self.assert_compare_error_contains("inconsistent repetitions", inconsistent, cand, strict=True)

        for bad_value, needle in ((0.0, "non-positive raw sample"), (float("nan"), "invalid numeric metric")):
            bad_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
            next(
                entry for entry in bad_payload["benchmarks"] if entry.get("repetition_index") == 0
            )["real_time"] = bad_value
            bad = self.write_json("rep_bad_sample.json", bad_payload)
            self.assert_compare_error_contains(needle, bad, cand, strict=True)

        bool_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
        next(
            entry for entry in bool_payload["benchmarks"] if entry.get("repetition_index") == 0
        )["real_time"] = True
        bool_sample = self.write_json("rep_bool_sample.json", bool_payload)
        self.assert_compare_error_contains("invalid numeric metric", bool_sample, cand, strict=True)

        overflow_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
        overflow_entry = next(
            entry for entry in overflow_payload["benchmarks"] if entry.get("repetition_index") == 0
        )
        overflow_entry["real_time"] = 1e308
        overflow_entry["time_unit"] = "s"
        overflow_sample = self.write_json("rep_overflow_sample.json", overflow_payload)
        self.assert_compare_error_contains("non-finite unit-converted time", overflow_sample, cand, strict=True)

        huge_reps = 10**9
        huge_base_payload = self.strict_payload(
            "run-before",
            {"Bench/A": [10.0]},
            nav_inputs_overrides={"repetitions": huge_reps},
        )
        huge_cand_payload = self.strict_payload(
            "run-after",
            {"Bench/A": [10.0]},
            nav_inputs_overrides={"repetitions": huge_reps},
        )
        for payload in (huge_base_payload, huge_cand_payload):
            for entry in payload["benchmarks"]:
                entry["repetitions"] = huge_reps
        huge_base = self.write_json("rep_huge_base.json", huge_base_payload)
        huge_cand = self.write_json("rep_huge_cand.json", huge_cand_payload)
        self.assert_compare_error_contains("incomplete repetition_index", huge_base, huge_cand, strict=True)

    def test_strict_rejects_duplicate_and_invalid_aggregates(self) -> None:
        cand = self.write_json(
            "agg_cand.json",
            self.strict_payload("run-after", {"Bench/A": [10.0, 11.0]}),
        )

        duplicate_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
        median_entry = next(
            entry for entry in duplicate_payload["benchmarks"] if entry.get("aggregate_name") == "median"
        )
        duplicate_payload["benchmarks"].append(dict(median_entry))
        duplicate = self.write_json("agg_duplicate.json", duplicate_payload)
        self.assert_compare_error_contains("duplicate aggregate", duplicate, cand, strict=True)

        for bad_value, needle in ((0.0, "non-positive aggregate"), (float("inf"), "invalid numeric metric")):
            bad_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
            median = next(
                entry for entry in bad_payload["benchmarks"] if entry.get("aggregate_name") == "median"
            )
            median["real_time"] = bad_value
            bad = self.write_json("agg_bad.json", bad_payload)
            self.assert_compare_error_contains(needle, bad, cand, strict=True)

        bool_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
        next(
            entry for entry in bool_payload["benchmarks"] if entry.get("aggregate_name") == "median"
        )["real_time"] = True
        bool_agg = self.write_json("agg_bool.json", bool_payload)
        self.assert_compare_error_contains("invalid numeric metric", bool_agg, cand, strict=True)

        overflow_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 11.0]})
        overflow_agg = next(
            entry for entry in overflow_payload["benchmarks"] if entry.get("aggregate_name") == "median"
        )
        overflow_agg["real_time"] = 1e308
        overflow_agg["time_unit"] = "s"
        overflow_file = self.write_json("agg_overflow.json", overflow_payload)
        self.assert_compare_error_contains("non-finite unit-converted time", overflow_file, cand, strict=True)

    def test_strict_environment_missing_or_mismatched(self) -> None:
        base_payload = self.strict_payload("run-before", {"Bench/A": [10.0, 10.0]})
        base = self.write_json("env_base.json", base_payload)
        cand = self.write_json(
            "env_cand.json",
            self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]}),
        )
        for key in ("host_name", "num_cpus", "library_build_type", "cpu_scaling_enabled"):
            payload = self.strict_payload("run-before", {"Bench/A": [10.0, 10.0]})
            del payload["context"][key]
            missing = self.write_json(f"env_missing_{key}.json", payload)
            with self.subTest(key=key):
                self.assert_compare_error_contains("STRICT_INVALID", missing, cand, strict=True)

        for key, value in (
            ("host_name", "other-box"),
            ("num_cpus", 4),
            ("library_build_type", "debug"),
            ("cpu_scaling_enabled", True),
        ):
            mismatch = self.write_json(
                f"env_mismatch_{key}.json",
                self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]}, **{key: value}),
            )
            with self.subTest(key=key):
                self.assert_compare_error_contains("STRICT_INCOMPARABLE", base, mismatch, strict=True)

    def test_strict_protocol_and_run_id_rules_and_old_report(self) -> None:
        base = self.write_json(
            "proto_base.json",
            self.strict_payload("run-before", {"Bench/A": [10.0, 10.0]}),
        )
        cand = self.write_json(
            "proto_cand.json",
            self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]}),
        )
        self.assertEqual(compare_reports(base, cand, strict=True)["verdict"], "PASS")

        for key in ("nav_protocol", "nav_run_id"):
            for value in (None, "", "   "):
                payload = self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]})
                if value is None:
                    del payload["context"][key]
                else:
                    payload["context"][key] = value
                invalid = self.write_json(f"proto_invalid_{key}.json", payload)
                with self.subTest(key=key, value=value):
                    self.assert_compare_error_contains("STRICT_INVALID", base, invalid, strict=True)

        wrong_protocol = self.write_json(
            "proto_wrong.json",
            self.strict_payload(
                "run-after",
                {"Bench/A": [10.0, 10.0]},
                protocol="sha256:" + "0" * 64,
            ),
        )
        self.assert_compare_error_contains("nav_protocol mismatch", base, wrong_protocol, strict=True)

        tampered_payload = self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]})
        tampered_payload["context"]["nav_inputs"]["config"] = "tampered"
        tampered = self.write_json("proto_tampered.json", tampered_payload)
        self.assert_compare_error_contains("nav_protocol mismatch", base, tampered, strict=True)

        different_protocol = self.write_json(
            "proto_diff.json",
            self.strict_payload(
                "run-after",
                {"Bench/A": [10.0, 10.0]},
                nav_inputs_overrides={"config": "other-config"},
            ),
        )
        self.assert_compare_error_contains(
            "STRICT_INCOMPARABLE: nav_protocol mismatch", base, different_protocol, strict=True
        )

        same_run = self.write_json(
            "proto_same_run.json",
            self.strict_payload("run-before", {"Bench/A": [10.0, 10.0]}),
        )
        self.assert_compare_error_contains("nav_run_id must differ", base, same_run, strict=True)

        old_payload = {
            "context": {
                "host_name": "box",
                "num_cpus": 8,
                "library_build_type": "release",
                "cpu_scaling_enabled": False,
            },
            "benchmarks": [
                {
                    "name": "Bench/A",
                    "run_name": "Bench/A",
                    "run_type": "iteration",
                    "real_time": 10.0,
                    "cpu_time": 10.0,
                    "time_unit": "ms",
                }
            ],
        }
        old = self.write_json("old_report.json", old_payload)
        old_cand = self.write_json("old_report_cand.json", old_payload)
        self.assertEqual(compare_reports(old, old)["verdict"], "PASS")
        self.assert_compare_error_contains("STRICT_INVALID", old, old_cand, strict=True)

    def test_strict_nav_inputs_schema_validation(self) -> None:
        base = self.write_json(
            "nav_base.json",
            self.strict_payload("run-before", {"Bench/A": [10.0, 10.0]}),
        )

        for name, mutate in (
            ("missing", lambda ctx: ctx.pop("nav_inputs")),
            ("not_dict", lambda ctx: ctx.__setitem__("nav_inputs", ["Bench/A"])),
        ):
            payload = self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]})
            mutate(payload["context"])
            invalid = self.write_json(f"nav_{name}.json", payload)
            with self.subTest(case=name):
                self.assert_compare_error_contains("nav_inputs", base, invalid, strict=True)

        bad_expected_names: tuple[tuple[str, object], ...] = (
            ("missing", None),
            ("empty", []),
            ("not_list", "Bench/A"),
            ("duplicate", ["Bench/A", "Bench/A"]),
            ("non_string", ["Bench/A", 1]),
            ("blank", ["Bench/A", "   "]),
        )
        for name, value in bad_expected_names:
            payload = self.strict_payload(
                "run-after",
                {"Bench/A": [10.0, 10.0]},
                nav_inputs_overrides=(
                    {} if value is None else {"expected_names": value}
                ),
            )
            if value is None:
                payload["context"]["nav_inputs"].pop("expected_names")
            invalid = self.write_json(f"nav_expected_{name}.json", payload)
            with self.subTest(case=f"expected_names_{name}"):
                self.assert_compare_error_contains("STRICT_INVALID", base, invalid, strict=True)

        for name, value in (
            ("zero", 0),
            ("negative", -1),
            ("bool", True),
            ("string", "2"),
            ("float", 1.5),
        ):
            invalid = self.write_json(
                f"nav_repetitions_{name}.json",
                self.strict_payload(
                    "run-after",
                    {"Bench/A": [10.0, 10.0]},
                    nav_inputs_overrides={"repetitions": value},
                ),
            )
            with self.subTest(case=f"repetitions_{name}"):
                self.assert_compare_error_contains("STRICT_INVALID", base, invalid, strict=True)

        for name, value in (
            ("empty", ""),
            ("blank", "   "),
            ("not_string", 123),
        ):
            invalid = self.write_json(
                f"nav_filter_{name}.json",
                self.strict_payload(
                    "run-after",
                    {"Bench/A": [10.0, 10.0]},
                    nav_inputs_overrides={"filter": value},
                ),
            )
            with self.subTest(case=f"filter_{name}"):
                self.assert_compare_error_contains("STRICT_INVALID", base, invalid, strict=True)

        missing_filter_payload = self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]})
        missing_filter_payload["context"]["nav_inputs"].pop("filter")
        missing_filter = self.write_json("nav_filter_missing.json", missing_filter_payload)
        self.assert_compare_error_contains("STRICT_INVALID", base, missing_filter, strict=True)

    def test_strict_rejects_filter_option(self) -> None:
        base = self.write_json(
            "filter_base.json",
            self.strict_payload("run-before", {"Bench/A": [10.0, 10.0]}),
        )
        cand = self.write_json(
            "filter_cand.json",
            self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]}),
        )
        self.assert_compare_error_contains(
            "--filter cannot be combined with --strict",
            base,
            cand,
            strict=True,
            filter_pattern=".*",
        )
        self.assert_compare_error_contains(
            "--filter cannot be combined with --strict",
            base,
            cand,
            strict=True,
            filter_pattern="",
        )
        out_json = self.root / "filter_out.json"
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(cand), "--strict", "--filter", "Bench/A", "--json-out", str(out_json)])
        self.assertEqual(rc, 2)
        self.assertIn("--filter cannot be combined with --strict", err.getvalue())
        self.assertFalse(out_json.exists())

    def test_strict_json_out_refuses_existing_and_input_overwrite(self) -> None:
        base = self.write_json(
            "overwrite_base.json",
            self.strict_payload("run-before", {"Bench/A": [10.0, 10.0]}),
        )
        cand = self.write_json(
            "overwrite_cand.json",
            self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]}),
        )
        existing = self.root / "existing_out.json"
        existing.write_text("keep me\n", encoding="utf-8")
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(cand), "--strict", "--json-out", str(existing)])
        self.assertEqual(rc, 2)
        self.assertIn("refusing to overwrite", err.getvalue())
        self.assertEqual(existing.read_text(encoding="utf-8"), "keep me\n")

        base_before = base.read_text(encoding="utf-8")
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(cand), "--strict", "--json-out", str(base)])
        self.assertEqual(rc, 2)
        self.assertIn("refusing to overwrite", err.getvalue())
        self.assertEqual(base.read_text(encoding="utf-8"), base_before)

        link = self.root / "out_link.json"
        link.symlink_to(existing)
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(cand), "--strict", "--json-out", str(link)])
        self.assertEqual(rc, 2)
        self.assertIn("refusing to overwrite", err.getvalue())
        self.assertEqual(existing.read_text(encoding="utf-8"), "keep me\n")

    def test_default_json_out_refuses_input_paths_including_links(self) -> None:
        base = self.write_json(
            "jsonout_base.json",
            self.strict_payload("run-before", {"Bench/A": [10.0, 10.0]}),
        )
        cand = self.write_json(
            "jsonout_cand.json",
            self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]}),
        )
        base_before = base.read_bytes()
        cand_before = cand.read_bytes()

        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(cand), "--json-out", str(base)])
        self.assertEqual(rc, 2)
        self.assertIn("refusing to overwrite input", err.getvalue())
        self.assertEqual(base.read_bytes(), base_before)

        symlink = self.root / "jsonout_symlink.json"
        symlink.symlink_to(base)
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(cand), "--json-out", str(symlink)])
        self.assertEqual(rc, 2)
        self.assertIn("refusing to overwrite input", err.getvalue())
        self.assertEqual(base.read_bytes(), base_before)

        hardlink = self.root / "jsonout_hardlink.json"
        try:
            os.link(cand, hardlink)
        except OSError as exc:
            self.skipTest(f"hard links unavailable: {exc}")
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(cand), "--json-out", str(hardlink)])
        self.assertEqual(rc, 2)
        self.assertIn("refusing to overwrite input", err.getvalue())
        self.assertEqual(cand.read_bytes(), cand_before)

        existing_out = self.root / "jsonout_existing.json"
        existing_out.write_text("old\n", encoding="utf-8")
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
            rc = main([str(base), str(cand), "--json-out", str(existing_out)])
        self.assertEqual(rc, 0, err.getvalue())
        self.assertEqual(json.loads(existing_out.read_text(encoding="utf-8"))["verdict"], "PASS")

    def test_strict_json_out_uses_exclusive_create_for_race(self) -> None:
        base = self.write_json(
            "race_base.json",
            self.strict_payload("run-before", {"Bench/A": [10.0, 10.0]}),
        )
        cand = self.write_json(
            "race_cand.json",
            self.strict_payload("run-after", {"Bench/A": [10.0, 10.0]}),
        )
        out_json = self.root / "race_out.json"
        real_compare = compare_bench.compare_reports

        def racing_compare(*args: object, **kwargs: object) -> dict:
            report = real_compare(*args, **kwargs)
            out_json.write_text("race\n", encoding="utf-8")
            return report

        with mock.patch.object(compare_bench, "compare_reports", side_effect=racing_compare):
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
                rc = main([str(base), str(cand), "--strict", "--json-out", str(out_json)])
        self.assertEqual(rc, 2)
        self.assertIn("refusing to overwrite", err.getvalue())
        self.assertEqual(out_json.read_text(encoding="utf-8"), "race\n")

    def test_threshold_zero_equal_is_neutral_and_nonzero_changes_classified(self) -> None:
        base = self.write_json(
            "zero_base.json",
            self.strict_payload("run-before", {"Bench/A": [10.0]}),
        )
        equal = self.write_json(
            "zero_equal.json",
            self.strict_payload("run-after", {"Bench/A": [10.0]}),
        )
        higher = self.write_json(
            "zero_up.json",
            self.strict_payload("run-after-up", {"Bench/A": [10.000001]}),
        )
        lower = self.write_json(
            "zero_down.json",
            self.strict_payload("run-after-down", {"Bench/A": [9.999999]}),
        )

        for strict in (False, True):
            with self.subTest(strict=strict):
                equal_report = compare_reports(base, equal, threshold=0.0, strict=strict)
                self.assertEqual(equal_report["rows"][0]["status"], "NEUTRAL")
                self.assertEqual(equal_report["counts"]["neutral"], 1)
                self.assertEqual(equal_report["counts"]["improved"], 0)
                self.assertEqual(equal_report["counts"]["regressed"], 0)
                self.assertEqual(equal_report["verdict"], "PASS")

                higher_report = compare_reports(base, higher, threshold=0.0, strict=strict)
                self.assertEqual(higher_report["rows"][0]["status"], "REGRESSED")
                self.assertEqual(higher_report["counts"]["regressed"], 1)
                self.assertEqual(higher_report["counts"]["neutral"], 0)
                self.assertEqual(higher_report["verdict"], "REGRESSION_DETECTED")

                lower_report = compare_reports(base, lower, threshold=0.0, strict=strict)
                self.assertEqual(lower_report["rows"][0]["status"], "IMPROVED")
                self.assertEqual(lower_report["counts"]["improved"], 1)
                self.assertEqual(lower_report["counts"]["neutral"], 0)
                self.assertEqual(lower_report["verdict"], "PASS")

        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main([str(base), str(equal), "--threshold", "0"]), 0)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main([str(base), str(equal), "--threshold", "0", "--fail-on-regression"]), 0)
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(main([str(base), str(equal), "--threshold", "0", "--strict"]), 0)
            self.assertEqual(main([str(base), str(higher), "--threshold", "0", "--strict"]), 1)


if __name__ == "__main__":
    unittest.main()
