#!/usr/bin/env python3
"""Compare two Google Benchmark JSON reports (baseline vs candidate).

Read-only by default; prints a GitHub-flavored Markdown comparison table to stdout.
Uses Python 3.10+ standard library only.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import sys
from typing import Any

UNIT_TO_NS: dict[str, float] = {
    "ns": 1.0,
    "us": 1e3,
    "ms": 1e6,
    "s": 1e9,
}

AGGREGATE_SUFFIXES = ("_mean", "_median", "_stddev", "_cv")


class CompareError(ValueError):
    """Raised when input files or arguments are invalid."""


def to_ns(value: Any, unit: Any, label: str) -> float:
    if not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise CompareError(f"invalid numeric metric for {label}: {value!r}")
    if unit not in UNIT_TO_NS:
        raise CompareError(f"unsupported time_unit for {label}: {unit!r}")
    return float(value) * UNIT_TO_NS[unit]


def format_ns_pair(base_ns: float | None, cand_ns: float | None) -> tuple[str, str]:
    ref = base_ns if (base_ns is not None and base_ns > 0.0) else (cand_ns or 0.0)
    if ref >= 1e9:
        scale, suffix = 1e9, "s"
    elif ref >= 1e6:
        scale, suffix = 1e6, "ms"
    elif ref >= 1e3:
        scale, suffix = 1e3, "us"
    else:
        scale, suffix = 1.0, "ns"

    def fmt(val: float | None) -> str:
        if val is None:
            return "-"
        return f"{val / scale:.3f} {suffix}"

    return fmt(base_ns), fmt(cand_ns)


def normalize_run_name(entry: dict[str, Any]) -> str:
    run_name = entry.get("run_name")
    if isinstance(run_name, str) and run_name:
        return run_name
    name = entry.get("name")
    if not isinstance(name, str) or not name:
        raise CompareError(f"benchmark entry missing name/run_name: {entry!r}")
    for suffix in AGGREGATE_SUFFIXES:
        if name.endswith(suffix):
            return name[: -len(suffix)]
    return name


def load_benchmark_json(path: Path) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    if not path.is_file():
        raise CompareError(f"benchmark JSON not found: {path}")
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise CompareError(f"failed to parse JSON {path}: {exc}") from exc
    if not isinstance(payload, dict) or not isinstance(payload.get("benchmarks"), list):
        raise CompareError(f"invalid Google Benchmark JSON schema in {path}: missing 'benchmarks' list")
    context = payload.get("context", {})
    if not isinstance(context, dict):
        context = {}
    return context, payload["benchmarks"]


def extract_series(
    entries: list[dict[str, Any]],
    metric: str,
    aggregate: str,
    name_filter: re.Pattern[str] | None,
    source_label: str,
) -> dict[str, dict[str, Any]]:
    grouped: dict[str, dict[str, Any]] = {}
    for entry in entries:
        if not isinstance(entry, dict):
            raise CompareError(f"invalid benchmark entry in {source_label}: {entry!r}")
        run_name = normalize_run_name(entry)
        if name_filter and not name_filter.search(run_name):
            continue
        if entry.get("error_occurred"):
            msg = entry.get("error_message", "unknown error")
            raise CompareError(f"benchmark error in {source_label} [{run_name}]: {msg}")

        bucket = grouped.setdefault(run_name, {"iterations": [], "aggregates": {}})
        run_type = entry.get("run_type", "iteration")
        if run_type == "aggregate":
            agg_name = entry.get("aggregate_name")
            if agg_name in ("median", "mean") and metric in entry:
                bucket["aggregates"][agg_name] = to_ns(entry[metric], entry.get("time_unit"), run_name)
            elif agg_name == "cv" and metric in entry and isinstance(entry[metric], (int, float)):
                bucket["aggregates"]["cv"] = float(entry[metric])
        elif run_type == "iteration":
            if metric not in entry:
                raise CompareError(f"metric '{metric}' missing in {source_label} [{run_name}]")
            bucket["iterations"].append(to_ns(entry[metric], entry.get("time_unit"), run_name))

    result: dict[str, dict[str, Any]] = {}
    for run_name, bucket in grouped.items():
        if aggregate in bucket["aggregates"]:
            value_ns = bucket["aggregates"][aggregate]
            source = f"aggregate:{aggregate}"
        elif bucket["iterations"]:
            if aggregate == "mean":
                value_ns = statistics.fmean(bucket["iterations"])
            else:
                value_ns = statistics.median(bucket["iterations"])
            source = f"iterations:{aggregate}"
        else:
            raise CompareError(f"no usable samples for {source_label} [{run_name}]")
        result[run_name] = {
            "value_ns": value_ns,
            "samples": len(bucket["iterations"]),
            "source": source,
            "cv": bucket["aggregates"].get("cv"),
        }
    return result


def _is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _same_input_file(baseline_path: Path, candidate_path: Path) -> bool:
    try:
        if baseline_path.resolve() == candidate_path.resolve():
            return True
    except (OSError, RuntimeError):
        pass
    try:
        return baseline_path.exists() and candidate_path.exists() and baseline_path.samefile(candidate_path)
    except (OSError, RuntimeError):
        return False


def strict_to_ns(value: Any, unit: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise CompareError(f"STRICT_INVALID: invalid numeric metric for {label}: {value!r}")
    try:
        value_ns = to_ns(value, unit, label)
    except CompareError as exc:
        raise CompareError(f"STRICT_INVALID: {exc}") from exc
    if not math.isfinite(value_ns):
        raise CompareError(
            f"STRICT_INVALID: non-finite unit-converted time for {label}: {value!r} {unit!r}"
        )
    return value_ns


def validate_nav_inputs(ctx: dict[str, Any], label: str) -> tuple[list[str], int]:
    inputs = ctx.get("nav_inputs")
    if not isinstance(inputs, dict):
        raise CompareError(f"STRICT_INVALID: context field 'nav_inputs' must be a dict in {label}")
    expected_names = inputs.get("expected_names")
    if not isinstance(expected_names, list) or not expected_names:
        raise CompareError(f"STRICT_INVALID: nav_inputs.expected_names must be a non-empty list in {label}")
    seen: set[str] = set()
    for name in expected_names:
        if not isinstance(name, str) or not name.strip():
            raise CompareError(
                f"STRICT_INVALID: nav_inputs.expected_names must contain non-empty strings in {label}"
            )
        if name in seen:
            raise CompareError(f"STRICT_INVALID: duplicate nav_inputs.expected_names entry {name!r} in {label}")
        seen.add(name)
    repetitions = inputs.get("repetitions")
    if not _is_int(repetitions) or repetitions <= 0:
        raise CompareError(
            f"STRICT_INVALID: nav_inputs.repetitions must be a positive int in {label}: {repetitions!r}"
        )
    filter_value = inputs.get("filter")
    if not isinstance(filter_value, str) or not filter_value.strip():
        raise CompareError(f"STRICT_INVALID: nav_inputs.filter must be a non-empty string in {label}")
    protocol = ctx.get("nav_protocol")
    if not isinstance(protocol, str) or not protocol.strip():
        raise CompareError(f"STRICT_INVALID: context field 'nav_protocol' must be a non-empty string in {label}")
    try:
        canonical = json.dumps(inputs, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    except (TypeError, ValueError) as exc:
        raise CompareError(f"STRICT_INVALID: nav_inputs not JSON serializable in {label}: {exc}") from exc
    expected_protocol = "sha256:" + hashlib.sha256(canonical.encode()).hexdigest()
    if protocol != expected_protocol:
        raise CompareError(
            f"STRICT_INVALID: nav_protocol mismatch with nav_inputs fingerprint in {label}: "
            f"expected={expected_protocol!r}, got={protocol!r}"
        )
    return expected_names, repetitions


def validate_strict_context(
    base_ctx: dict[str, Any],
    cand_ctx: dict[str, Any],
    baseline_label: str,
    candidate_label: str,
) -> tuple[tuple[list[str], int], tuple[list[str], int]]:
    parsed: list[tuple[list[str], int]] = []
    for label, ctx in ((baseline_label, base_ctx), (candidate_label, cand_ctx)):
        for key in ("host_name", "num_cpus", "library_build_type", "cpu_scaling_enabled"):
            if key not in ctx:
                raise CompareError(f"STRICT_INVALID: context field '{key}' missing in {label}")
            value = ctx[key]
            if key == "num_cpus":
                if not _is_int(value) or value <= 0:
                    raise CompareError(f"STRICT_INVALID: context field 'num_cpus' invalid in {label}: {value!r}")
            elif key == "cpu_scaling_enabled":
                if not isinstance(value, bool):
                    raise CompareError(
                        f"STRICT_INVALID: context field 'cpu_scaling_enabled' invalid in {label}: {value!r}"
                    )
            elif not isinstance(value, str) or not value.strip():
                raise CompareError(f"STRICT_INVALID: context field '{key}' invalid in {label}: {value!r}")
        run_id = ctx.get("nav_run_id")
        if not isinstance(run_id, str) or not run_id.strip():
            raise CompareError(f"STRICT_INVALID: context field 'nav_run_id' must be a non-empty string in {label}")
        parsed.append(validate_nav_inputs(ctx, label))
    for key in ("host_name", "num_cpus", "library_build_type", "cpu_scaling_enabled"):
        if base_ctx[key] != cand_ctx[key]:
            raise CompareError(
                f"STRICT_INCOMPARABLE: context mismatch for '{key}': "
                f"baseline={base_ctx[key]!r}, candidate={cand_ctx[key]!r}"
            )
    if base_ctx["nav_protocol"] != cand_ctx["nav_protocol"]:
        raise CompareError(
            f"STRICT_INCOMPARABLE: nav_protocol mismatch: "
            f"baseline={base_ctx['nav_protocol']!r}, candidate={cand_ctx['nav_protocol']!r}"
        )
    if base_ctx["nav_run_id"] == cand_ctx["nav_run_id"]:
        raise CompareError(
            f"STRICT_INCOMPARABLE: nav_run_id must differ between baseline and candidate, "
            f"both are {base_ctx['nav_run_id']!r}"
        )
    return parsed[0], parsed[1]


def extract_strict_series(
    entries: list[dict[str, Any]],
    metric: str,
    aggregate: str,
    source_label: str,
) -> tuple[dict[str, dict[str, Any]], int | None]:
    grouped: dict[str, dict[str, Any]] = {}
    report_repetitions: int | None = None
    for entry in entries:
        if not isinstance(entry, dict):
            raise CompareError(f"STRICT_INVALID: invalid benchmark entry in {source_label}: {entry!r}")
        try:
            run_name = normalize_run_name(entry)
        except CompareError as exc:
            raise CompareError(f"STRICT_INVALID: {exc}") from exc
        if entry.get("error_occurred"):
            msg = entry.get("error_message", "unknown error")
            raise CompareError(f"STRICT_INVALID: benchmark error in {source_label} [{run_name}]: {msg}")

        repetitions = entry.get("repetitions")
        if not _is_int(repetitions) or repetitions <= 0:
            raise CompareError(
                f"STRICT_INVALID: invalid repetitions in {source_label} [{run_name}]: {repetitions!r}"
            )
        if report_repetitions is None:
            report_repetitions = repetitions
        elif report_repetitions != repetitions:
            raise CompareError(
                f"STRICT_INVALID: inconsistent repetitions in {source_label}: "
                f"expected {report_repetitions}, got {repetitions} for [{run_name}]"
            )

        bucket = grouped.setdefault(
            run_name,
            {
                "iterations": [],
                "indices": set(),
                "aggregate_names": set(),
                "repetitions": repetitions,
            },
        )
        run_type = entry.get("run_type", "iteration")
        if metric not in entry:
            raise CompareError(f"STRICT_INVALID: metric '{metric}' missing in {source_label} [{run_name}]")
        if run_type == "aggregate":
            agg_name = entry.get("aggregate_name")
            if not isinstance(agg_name, str) or not agg_name:
                raise CompareError(
                    f"STRICT_INVALID: aggregate entry missing aggregate_name in {source_label} [{run_name}]"
                )
            if agg_name in bucket["aggregate_names"]:
                raise CompareError(
                    f"STRICT_INVALID: duplicate aggregate '{agg_name}' in {source_label} [{run_name}]"
                )
            bucket["aggregate_names"].add(agg_name)
            value_ns = strict_to_ns(entry[metric], entry.get("time_unit"), run_name)
            if agg_name in ("stddev", "cv"):
                if value_ns < 0.0:
                    raise CompareError(
                        f"STRICT_INVALID: negative aggregate '{agg_name}' value in "
                        f"{source_label} [{run_name}]: {entry[metric]!r}"
                    )
            elif value_ns <= 0.0:
                raise CompareError(
                    f"STRICT_INVALID: non-positive aggregate '{agg_name}' time in "
                    f"{source_label} [{run_name}]: {entry[metric]!r}"
                )
        elif run_type == "iteration":
            rep_index = entry.get("repetition_index")
            if not _is_int(rep_index) or rep_index < 0 or rep_index >= repetitions:
                raise CompareError(
                    f"STRICT_INVALID: invalid repetition_index in {source_label} [{run_name}]: "
                    f"{rep_index!r} (repetitions={repetitions})"
                )
            if rep_index in bucket["indices"]:
                raise CompareError(
                    f"STRICT_INVALID: duplicate repetition_index {rep_index} in {source_label} [{run_name}]"
                )
            bucket["indices"].add(rep_index)
            value_ns = strict_to_ns(entry[metric], entry.get("time_unit"), run_name)
            if value_ns <= 0.0:
                raise CompareError(
                    f"STRICT_INVALID: non-positive raw sample time in {source_label} [{run_name}]: "
                    f"{entry[metric]!r}"
                )
            bucket["iterations"].append((rep_index, value_ns))
        else:
            raise CompareError(
                f"STRICT_INVALID: unexpected run_type {run_type!r} in {source_label} [{run_name}]"
            )

    result: dict[str, dict[str, Any]] = {}
    for run_name, bucket in grouped.items():
        repetitions = bucket["repetitions"]
        if len(bucket["indices"]) != repetitions:
            raise CompareError(
                f"STRICT_INVALID: incomplete repetition_index for {source_label} [{run_name}]: "
                f"expected {repetitions} unique indices in 0..{repetitions - 1}, "
                f"got {len(bucket['indices'])}"
            )
        samples = [value_ns for _, value_ns in sorted(bucket["iterations"])]
        value_ns = statistics.fmean(samples) if aggregate == "mean" else statistics.median(samples)
        if not math.isfinite(value_ns) or value_ns <= 0.0:
            raise CompareError(
                f"STRICT_INVALID: invalid computed {aggregate} time for {source_label} [{run_name}]: {value_ns!r}"
            )
        result[run_name] = {
            "value_ns": value_ns,
            "samples": len(samples),
            "source": f"iterations:{aggregate}",
            "cv": None,
            "repetitions": repetitions,
        }
    return result, report_repetitions


def reconcile_strict_report(
    series: dict[str, dict[str, Any]],
    report_repetitions: int | None,
    expected_names: list[str],
    expected_repetitions: int,
    label: str,
) -> None:
    if not series:
        raise CompareError(f"STRICT_INCOMPARABLE: empty benchmark result in {label}")
    expected = set(expected_names)
    actual = set(series)
    missing = sorted(expected - actual)
    extra = sorted(actual - expected)
    if missing or extra:
        raise CompareError(
            f"STRICT_INCOMPARABLE: nav_inputs.expected_names mismatch in {label}: "
            f"missing in report={missing}, extra in report={extra}"
        )
    if report_repetitions != expected_repetitions:
        sample_counts = sorted({item["samples"] for item in series.values()})
        raise CompareError(
            f"STRICT_INCOMPARABLE: raw sample count mismatch / nav_inputs.repetitions mismatch in {label}: "
            f"expected={expected_repetitions}, report repetitions={report_repetitions}, "
            f"raw sample counts={sample_counts}"
        )


def check_context_warnings(base_ctx: dict[str, Any], cand_ctx: dict[str, Any]) -> list[str]:
    warnings: list[str] = []
    for key in ("library_build_type", "host_name", "num_cpus"):
        if key in base_ctx and key in cand_ctx and base_ctx[key] != cand_ctx[key]:
            warnings.append(f"context mismatch for '{key}': baseline={base_ctx[key]!r}, candidate={cand_ctx[key]!r}")
    if base_ctx.get("cpu_scaling_enabled") or cand_ctx.get("cpu_scaling_enabled"):
        warnings.append("cpu_scaling_enabled=true detected; small deltas (<5%) may reflect CPU frequency jitter")
    return warnings


def compare_reports(
    baseline_path: Path,
    candidate_path: Path,
    metric: str = "real_time",
    aggregate: str = "median",
    threshold: float = 5.0,
    filter_pattern: str | None = None,
    strict: bool = False,
) -> dict[str, Any]:
    if threshold < 0.0 or not math.isfinite(threshold):
        raise CompareError(f"threshold must be finite and >= 0, got {threshold}")
    if strict and filter_pattern is not None:
        raise CompareError(
            "STRICT_INVALID: --filter cannot be combined with --strict; "
            "select benchmarks at collection time and record the filter in nav_inputs.filter"
        )
    compiled_filter = None
    if filter_pattern:
        try:
            compiled_filter = re.compile(filter_pattern)
        except re.error as exc:
            raise CompareError(f"invalid regex --filter {filter_pattern!r}: {exc}") from exc
    if strict and _same_input_file(baseline_path, candidate_path):
        raise CompareError(
            f"STRICT_INVALID: baseline and candidate refer to the same input file: {baseline_path}"
        )

    base_ctx, base_entries = load_benchmark_json(baseline_path)
    cand_ctx, cand_entries = load_benchmark_json(candidate_path)
    if strict:
        (base_expected, base_expected_reps), (cand_expected, cand_expected_reps) = validate_strict_context(
            base_ctx, cand_ctx, str(baseline_path), str(candidate_path)
        )
        base_series, base_reps = extract_strict_series(base_entries, metric, aggregate, str(baseline_path))
        cand_series, cand_reps = extract_strict_series(cand_entries, metric, aggregate, str(candidate_path))
        reconcile_strict_report(
            base_series, base_reps, base_expected, base_expected_reps, str(baseline_path)
        )
        reconcile_strict_report(
            cand_series, cand_reps, cand_expected, cand_expected_reps, str(candidate_path)
        )
    else:
        base_series = extract_series(base_entries, metric, aggregate, compiled_filter, str(baseline_path))
        cand_series = extract_series(cand_entries, metric, aggregate, compiled_filter, str(candidate_path))

    all_names = list(dict.fromkeys([*base_series.keys(), *cand_series.keys()]))
    rows: list[dict[str, Any]] = []
    speedup_logs: list[float] = []
    counts = {"matched": 0, "improved": 0, "regressed": 0, "neutral": 0, "added": 0, "removed": 0}
    threshold_epsilon = 1e-9 if strict and threshold > 0.0 else 0.0

    for name in all_names:
        in_base = name in base_series
        in_cand = name in cand_series
        if in_base and in_cand:
            counts["matched"] += 1
            base_ns = base_series[name]["value_ns"]
            cand_ns = cand_series[name]["value_ns"]
            if base_ns > 0.0 and cand_ns > 0.0:
                delta_pct = (cand_ns - base_ns) / base_ns * 100.0
                speedup = base_ns / cand_ns
                speedup_logs.append(math.log(speedup))
            elif base_ns == cand_ns:
                delta_pct = 0.0
                speedup = 1.0
                speedup_logs.append(0.0)
            else:
                delta_pct = math.inf if cand_ns > base_ns else -100.0
                speedup = 0.0 if cand_ns > base_ns else math.inf

            if threshold == 0.0:
                if delta_pct < 0.0:
                    status = "IMPROVED"
                elif delta_pct > 0.0:
                    status = "REGRESSED"
                else:
                    status = "NEUTRAL"
            elif delta_pct <= -threshold + threshold_epsilon:
                status = "IMPROVED"
            elif delta_pct >= threshold - threshold_epsilon:
                status = "REGRESSED"
            else:
                status = "NEUTRAL"
            counts[status.lower()] += 1

            rows.append(
                {
                    "name": name,
                    "baseline_ns": base_ns,
                    "candidate_ns": cand_ns,
                    "delta_pct": delta_pct,
                    "speedup": speedup,
                    "status": status,
                }
            )
        elif in_cand:
            counts["added"] += 1
            rows.append(
                {
                    "name": name,
                    "baseline_ns": None,
                    "candidate_ns": cand_series[name]["value_ns"],
                    "delta_pct": None,
                    "speedup": None,
                    "status": "ADDED",
                }
            )
        else:
            counts["removed"] += 1
            rows.append(
                {
                    "name": name,
                    "baseline_ns": base_series[name]["value_ns"],
                    "candidate_ns": None,
                    "delta_pct": None,
                    "speedup": None,
                    "status": "REMOVED",
                }
            )

    geomean_speedup = math.exp(statistics.fmean(speedup_logs)) if speedup_logs else None
    if counts["matched"] == 0:
        verdict = "NO_MATCHED_BENCHMARKS"
    elif counts["regressed"] > 0:
        verdict = "REGRESSION_DETECTED"
    else:
        verdict = "PASS"

    report = {
        "baseline": str(baseline_path),
        "candidate": str(candidate_path),
        "metric": metric,
        "aggregate": aggregate,
        "threshold_pct": threshold,
        "filter": filter_pattern,
        "warnings": check_context_warnings(base_ctx, cand_ctx),
        "counts": counts,
        "geomean_speedup": geomean_speedup,
        "verdict": verdict,
        "rows": rows,
    }
    if strict:
        report["strict"] = True
    return report


def render_markdown(report: dict[str, Any]) -> str:
    lines: list[str] = []
    lines.append(
        f"Benchmark Comparison ({report['metric']}, {report['aggregate']}, threshold=+/-{report['threshold_pct']:.1f}%)"
    )
    lines.append(f"- Baseline : `{report['baseline']}`")
    lines.append(f"- Candidate: `{report['candidate']}`")
    if report.get("strict"):
        lines.append("- Mode     : strict")
    if report["filter"]:
        lines.append(f"- Filter   : `{report['filter']}`")
    for warn in report["warnings"]:
        lines.append(f"- [WARN] {warn}")
    lines.append("")
    lines.append("| Benchmark | Baseline | Candidate | Delta (%) | Speedup | Status |")
    lines.append("| :--- | ---: | ---: | ---: | ---: | :--- |")

    for row in report["rows"]:
        base_str, cand_str = format_ns_pair(row["baseline_ns"], row["candidate_ns"])
        if row["delta_pct"] is None:
            delta_str = "-"
            speedup_str = "-"
        else:
            delta_str = f"{row['delta_pct']:+.2f}%"
            speedup_str = f"{row['speedup']:.2f}x"
        lines.append(
            f"| `{row['name']}` | {base_str} | {cand_str} | {delta_str} | {speedup_str} | {row['status']} |"
        )

    counts = report["counts"]
    gm = f"{report['geomean_speedup']:.2f}x" if report["geomean_speedup"] is not None else "N/A"
    lines.append("")
    lines.append(
        f"Summary: verdict={report['verdict']}, matched={counts['matched']}, "
        f"improved={counts['improved']}, regressed={counts['regressed']}, "
        f"neutral={counts['neutral']}, added={counts['added']}, removed={counts['removed']}, "
        f"geomean_speedup={gm}"
    )
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Compare two Google Benchmark JSON files (before vs after code changes)."
    )
    parser.add_argument("baseline", type=Path, help="Path to baseline (before) Google Benchmark JSON.")
    parser.add_argument("candidate", type=Path, help="Path to candidate (after) Google Benchmark JSON.")
    parser.add_argument(
        "--metric",
        choices=("real_time", "cpu_time"),
        default="real_time",
        help="Timing field to compare (default: real_time).",
    )
    parser.add_argument(
        "--aggregate",
        choices=("median", "mean"),
        default="median",
        help="Statistic to use when multiple repetitions exist (default: median).",
    )
    parser.add_argument(
        "--threshold",
        type=float,
        default=5.0,
        help="Percentage threshold for IMPROVED/REGRESSED status (default: 5.0).",
    )
    parser.add_argument(
        "--filter",
        default=None,
        help="Optional regex to filter benchmark names.",
    )
    parser.add_argument(
        "--fail-on-regression",
        action="store_true",
        help="Return exit code 1 if any benchmark regresses beyond --threshold or no benchmarks match.",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        help="Require comparable raw Google Benchmark reports; compute from raw samples and exit non-zero on any non-PASS.",
    )
    parser.add_argument(
        "--json-out",
        type=Path,
        default=None,
        help="Optional path to write machine-readable comparison JSON.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.json_out is not None:
        out_is_input = _same_input_file(args.json_out, args.baseline) or _same_input_file(
            args.json_out, args.candidate
        )
        if out_is_input:
            prefix = "STRICT_INVALID: " if args.strict else ""
            print(
                f"ERROR: {prefix}refusing to overwrite input --json-out path: {args.json_out}",
                file=sys.stderr,
            )
            return 2
        if args.strict and (args.json_out.exists() or args.json_out.is_symlink()):
            print(
                f"ERROR: STRICT_INVALID: refusing to overwrite existing --json-out path: {args.json_out}",
                file=sys.stderr,
            )
            return 2
    try:
        report = compare_reports(
            baseline_path=args.baseline,
            candidate_path=args.candidate,
            metric=args.metric,
            aggregate=args.aggregate,
            threshold=args.threshold,
            filter_pattern=args.filter,
            strict=args.strict,
        )
    except CompareError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    print(render_markdown(report))
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        json_text = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
        if args.strict:
            try:
                with args.json_out.open("x", encoding="utf-8") as out_file:
                    out_file.write(json_text)
            except FileExistsError:
                print(
                    f"ERROR: STRICT_INVALID: refusing to overwrite existing --json-out path: {args.json_out}",
                    file=sys.stderr,
                )
                return 2
        else:
            args.json_out.write_text(json_text, encoding="utf-8")

    if args.strict:
        if report["verdict"] != "PASS":
            kind = "STRICT_REGRESSION" if report["verdict"] == "REGRESSION_DETECTED" else "STRICT_FAILURE"
            counts = report["counts"]
            print(
                f"ERROR: {kind}: verdict={report['verdict']}, matched={counts['matched']}, "
                f"regressed={counts['regressed']}",
                file=sys.stderr,
            )
            return 1
        return 0
    if args.fail_on_regression and report["verdict"] != "PASS":
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
