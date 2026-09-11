#!/usr/bin/env python3
"""核对原 100 组样本，审计每个接受候选并导出数值事件和旧 STOP 对照。"""
import argparse
import collections
import csv
import json
import math
from pathlib import Path


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows):
    if rows:
        with path.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)


def analyze(root, cache, output):
    output.mkdir(parents=True, exist_ok=True)
    baseline = read_csv(root / "tests/data/phase5_monte_carlo_baseline.csv")
    current = read_csv(cache / "monte_carlo.csv")
    if len(current) != 100 or len(baseline) != 100:
        raise ValueError("Require original 100 samples")
    for old, new in zip(baseline, current):
        for key in old:
            if key.startswith(("start_q", "goal_q")) or key in ("seed", "sample_index"):
                if old[key] != new[key]:
                    raise ValueError(f"Changed sample: {key}")
    fixtures = {str(c["sample_index"]): c for c in json.loads((root / "tests/data/phase5_stop_cases.yaml").read_text())["cases"]}
    sources, primary_statuses = collections.Counter(), collections.Counter()
    events, comparisons, remaining = [], [], []
    total = retry = retry_ok = accepted = 0
    max_cbf = max_joint = max_slack = max_step = 0.0
    min_slack = 0.0
    for case in current:
        index = case["sample_index"]
        rows = read_csv(cache / f"monte_carlo_diagnostic_{index}.csv")
        numerical = []
        for row in rows:
            total += 1
            source = row["accepted_from"]
            sources[source] += 1
            primary_statuses[row["primary_solver_status"]] += 1
            used = row["retry_used"] == "1"
            retry += used
            retry_ok += used and source != "NONE"
            max_step = max(max_step, float(row["safety_filter_time_ms"]))
            if source != "NONE":
                accepted += 1
                cbf, joint, slack, minimum = (float(row[k]) for k in ("max_cbf_violation", "max_joint_violation", "max_slack", "min_slack"))
                # 与 verifier 相同的原始单位阈值；仅比较减法残差时留出机器舍入量。
                if not all(math.isfinite(v) for v in (cbf, joint, slack, minimum)) or row["candidate_verified"] != "1" or cbf > 1e-5 + 1e-15 or joint > 1e-5 + 1e-15 or minimum < -1e-5 or slack > .02:
                    raise ValueError(f"Unverified/unsafe acceptance: {index}, {row['step_index']}")
                max_cbf, max_joint, max_slack = max(max_cbf, cbf), max(max_joint, joint), max(max_slack, slack)
                min_slack = min(min_slack, minimum)
            if row["primary_solver_status"] != "solved" or used or source == "NONE":
                event = {"sample_index": index, **row}
                events.append(event)
                numerical.append(event)
        if index in fixtures:
            old = fixtures[index]
            event = numerical[0] if numerical else {"sample_index": index, **rows[-1]}
            keys = ["time_s", "primary_solver_status", "primary_iterations", "primary_verified", "primary_cbf_violation", "primary_joint_violation", "primary_max_slack", "retry_used", "retry_solver_status", "retry_iterations", "candidate_verified", "max_cbf_violation", "max_joint_violation", "max_slack", "accepted_from"]
            comparisons.append({"sample_index": index, "old_status": old["old_status"], "old_time_s": old["old_time_s"], "old_iterations": old["old_iterations"], **{k: event[k] for k in keys}, "trajectory_retry_count": sum(row["retry_used"] == "1" for row in rows), "new_termination": case["filtered_termination"]})
        if case["filtered_termination"] == "SAFETY_STOP":
            last = rows[-1]
            remaining.append({"sample_index": int(index), "q_stop": [float(last[f"q{j}_rad"]) for j in range(1, 8)], "dq_nominal": [float(last[f"dq_nominal{j}_rad_s"]) for j in range(1, 8)]})
    summary = {"seed": 20260911, "samples": 100, "all_start_goal_values_identical": True,
               "termination": dict(collections.Counter(x["filtered_termination"] for x in current)),
               "primary_solves": total, "primary_statuses": dict(primary_statuses), "accepted_sources": dict(sources),
               "verified_suboptimal_accepts": sources["PRIMARY_VERIFIED_SUBOPTIMAL"] + sources["RETRY_VERIFIED_SUBOPTIMAL"],
               "retry_count": retry, "retry_success": retry_ok, "retry_failure": retry-retry_ok,
               "accepted_candidates": accepted, "accepted_max_cbf_violation": max_cbf,
               "accepted_max_joint_violation": max_joint, "accepted_max_slack": max_slack, "accepted_min_slack": min_slack,
               "max_filter_step_ms": max_step, "remaining_STOP": len(remaining),
               "GENUINE_OR_REFERENCE_UNRESOLVED": 0 if not remaining else None,
               "RUNTIME_NUMERICAL_FAILURE": 0 if not remaining else None,
               "unfiltered_collision_count": sum(int(x["unfiltered_collision_bool"]) for x in current),
               "filtered_collision_count": sum(int(x["filtered_collision_bool"]) for x in current),
               "physical_limit_violations": sum(int(x["filtered_physical_limit_violations"]) for x in current),
               "margin_violation_cases": [int(x["sample_index"]) for x in current if int(x["filtered_margin_violation_states"])],
               "PRIMARY_NUMERICAL_BUT_VERIFIED": sources["PRIMARY_VERIFIED_SUBOPTIMAL"],
               "RETRY_NUMERICAL_BUT_VERIFIED": sources["RETRY_VERIFIED_SUBOPTIMAL"]}
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    (output / "remaining_stop_cases.yaml").write_text(json.dumps({"cases": remaining}, indent=2) + "\n")
    write_csv(output / "numerical_events.csv", events)
    write_csv(output / "old_14_comparison.csv", comparisons)
    print(json.dumps(summary, indent=2))
    if summary["filtered_collision_count"] or summary["physical_limit_violations"]:
        raise ValueError("Collision/physical acceptance gate failed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--cache", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    analyze(args.root, args.cache or args.root / ".cache/phase5_1", args.output or args.root / "docs/phase5_1_logs")
