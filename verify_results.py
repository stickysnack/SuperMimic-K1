"""Recompute the published K1 table from the per-clip records, without torch."""
import json
from math import isclose
from pathlib import Path
from statistics import fmean


def main():
    report = json.loads((Path(__file__).parent / "results/k1-400k.json").read_text())
    rows, summary = report["clips"], report["summary"]
    if sorted(r["index"] for r in rows) != list(range(2600)):
        raise ValueError("Missing or duplicate test index")
    failures = [r for r in rows if r["failed"]]
    complete = len(rows) - len(failures)
    coverage = fmean(min(r["steps"] / max(1, r["frames"] - 1), 1) for r in rows)
    if complete != summary["completed_without_failure"] or not isclose(coverage, summary["mean_coverage"]):
        raise ValueError("Completion or coverage mismatch")
    print(f"Completed {complete}/{len(rows)} ({complete/len(rows):.2%}); coverage {coverage:.2%}")
    for key, expected in summary["mean_before_reset"].items():
        value = fmean(r["mean"][key] for r in rows if r["valid_metric_steps"])
        if not isclose(value, expected):
            raise ValueError(f"Mismatch: {key}")
        print(key, f"{value*100:.2f} cm" if key.endswith("_m") else f"{value:.4f} rad")
    for row in failures:
        print(f"Stopped early: {row['name']} ({row['coverage']:.1%})")


if __name__ == "__main__":
    main()
