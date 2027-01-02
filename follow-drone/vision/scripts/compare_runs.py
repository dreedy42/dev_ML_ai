"""Did the follow program keep up? Compares the logs (CSV) of runs, for instance with and without the planner.

    python3 scripts/compare_runs.py logs/run_A.csv logs/run_B.csv ...

Only pictures in which the person is being followed count, and not the first 5 seconds."""
import csv
import sys

import numpy as np


def load(path: str) -> dict:
    with open(path, newline="") as f:
        rows = [r for r in csv.DictReader(f) if r["t"]]
    start = float(rows[0]["t"]) if rows else 0.0
    rows = [r for r in rows if float(r["t"]) - start > 5.0]
    def column(name, among):
        return np.array([float(r[name]) for r in among if r.get(name)])
    followed = [r for r in rows if r["lock"] == "locked"]
    if len(followed) < 300:
        raise SystemExit(f"{path}: the person was followed in only {len(followed)} pictures, which is too few to judge by")
    loop, work = column("loop_ms", followed), column("work_ms", followed)
    plan, steer = column("plan_ms", followed), column("steer_ms", followed)
    out = {"pictures a second": 1000.0 / loop.mean(), "pictures followed": len(followed),
           "pictures that came late (over 50 ms), % ": 100.0 * (loop > 50.0).mean(), "longest wait, ms": loop.max(),
           "work, median ms": np.median(work), "work, 99% ms": np.percentile(work, 99),
           "work over 33.3 ms, %": 100.0 * (work > 33.3).mean(),
           "steering, median ms": np.median(steer), "steering, 99% ms": np.percentile(steer, 99),
           "planned, % of pictures": 100.0 * len(plan) / len(followed)}
    if len(plan):
        out.update({"plan, median ms": np.median(plan), "plan, 99% ms": np.percentile(plan, 99), "plan, most ms": plan.max()})
    return out


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    runs = [load(p) for p in sys.argv[1:]]
    for p, letter in zip(sys.argv[1:], "ABCDEFGHIJKLMNOPQRSTUVWXYZ"):
        print(f"{letter} = {p}")
    names = list(dict.fromkeys(k for r in runs for k in r))
    for n in names:
        print(f"{n:42s}" + "".join(f"{r[n]:10.2f}" if n in r else f"{'-':>10s}" for r in runs))
