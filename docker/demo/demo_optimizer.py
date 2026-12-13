#!/usr/bin/env python3
"""Offline run of the FogROS2-Config/Sky optimizer (fogros2/scripts/test_optimization.py).

The upstream SkyOptimization class launches three SkyPilot benchmark clusters (min / mid /
max vCPU candidates of a benchmark YAML), scrapes `sky bench show` for seconds-per-step and
$/hour, fits time and cost models (linear / power / exponential / logarithmic / hyperbolic,
best R^2), and solves two SLSQP problems over the vCPU count:
  * minimise total cost subject to total time <= max_time
  * minimise total time subject to total cost <= max_cost
followed by an integer floor/ceil rounding.

Here the two cloud steps (createBenchmarks writes YAML copies, runSkyBenchmarks runs
`sky bench launch/show/down`) are replaced by injecting benchmark measurements, so nothing
is launched and no credentials are needed. Everything else (YAML parsing of the candidate
list, regression model selection, setup-time estimate, the constrained optimisation, integer
rounding and result reporting) is the upstream code, unchanged.

Benchmark measurements (environment variable DEMO_BENCH_CSV, columns
cpus,sec_per_step,usd_per_hour,num_steps,duration_s) default to a synthetic Dex-Net-like
profile: sec/step = 0.35 + 6.0 / cpus (+-2 % noise), AWS general-purpose on-demand price of
0.048 USD per vCPU-hour, 180 s of cluster setup.

The optimizer answer is then checked against an exhaustive search over integer vCPU counts
1..max on the fitted models. Prints `[demo] RESULT: PASS|FAIL`.
"""
import argparse
import contextlib
import csv
import io
import runpy
import os
import shutil
import sys
import tempfile

import numpy as np

REPO_SCRIPTS = os.environ.get(
    "FOGROS2_SCRIPTS", "/home/root/fog_ws/src/fogros2/scripts")


def load_upstream():
    path = os.path.join(REPO_SCRIPTS, "test_optimization.py")
    return runpy.run_path(path)  # module namespace; main() is not run


def synthetic_bench(cpus_list, seed=0):
    rng = np.random.default_rng(seed)
    rows = []
    for cpus in cpus_list:
        sps = (0.35 + 6.0 / cpus) * (1.0 + rng.uniform(-0.02, 0.02))
        price = 0.048 * cpus
        num_steps = int(300 / sps)
        duration = int(round(180 + sps * num_steps))
        rows.append((cpus, sps, price, num_steps, duration))
    return rows


def read_bench(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append((int(r["cpus"]), float(r["sec_per_step"]), float(r["usd_per_hour"]),
                         int(r["num_steps"]), int(r["duration_s"])))
    return rows


def make_offline_class(module, bench_rows):
    class OfflineSkyOptimization(module["SkyOptimization"]):
        def createBenchmarks(self):
            if self.debug_:
                print("[offline] skipping creation of benchmark_cpu_*.yaml (cloud step)")

        def runSkyBenchmarks(self):
            table = {r[0]: r for r in bench_rows}
            for cpus in self.relevant_cpu_list_:
                if cpus not in table:
                    raise SystemExit("no benchmark row for %d vCPUs" % cpus)
                _, sps, price, steps, duration = table[cpus]
                print("[offline] benchmark %3d vCPUs: %.4f s/step, %.3f $/h, %d steps in %d s"
                      % (cpus, sps, price, steps, duration))
                self.benchmark_time_results_.append((cpus, sps))
                self.benchmark_cost_results_.append((cpus, price / self.SECONDS_PER_HOUR))
                self.num_steps_and_duration_.append((steps, duration, cpus, sps))

    return OfflineSkyOptimization


def brute_force(opt, cpu_max):
    cpus = np.arange(1, cpu_max + 1)
    cost = np.array([float(opt.costFunction()(c)) for c in cpus])
    time = np.array([float(opt.timeFunction()(c)) for c in cpus])
    ok_t = time <= opt.max_time_
    ok_c = cost <= opt.max_cost_
    best_cost = int(cpus[ok_t & ok_c][np.argmin(cost[ok_t & ok_c])]) if np.any(ok_t & ok_c) else None
    best_time = int(cpus[ok_t & ok_c][np.argmin(time[ok_t & ok_c])]) if np.any(ok_t & ok_c) else None
    return best_cost, best_time


def run_case(cls, yaml_name, steps, max_cost, max_time, expect_feasible):
    print("\n=== case: steps=%d max_cost=$%.2f max_time=%.0f s ===" % (steps, max_cost, max_time))
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            opt = cls(yaml_name, steps, max_cost, max_time, True)
    except (IndexError, ValueError) as err:
        out = buf.getvalue()
        print("\n".join(out.splitlines()[-12:]))
        print("[demo] optimizer raised %s: %s" % (type(err).__name__, err))
        return not expect_feasible
    out = buf.getvalue()
    keep = [ln for ln in out.splitlines()
            if ln.startswith(("CPU Min", "CPU Mid", "CPU Max", "Time Model", "Cost Model",
                              "Average setup", "Program yielded", "Successful", "Failed",
                              "Optimal hardware", "Total Cost", "Total Time", "[offline]",
                              "Time constraint", "Cost constraint", "COST Optim", "TIME Optim"))]
    print("\n".join(keep))
    cpu_max = opt.relevant_cpu_list_[2]
    bf_cost, bf_time = brute_force(opt, cpu_max)
    got = {str(s[0]).split(".")[-1]: int(s[1][0]) for s in opt.solutions_in_constraints_}
    print("[demo] optimizer (in constraints): %s | exhaustive search: cost-optimal=%s, time-optimal=%s"
          % (got, bf_cost, bf_time))
    if not expect_feasible:
        return bf_cost is None and len(opt.solutions_in_constraints_) == 0
    return got.get("COST") == bf_cost and got.get("TIME") == bf_time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--yaml", default=os.path.join(REPO_SCRIPTS, "..", "..", "benchmark.yaml"))
    ap.add_argument("--steps", type=int, default=int(os.environ.get("DEMO_STEPS", "1000")))
    args = ap.parse_args()

    module = load_upstream()
    workdir = os.environ.get("DEMO_OUT_DIR") or tempfile.mkdtemp(prefix="fogros2_sky_opt_")
    os.makedirs(workdir, exist_ok=True)
    shutil.copy(args.yaml, os.path.join(workdir, "benchmark.yaml"))
    os.chdir(workdir)  # upstream resolves the yaml path relative to cwd

    bench_csv = os.environ.get("DEMO_BENCH_CSV")
    if bench_csv:
        rows = read_bench(bench_csv)
        print("[demo] benchmark measurements from %s" % bench_csv)
    else:
        rows = synthetic_bench([1, 2, 4, 8, 16, 32, 64, 96, 128])
        print("[demo] synthetic benchmark measurements (sec/step = 0.35 + 6/cpus, 0.048 $/vCPU-h, 180 s setup)")
    cls = make_offline_class(module, rows)

    steps = args.steps
    results = [
        ("loose constraints", run_case(cls, "benchmark.yaml", steps, 2.00, 4000, True)),
        ("time-bound", run_case(cls, "benchmark.yaml", steps, 2.00, 1000, True)),
        ("cost-bound", run_case(cls, "benchmark.yaml", steps, 0.12, 4000, True)),
        ("infeasible", run_case(cls, "benchmark.yaml", steps, 0.05, 300, False)),
    ]
    print("\n[demo] summary:")
    for name, ok in results:
        print("[demo]   %-18s %s" % (name, "OK" if ok else "MISMATCH"))
    ok = all(r[1] for r in results)
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
