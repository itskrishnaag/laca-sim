#!/usr/bin/env python3
"""Run every experiment in the report and write raw CSVs to results/.

  E0  noise calibration  LACA with margin m = 0 on seeds 101-105 (NOT the
                         evaluation seeds) -> eta = 99th percentile of
                         |dJ_estimated - dJ_true|; the margin is set to this eta.
  E1  queue validation   one CH, Poisson traffic: measured mean wait vs the
                         Pollaczek-Khinchine formula
  E2  budget sweep       one CH, real traffic mix (periodic A/B): per-class p99
                         vs CH utilisation -> load at which each budget breaks
  E3  main comparison    uniform / hotspot / chfail x nearest / leastloaded /
                         laca, seeds 1-10
  E4  guard ablation     laca with m = 0 and laca without the guard, seeds 1-10
  E5  sensitivity        hot-spot size 40 / 50 / 70 / 80 % of robots, seeds 1-5

Usage:  python3 scripts/run_experiments.py      (from the laca-sim folder, after `make`)
"""
import csv, io, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(ROOT, "laca_sim")
OUT = os.path.join(ROOT, "results")
os.makedirs(OUT, exist_ok=True)


def run(args):
    out = subprocess.run([BIN, "header=1"] + [f"{k}={v}" for k, v in args.items()],
                         capture_output=True, text=True, check=True).stdout
    return list(csv.DictReader(io.StringIO(out)))[0]


def batch(name, jobs, extra=None):
    with ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as ex:
        rows = list(ex.map(run, jobs))
    if extra:
        for r, j in zip(rows, jobs):
            for k in extra:
                r[k] = j.get(k, "")
    path = os.path.join(OUT, name)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    print(f"{name}: {len(rows)} runs")
    return rows


SCEN = ["uniform", "hotspot", "chfail"]
SEEDS = range(1, 11)

# ---- E0: calibrate the noise margin on separate seeds ----------------------
e0 = batch("e0_eta_calibration.csv",
           [dict(scenario=s, policy="laca", seed=sd, margin=0) for s in SCEN for sd in range(101, 106)])
eta = max(float(r["eta_p99"]) for r in e0)
margin = round(eta + 0.005, 2)           # round up to 2 decimals
with open(os.path.join(OUT, "margin.txt"), "w") as f:
    f.write(f"eta_p99_max_over_calibration_runs={eta:.6f}\nmargin_used={margin}\n")
print(f"calibrated eta = {eta:.4f}  ->  margin m = {margin}")

# ---- E1 / E2: single-CH experiments ----------------------------------------
# Traffic mix = the system's mix (80 robots : 60 sensors : 12 cameras = 20 : 15 : 3),
# scaled by a factor s. Robots and sensors are whole devices; the 3 cameras' Poisson
# rate is scaled by s, which is the same aggregate traffic as 3*s cameras.
def single(s, poisson, seed):
    return dict(single_ch=1, all_poisson=int(poisson), single_dist=20, seed=seed,
                n_robots=round(20 * s), n_sensors=round(15 * s), n_cameras=3,
                camera_rate_C=150 * s, t_end=200, win_start=20, win_end=200, policy="nearest",
                scenario="single")

SCALES = [0.25, 0.4, 0.5, 0.6, 0.7, 0.75, 0.8, 0.85, 0.9, 0.95, 1.0, 1.05, 1.1, 1.15]
SCALES_HI = [1.18, 1.2, 1.22, 1.24]      # utilisation 0.93-0.98: longer runs (600 s) for stable tails
def single_long(s, poisson, seed):
    j = single(s, poisson, seed); j.update(t_end=600, win_start=50, win_end=600); return j
batch("e1_queue_validation.csv",
      [single(s, True, sd) for s in SCALES for sd in (1, 2, 3)] +
      [single_long(s, True, sd) for s in SCALES_HI for sd in (1, 2, 3)], extra=["camera_rate_C"])
batch("e2_budget_sweep.csv",
      [single(s, False, sd) for s in SCALES for sd in (1, 2, 3)] +
      [single_long(s, False, sd) for s in SCALES_HI for sd in (1, 2, 3)], extra=["camera_rate_C"])

# ---- E3: main comparison -----------------------------------------------------
jobs = []
for s in SCEN:
    for sd in SEEDS:
        jobs.append(dict(scenario=s, policy="nearest", seed=sd))
        jobs.append(dict(scenario=s, policy="leastloaded", seed=sd))
        jobs.append(dict(scenario=s, policy="laca", seed=sd, margin=margin))
batch("e3_main.csv", jobs)

# ---- E4: handover-cost guard ablation ---------------------------------------
jobs = []
for s in SCEN:
    for sd in SEEDS:
        jobs.append(dict(scenario=s, policy="laca", seed=sd, margin=0))
        jobs.append(dict(scenario=s, policy="laca_noguard", seed=sd))
batch("e4_guard_ablation.csv", jobs)

# ---- E5: sensitivity to the size of the hot spot -----------------------------
jobs = []
for hf in (0.4, 0.5, 0.7, 0.8):
    for sd in range(1, 6):
        for p in ("nearest", "leastloaded", "laca"):
            j = dict(scenario="hotspot", policy=p, seed=sd, hot_frac=hf)
            if p == "laca":
                j["margin"] = margin
            jobs.append(j)
batch("e5_sensitivity.csv", jobs, extra=["hot_frac"])

# ---- traces for the time-series figure (hot spot, seed 1) --------------------
for p in ("nearest", "leastloaded", "laca"):
    j = dict(scenario="hotspot", policy=p, seed=1, trace=os.path.join(OUT, f"trace_hotspot_{p}.csv"))
    if p == "laca":
        j["margin"] = margin
    run(j)
print("traces written")
