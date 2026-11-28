# LACA prototype: latency-aware cluster-head association

C++ discrete-event prototype for the load-balancing module of the Wipro-funded
Autonomous Warehouse Robotics Platform (BITS G529 Research Project I,
First Semester 2026–27).

Author: Krishna Agrawal (2025H1030050H) · Supervisor: Prof. Nikumani Choudhury

Every number in the final report comes from this code. You can re-run all of them
with the commands below. Building and running everything takes about one minute
on a laptop.

## What is inside

```
include/radio.hpp        link model: distance -> link rate -> airtime per packet
include/controller.hpp   the three association policies (no simulator dependency)
src/controller.cpp       NearestCH (B1), LeastLoaded (B2), LACA (proposed)
include/simulator.hpp    simulator configuration (every assumption in one struct)
src/simulator.cpp        event loop, mobility, handovers, FCFS CH queues, metrics
src/main.cpp             command line: key=value arguments -> one CSV row
scripts/run_experiments.py   runs all experiments (E0-E5) -> results/*.csv
scripts/analyze.py           tables (results/summary.md) and figures (results/figures)
results/                     the raw CSVs, summary and figures used in the report
```

The controller (`controller.hpp/.cpp`) does not include the simulator. It only
sees a snapshot: CH positions, device positions, current CH and estimated rates.
It returns moves. The same class can be dropped into the routing module's ns-3
setup.

## Build and run

Requirements: a C++17 compiler (g++ or clang++) and Python 3 with numpy, pandas,
scipy and matplotlib.

```bash
make                                   # builds ./laca_sim
python3 scripts/run_experiments.py     # about 1 minute, writes results/*.csv
python3 scripts/analyze.py             # writes results/summary.md and figures
```

To run a single experiment:

```bash
./laca_sim header=1 scenario=hotspot policy=laca seed=1 margin=0.49
./laca_sim header=1 scenario=chfail  policy=nearest seed=3
./laca_sim header=1 scenario=uniform policy=laca_noguard seed=2
```

Policies: `nearest`, `leastloaded`, `laca`, `laca_noguard` (ablation).
Scenarios: `uniform` (S1), `hotspot` (S2), `chfail` (S4).
Any field of `Config` that `main.cpp` parses can be overridden. Examples:
`hot_frac=0.4`, `tau=0.02`, `dwell=1`, `rho_max=0.8`, `n_robots=100`.

## What the simulator models

- Six cluster heads (CHs) on a 120 m × 60 m floor. Each CH has one radio,
  served first come, first served. A packet holds the radio for its airtime:
  50 µs overhead plus size divided by link rate. The link rate drops with
  distance: 54, 24 or 12 Mbit/s within 15, 30 or 45 m.
- 80 mobile robots (random waypoint, 1.5 m/s). Each sends Class A control
  (100 B every 10 ms), Class B telemetry (250 B every 100 ms) and Class C bulk
  (1500 B, Poisson, 30/s).
- 60 static sensors (Class B) and 12 static cameras (Class C, 150/s).
- Handover: the device is cut off for τ = 30 ms. Its packets are buffered and
  then sent to the new CH. If a CH fails, there is an extra 50 ms to detect it.
- Measured latency: from packet creation to the end of its transmission at the
  CH. This covers access, CH queue and handover buffering. The TSN backbone is
  bounded by design and is not simulated.

Not modelled: fading and interference, MAC contention details, the TSN and the
shim layer, and the predictive planner.

## Assumptions

All parameters are in `Config` (`include/simulator.hpp`) and `CtrlParams`
(`include/controller.hpp`). The class budgets (Class A 5 ms, Class B 50 ms on
the access + CH segment) come from 3GPP TS 22.104 V18.4.0, Table 5.2-1
(mobile robots, transfer interval 1–50 ms, end-to-end latency below the
transfer interval). They assume a 10 ms (Class A) and 100 ms (Class B) transfer
interval, and that the access + CH segment gets half of the end-to-end budget.
Replace them with Wipro's numbers when available.

## Experiments (scripts/run_experiments.py)

| ID | What | Runs |
|---|---|---|
| E0 | Calibrate the noise margin m: 99th percentile of the controller's ΔJ estimation error, on seeds 101–105 (never used for evaluation) | 15 |
| E1 | Queue check: one CH, Poisson traffic, simulator vs Pollaczek–Khinchine formula | 54 |
| E2 | Budget sweep: one CH, real traffic mix, per-class p99 vs utilisation | 54 |
| E3 | Main comparison: S1/S2/S4 × B1/B2/LACA × 10 seeds | 90 |
| E4 | Guard ablation: LACA with m = 0 and LACA without the guard | 60 |
| E5 | Sensitivity: hot spot with 40/50/70/80 % of robots, 5 seeds | 60 |

Results are reported as the mean over seeds with a 95% confidence interval
(Student t). The measurement window is 80–200 s of a 240 s run.

## Seeds and reproducibility

Each run is fully determined by its seed (`std::mt19937_64`). Running the
scripts again gives identical results in every column except `ctrl_us`, the
controller's wall-clock run time, which depends on the machine. This was checked
by unzipping the package into an empty folder and re-running everything.
