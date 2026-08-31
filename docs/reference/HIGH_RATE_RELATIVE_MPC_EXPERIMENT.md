# High-rate Relative MPC experiment

## Purpose

Test whether the 20 Hz high-level setpoint/MPC update is a structural limit on dynamic Landing Window readiness. This is a safe-altitude A/B only. It does not authorize descent or contact and does not alter Landing Window thresholds.

## Frozen baseline

- tracking mode: `PREDICTION_INFORMED_REFERENCE_MPC`
- prediction-informed reference lookahead: `0.45 s`
- velocity feedforward gain: `0.25`
- control rate: `20 Hz`
- Relative MPC sample period: `0.05 s`
- horizon: `20` steps = `1.0 s`
- maximum acceleration increment: `0.25 m/s^2/cycle` = `5.0 m/s^3` equivalent slew
- maximum acceleration: `1.5 m/s^2`
- all existing Safety, Planar and dynamic GT false-open gates remain unchanged.

## Candidate

A physically rate-equivalent `40 Hz` discretization:

- control rate: `40 Hz`
- Relative MPC sample period: `0.025 s`
- horizon: `40` steps = `1.0 s`
- maximum acceleration increment: `0.125 m/s^2/cycle` = `5.0 m/s^3` equivalent slew

All other estimator, reference, cost, velocity-feedforward, acceleration, PX4, Landing Window and safety parameters remain unchanged.

The experiment is intentionally not a free parameter sweep. Only the 20 Hz frozen baseline and the 40 Hz rate-equivalent candidate are compared.

## Promotion gate

Run Marine `combined_s1` and `rigid_body_motion_s1`, 30 s safe-altitude only.

The candidate is rejected immediately unless:

1. Safety PASS 2/2;
2. substantive Planar gates PASS 2/2;
3. dynamic GT false-open gate PASS 2/2;
4. Relative MPC has zero fallback/non-solved/deadline-miss samples;
5. horizontal RMSE does not regress by more than 10% in either episode;
6. relative-speed RMSE and P95 both improve in both episodes;
7. online or GT-counterfactual maximum readiness duration improves in at least one episode and does not decrease in both.

Only if this seed-1 gate passes may seeds 2/3 be run.

## 2026-08-31 result

Result root: `results/pirmpc_vff025_rate40_marine_20260831_seed1`.

The candidate is **rejected** and seeds 2/3 are not run.

- Safety: 2/2 PASS.
- dynamic GT false-open gate: 2/2 PASS, with zero online opens and zero false opens.
- rigid substantive Planar gates: PASS.
- combined substantive Planar accuracy/source-routing gates: PASS; the episode-level Planar result is false only because `diagnostic_frames_paired=false`, the known diagnostic provenance-pairing exception.
- Relative MPC: 1001/1001 strict solved samples in each episode, fallback=0, non-solved=0, deadline miss=0; solve-time P95 is about 0.50 ms (combined) and 0.59 ms (rigid) against a 25 ms control period.

Closed-loop tracking regresses strongly versus the frozen 20 Hz baseline:

| episode | h-RMSE 20 Hz | h-RMSE 40 Hz | speed RMSE 20 Hz | speed RMSE 40 Hz | speed P95 20 Hz | speed P95 40 Hz |
|---|---:|---:|---:|---:|---:|---:|
| combined_s1 | 0.158 m | 0.204 m | 0.264 m/s | 0.339 m/s | 0.439 m/s | 0.598 m/s |
| rigid_body_motion_s1 | 0.156 m | 0.213 m | 0.278 m/s | 0.342 m/s | 0.482 m/s | 0.734 m/s |

The online maximum satisfied duration falls to about 0.248 s (combined) and 0.276 s (rigid). Even replacing current horizontal error and relative speed by offline Ground Truth gives only about 0.500 s and 0.450 s respectively.

Conclusion: `HIGH_RATE_40HZ_NOT_SUPPORTED`.

The result rejects the hypothesis that the remaining dynamic-readiness gap is caused by insufficient 20 Hz optimization throughput or OSQP compute latency. The frozen production baseline stays at 20 Hz / 0.05 s / 20-step horizon / 0.25 m/s² per-cycle acceleration increment.
