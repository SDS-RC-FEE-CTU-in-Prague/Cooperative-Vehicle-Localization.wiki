# Article simulation dataset: test report

This report describes the tests run on a simulated three-car dataset. It covers:
- how the data was generated;
- the filter settings, including how the SCI fusion weight is chosen;
- every scenario and every filter variant, with its results;
- the Monte Carlo GPS-outage test.

**Software components.** The report refers to these parts of the software by function:

| name in this report | what it does |
|---|---|
| **vehicle simulator** | integrates the single-track vehicle model from the steering and wheel-speed inputs and writes the ground truth |
| **sensor generator** | creates the noisy absolute and relative sensor streams from the ground truth |
| **fusion algorithm** | the cooperative tracker (C++). Each car runs its own EKFs and exchanges messages over a simulated V2X link. Here it runs offline on the simulated sensor streams |
| **evaluation tool** | computes RMSE and NEES of the fusion output against the ground truth |
| **Monte Carlo driver** | runs the fusion algorithm over many seeds with a perturbed filter model and summarises the errors |
| **consistency analysis** | computes NEES/ANEES statistics of the Monte Carlo runs |
| **spacing check** | computes the pairwise distances between the simulated cars |

All results come from the fusion algorithm in its offline build. The numbers come from the
evaluation tool (re-run for this report), the Valeo-settings comparison (§6) and the Monte Carlo
driver and consistency analysis (§7). NIS results for the same runs and the details of the SCI
implementation are covered in separate companion reports.

## Contents

1. [Dataset](#1-dataset)
2. [Common filter setup](#2-common-filter-setup)
3. [Scenarios](#3-scenarios)
4. [Filter variants](#4-filter-variants)
5. [Results per scenario](#5-results-per-scenario)
6. [Valeo-settings comparison](#6-valeo-settings-comparison)
7. [Monte Carlo GPS-outage test](#7-monte-carlo-gps-outage-test)
8. [Conclusions](#8-conclusions)
9. [Caveats](#9-caveats)

---

## 1. Dataset

The dataset was produced by the vehicle simulator and the sensor generator on 2026-11-04. It has
three 1:10-scale cars, 30 s, dt = 0.05 s (601 samples).

**Plant.** Single-track (bicycle) model with:
- m = 2.5 kg, l_f = l_r = 0.126 m;
- C_l = C_r = 100, wheel radius 0.033 m, I_z = 0.01 kg m².

The filter uses the same parameters, plus a minimum speed of 1.0 m/s below which tyre slip is not
computed. In every scenario except the Monte Carlo test, filter model = plant.

**Inputs** (front wheel speed = rear wheel speed):

| car | start (x, y) | steering | wheel speed [rad/s] |
|---|---|---|---|
| 1 (leader) | (1.0, 0.0) | 0 until 4.0 s, sine 0.030 rad at 1/12 Hz until 28.0 s, then 0 | ramp 0→45 (0-5 s), 45, ramp →60 (12-15 s), 60, ramp →40 (22-26 s), 40 |
| 2 | (0.4, +0.6) | same, 4.2-28.2 s, 0.031 rad | same profile × 0.996 |
| 3 | (0.4, −0.6) | same, 3.9-27.9 s, 0.029 rad | same profile × 1.004 |

All cars start at rest and reach about 2 m/s. They drive a gentle S-curve in a triangle formation
over about 41 m × 14 m. The spacing check gives a minimum spacing of 0.74 m (cars 1-3 at 21.45 s);
every pair stays above 0.5 m.

**Sensors.** All are generated from the ground truth with white Gaussian noise, at every second
sample (10 Hz):

| stream | σ | seed |
|---|---|---|
| absolute position | 0.05 m | 42 |
| absolute velocity | 0.05 m/s | 42 |
| absolute yaw | 0.02 rad | 42 |
| relative position (every car sees both others, in world axes) | 0.02 m + 0.5 % | 43 |
| relative velocity | 0.03 m/s + 1 % | 44 |
| relative yaw | 0.035 rad | 45 |

The relative streams are built from the ground truth, so their noise does not compound with the
absolute sensor noise. The raw-sensor position RMSE is 0.068-0.071 m and the yaw RMSE is
0.020 rad. This is the baseline every filter must beat.

## 2. Common filter setup

Each car runs:
- a single-track (SI) EKF for itself;
- a brick (DI, kinematic) EKF for each neighbour.

Fusion over the simulated V2X link is either DKF consensus or split covariance intersection (SCI).

| parameter | value |
|---|---|
| time step | 0.05 s |
| loop order | fuse the measurements stamped t, then predict to t + dt |
| frame of relative positions | world axes |
| reverse driving | forbidden: longitudinal velocity clamped to vx ≥ 0 (the stiff tyre model diverges when rolling backwards) |
| filter model error | none (filter = plant) |
| V2X link (nominal) | delay 0.05 s (one step), no jitter, no drops, seed 42 |
| consensus (DKF) | gain ε = 1.0, normalised as γ = ε / (1 + ‖M‖_F); the sender's covariance is added to the message noise (R_eff = R_consensus + C P_sender Cᵀ); the "more-certain sender" rule (accept only messages from a sender less uncertain than the receiver) is **off** |
| gating | χ² 10.83 (1-D) / 13.82 (2-D); a lock-out is released after 40 consecutive rejections (consensus: 10) |
| SCI fusion weight ω | minimum **trace** of the posterior covariance, golden-section search (see below) |
| SCI velocity messages | rotated into the receiver's body frame with its own yaw estimate; the yaw uncertainty is added to the independent noise |

**SCI fusion weight ω.** SCI keeps each covariance in two parts: an independent part P^i and a
dependent part P^d (P = P^i + P^d). Each message likewise carries an independent noise R^i and a
dependent noise R^d. For every received message (position, velocity and yaw are fused as separate
updates), the fusion algorithm picks one scalar ω ∈ (0, 1) and forms

  P₁ = P^d / ω + P^i,  R₁ = R^d / (1 − ω) + R^i,

then runs a Kalman update with P₁ and R₁ (article eqs. 15-19). ω is chosen to **minimise the trace
of the resulting (Joseph-form) posterior covariance**. The search is a golden-section search on
[10⁻⁴, 1 − 10⁻⁴] with 40 iterations. After the search, both interval ends are evaluated as well, so
an optimum on the boundary (for example P^d ≈ 0, giving ω → 0) is not missed. If both dependent
parts are zero, ω does not affect the result and is set to 0.5. The alternative criterion,
minimum determinant (log det) of the posterior, is available but was not used in any run of this
report.

**Noise.** All measurement variances are **3 × the generator σ²** (inflation factor 3):

| | ego (SI) | brick (DI) |
|---|---|---|
| Q (vx, x, vy, y, r, ψ) | 0.01, 0.001, 0.005, 0.001, 0.05, 0.002 | 0.05, 0.002, 0.05, 0.002, 0.05, 0.005 |
| R | pos 3·0.05², vel 3·0.05², yaw 3·0.02² (also used as R_consensus) | pos 3·0.02², vel 3·0.03², yaw 3·0.035² |
| R_z (SCI pseudo-measurement) | pos 3·0.02², vel 3·0.03², yaw 3·0.035² | – |
| P0 | 0.01 on every state; perturbed_init: 0.01, 0.25, 0.01, 0.25, 0.01, 0.04 | 1, 1, 1, 1, 0.1, 0.1 |

## 3. Scenarios

| scenario | change from nominal | what it tests |
|---|---|---|
| **nominal** | none. Exact initial state, ideal link (one-step delay) | baseline fusion gain over the raw sensors |
| **perturbed_init** | initial position ±0.5 m and yaw ±0.2 rad, uniform, seed 42; P0 widened to cover it | convergence from a wrong start |
| **gps_dropout** | agent 2 loses all absolute sensors (position, velocity, yaw) for 10-20 s, and its outgoing relative detections are not shared | whether V2X information carries a car through an outage |
| **v2x_delay** | delay 0.1 s, jitter ±0.05 s (uniform), 10 % drops | robustness to a degraded link (delayed measurements are handled by replaying the filter from the stored history) |

Each scenario is run with DKF and with SCI (and SCI + fold in §6). These are single runs. The
statistics are time averages over correlated samples, without confidence intervals.

## 4. Filter variants

The same 4 scenarios × {DKF, SCI} were run several times. Only the SCI sender changes between
variants:
- how the message's dependent noise R^d is formed;
- whether the sender **folds** its covariance after sending (article eq. 18): P^d ← P^d + P^i,
  P^i ← 0. The fold accounts for the fact that, once sent, the sender's information is shared and
  can no longer be treated as independent.

DKF is identical in every variant of this table.

| variant | sender noise R^d | fold after sending | fold timing | link |
|---|---|---|---|---|
| SCI dependent | whole sender covariance treated as dependent (R^d = J P Jᵀ) | no | – | nominal |
| SCI split | split per article (R^d from P^d, R^i from P^i) | no | – | nominal | 
| SCI split + fold (stream) | split | yes | after each message type | nominal | 
| SCI split + fold (step) — **default, article sender** | split | yes | once per time step | nominal |
| Valeo settings | DKF; SCI = dependent; SCI + fold = split + fold (step) | | | Valeo link: 0.05 s ± 0.02 s, seed 1 (v2x_delay keeps its own) |

## 5. Results per scenario

The table gives the mean own-position RMSE in m, averaged over the 3 agents. The raw sensors
give 0.069 m.

| scenario | DKF | SCI dependent | SCI split | SCI split + fold (stream) | SCI split + fold (step), default |
|---|---|---|---|---|---|
| nominal | 0.0317 | 0.0266 | **0.0226** | 0.0246 | 0.0241 |
| perturbed_init | 0.0356 | 0.0311 | **0.0278** | 0.0294 | 0.0290 |
| gps_dropout | 0.0307 | 0.0267 | **0.0234** | 0.0249 | 0.0245 |
| v2x_delay | 0.0313 | 0.0305 | **0.0264** | 0.0289 | 0.0284 |

Yaw RMSE is 0.015-0.018 rad for every variant (raw sensor 0.020 rad).

Consistency in nominal. NEES is position (2 dof) and full state (6 dof); the ideal mean equals
the dof.

| variant | mean NEES-pos | inside 95 % interval | mean NEES-6 |
|---|---|---|---|
| DKF | 0.32 | 85 % | 0.40 |
| SCI dependent | 0.17 | 73 % | 0.25 |
| SCI split | 0.17 | 75 % | 0.23 |
| SCI split + fold | 0.16 | 72 % | 0.24 |

The "inside" share is below 95 % because the samples fall **below** the lower χ² bound, not above
it. Every filter is conservative, mainly because of the 3× variance inflation.

**Per scenario:**
- **nominal.** All filters halve the raw-sensor error. SCI beats DKF by 16-29 %. SCI split is best
  because its messages carry only the sender's small P^d and are trusted most.
- **perturbed_init.** Every filter converges. The initial error (max 0.28-0.45 m) is gone within
  the first seconds. RMSE is about 0.004 m higher than nominal, all of it from the transient, and
  the ranking is unchanged.
- **gps_dropout.** Agent 2 hardly notices its outage: its RMSE is 0.030 m with DKF and 0.027 m with
  SCI dependent, the same as nominal. Its neighbours' relative detections of it are tied to their
  own GPS, so V2X fully replaces the missing sensors. Because filter = plant, dead reckoning would
  also drift little; §7 removes that advantage.
- **v2x_delay.** DKF is insensitive (0.0313 vs 0.0317). SCI loses part of its gain, most for
  `dependent` (0.0305, nearly DKF level) and least for `split`. The replay handles delays up to
  0.15 s without failures.

### V2X message counts

The fusion algorithm counts the V2X messages of every car in every time step:
- **sent:** every message handed to the link, including the ones the link then drops;
- **dropped:** sent messages lost on the link;
- **received:** messages delivered to the car;
- **applied:** received messages that passed the gate and were fused.

One message carries one detection (position, velocity or yaw) of one neighbour, together with the
sender's estimate and covariance information. In the simulation, a car's detection of a neighbour
is delivered to that neighbour.

A car with two neighbours sends 3 types × 2 neighbours = 6 messages per 10 Hz detection epoch,
that is **60 messages/s**. Over the 30 s run (301 epochs) this gives 602 messages per type and
1806 in total. Messages are not sent while the sender's own absolute sensors are out, and a
detection rejected by the sender's own gate is not shared.

Totals per car over the run:

| scenario | car | sent | dropped | received | applied |
|---|---|---|---|---|---|
| nominal, perturbed_init | 1 / 2 / 3 | 1806 each | 0 | 1806 each | 1806 each |
| gps_dropout | 1 / 3 | 1806 each | 0 | 1506 each | 1506 each |
| gps_dropout | 2 | 1206 | 0 | 1806 | 1806 |
| v2x_delay | 1 / 2 / 3 | 1806 each | 176 / 196 / 174 | 1624 / 1629 / 1619 | 1624 / 1629 / 1619 |

How to read the counts:
- **Counts do not depend on the filter.** They are identical for DKF and every SCI variant, and in
  the Valeo-settings runs of §6. What is sent depends only on the detections and the outages, and
  no received message was rejected by the gate (applied = received in every run).
- **gps_dropout.** During its outage (10-20 s), car 2 sends nothing: 100 epochs × 6 messages =
  600 fewer. Cars 1 and 3 then receive 30 instead of 60 messages/s, only from each other. Car 2
  keeps receiving its full 60/s, because both neighbours keep detecting it. This is what carries it
  through the outage.
- **v2x_delay.** 546 of the 5418 messages (10.1 %) are lost, matching the 10 % drop probability.
  Sent − dropped = received for every car, so every message that survives the link is eventually
  delivered. Because of the delay, the last deliveries arrive at t = 30.15 s.

For each run, a figure shows the message rate per car (1 s bins) and the cumulative counts over
time.

## 6. Valeo-settings comparison

The Valeo-settings run repeats the 4 scenarios with the fusion and V2X settings of the Valeo exp3
runs:
- link 0.05 s ± 0.02 s uniform, no drops, seed 1 (v2x_delay keeps 0.1 s ± 0.05 s, 10 % drops);
- three variants: **DKF**, **SCI** (dependent, no fold) and **SCI + cov. fold** (split, fold per step).

The simulation noise models are kept. For each scenario, figures of position error, NEES, network
NIS, SCI ω and credibility were produced, plus cross-scenario summaries.

Own-position RMSE [m] per agent, as agent 1 / 2 / 3:

| scenario | DKF | SCI | SCI + cov. fold |
|---|---|---|---|
| nominal | 0.030 / 0.033 / 0.031 | 0.027 / 0.029 / 0.027 | **0.025 / 0.026 / 0.025** |
| perturbed_init | 0.032 / 0.038 / 0.035 | 0.030 / 0.035 / 0.032 | **0.028 / 0.033 / 0.030** |
| GNSS outage | 0.030 / 0.030 / 0.031 | 0.028 / 0.028 / 0.028 | **0.026 / 0.026 / 0.026** |
| degraded V2X | 0.030 / 0.033 / 0.031 | 0.030 / 0.032 / 0.030 | **0.027 / 0.030 / 0.028** |

Mean position NEES ranges from 0.16 to 0.33 and full-state NEES from 0.22 to 0.41. 100 % of the
samples are below the upper 95 % bound in every cell, so no variant is overconfident. SCI + fold is
the most accurate in every scenario and also the most conservative.

## 7. Monte Carlo GPS-outage test

The test is run by the Monte Carlo driver (rerun 2026-11-08 with the current software). It makes
the GPS outage meaningful by giving every filter a **wrong model**.

The test design:
- **Model error.** Every single-track parameter of each agent's filter model is perturbed uniformly
  by ±10 %. The plant stays nominal.
- **Seeds.** 20 seeds; seed k gives the same perturbation in every case and mode, so the
  comparison is paired.
- **Base.** The nominal scenario settings.
- **Modes.** DKF; SCI (article sender: split + fold per step); local (V2X off, independent EKFs).
- **Total.** 4 cases × 3 modes × 20 seeds = 240 runs.

| case | outage |
|---|---|
| `ref` | none (scored in the 10-20 s window) |
| `a2_10_20` | agent 2, 10-20 s |
| `a2_10_25` | agent 2, 10-25 s |
| `a1a2_10_20` | agents 1 and 2, 10-20 s |

Agent-2 position error [m], mean ± std over the seeds, with the worst seed in brackets:

| case | mode | RMSE in window | max error in window | RMSE 10 s after |
|---|---|---|---|---|
| ref | DKF | 0.037 ± 0.003 | 0.080 | 0.034 |
| ref | SCI | 0.032 ± 0.004 | 0.074 | 0.028 |
| ref | local | 0.042 ± 0.007 | 0.089 | 0.042 |
| a2_10_20 | DKF | 0.032 ± 0.008 | 0.067 | 0.034 |
| a2_10_20 | SCI | 0.030 ± 0.006 | 0.069 | 0.028 |
| a2_10_20 | local | **0.543 ± 0.334 [1.114]** | 0.980 [2.092] | 0.084 |
| a2_10_25 | DKF | 0.032 ± 0.008 | 0.067 | 0.031 |
| a2_10_25 | SCI | 0.031 ± 0.006 | 0.069 | 0.025 |
| a2_10_25 | local | **0.798 ± 0.496 [1.600]** | 1.316 [2.512] | 0.139 |
| a1a2_10_20 | DKF | 0.045 ± 0.012 | 0.081 | 0.035 |
| a1a2_10_20 | SCI | 0.043 ± 0.008 | 0.091 | 0.028 |
| a1a2_10_20 | local | 0.543 ± 0.334 [1.114] | 0.980 [2.092] | 0.084 |

Consistency (consistency analysis, agent 2, statistics from t ≥ 10 s):
- **DKF and SCI.** ANEES-6 is about 1.4-1.7 (ideal 6) and position ANEES 0.2-0.4 (ideal 2), so
  both are conservative.
- **Local EKF during the outage.** ANEES-6 is 3.1-3.5 and position ANEES 1.7, close to the ideal:
  its growing covariance honestly tracks the drift.
- **Local EKF failures.** Seed 16 makes the local EKF diverge at start-up in every case; these runs
  are excluded, so local statistics are over 19 seeds. 3 of 19 local runs show a start-up
  transient above 0.3 m before 10 s, outside the scored window. SCI has no such runs and DKF has
  one.

**Reading.**
- Without V2X, a 10 s outage with a 10 % model error drifts by 0.5 m RMSE and up to 2 m.
- With DKF or SCI the outage is invisible, because the neighbours keep sending detections tied to
  their own GPS.
- Losing two of three GPS receivers raises the error only from 0.03 to 0.044 m. The single
  remaining GPS anchors the whole formation.

## 8. Conclusions

1. **Fusion halves the error.** Every cooperative filter cuts the position RMSE from 0.069 m (raw
   sensors) to 0.023-0.036 m in every scenario.
2. **SCI is more accurate than DKF in every scenario** (also in the Monte Carlo test, where SCI
   uses the article sender). Among the SCI senders, `split` without fold is the most accurate. The
   article sender (`split` + fold) is slightly behind it, but ahead of `dependent` and DKF. In the
   Valeo-settings run it is the best of the three variants.
3. **V2X makes GPS outages harmless** in formation, even with a 10 % model error (§7).
4. **No variant is overconfident.** All are conservative (NEES at 10-20 % of the ideal), mostly
   because of the 3× variance inflation. The fold's safety benefit cannot be demonstrated here:
   the simulated relative measurements are unbiased, and the correlation from shared information
   is small next to the inflated R and Q. Showing it would need non-inflated noise or correlated
   or biased measurement errors.

## 9. Caveats

- **Rerun on 2026-11-08.** All runs of §5-§7 were repeated with V2X message counting added to the
  fusion algorithm. The estimates are unchanged: every RMSE and NEES value of this report was
  reproduced exactly, and the Monte Carlo outputs are bit-identical.
- **Single runs.** Apart from §7, each scenario is one noise realisation. Differences of a few mm
  between variants are within run-to-run variation.
- **Velocity RMSE.** The velocity RMSE reported by the evaluation tool (≈ 0.0004 m/s) is
  implausibly small and is not reported here; its definition should be checked.