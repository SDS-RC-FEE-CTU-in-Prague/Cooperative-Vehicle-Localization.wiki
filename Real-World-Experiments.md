# exp3 over the real V2X link: test parameters

This is a one-page summary of the live three-car test. Each car's PC replayed its recorded exp3
data in real time and exchanged fusion messages through its own Valeo UCU.

**Software components.** The report refers to these parts of the software by function:

| name in this report | what it does |
|---|---|
| **fusion node** | the cooperative tracker (C++) running on each car PC. It runs the car's own EKF and the EKFs of its neighbours, and sends and receives fusion messages through the UCU |
| **V2X client** | the part of the fusion node that talks to the UCU over HTTP: queues, encodes and polls messages |
| **data preparation tool** | turns the recorded exp3 logs into time-aligned measurement and reference files for the fusion node |
| **offline twin** | the same fusion algorithm run on a PC on the same data, with a simulated zero-delay link |
| **V2X evaluation** | compares node runs with their offline twins and analyses the observed link (delivery, latency) |

All values come from the configuration and data packages deployed on the cars (identical
data metadata on all three cars) and from the node outputs and the V2X evaluation. The filter and
data design and the reference trajectory of the captur are described in separate companion
reports.

## 1. Schedule

| parameter | value |
|---|---|
| variant order | DKF → SCI → SCI + fold |
| run length | 194.65 s (3893 steps of 0.05 s) |
| gap between variants | 20 s |
| slot | 215 s; variant $k$ starts at `epoch + k·215 s` |
| total duration | ≈ 645 s |
| start epoch | common unix epoch, ≈ 1.794·10⁹. The exact value is not logged: the node log prints it rounded |
| clock sync | wall clock of each car PC (chrony/NTP); see §6 for the observed offset |
| completion | all 9 node runs (3 cars × 3 variants) finished at t = 194.65 s |

## 2. Cars and V2X endpoints

| car | agent id | neighbours | UCU URL | source port DKF / SCI / SCI + fold |
|---|---|---|---|---|
| civic | 1 | 2, 3 | `http://192.168.1.17:10987` | 4101 / 4201 / 4301 |
| captur | 2 | 1, 3 | `http://192.168.20.17:10987` | 4102 / 4202 / 4302 |
| passat | 3 | 1, 2 | `http://192.168.1.17:10987` | 4103 / 4203 / 4303 |

The target port is the variant's base port + the receiver id. Each variant uses its own port
range, so packets left over in the UCU from one variant are not picked up by the next.

V2X client (same for all cars and variants):
- polls the UCU every 0.02 s; HTTP timeout 5 s;
- inbound and outbound queues hold up to 1024 messages each;
- no artificial delay is added: the delay is the real link delay only.

## 3. Variants

| setting | DKF | SCI | SCI + fold |
|---|---|---|---|
| fusion method | DKF consensus | split covariance intersection | split covariance intersection |
| message format | JSON, one V2X message per fusion message (carries the sender covariance and the brick estimate) | compact binary, all messages of one step to one receiver in one V2X message | compact binary, as SCI |
| base target port | 4100 | 4200 | 4300 |
| SCI sender noise R^d | – | dependent: whole sender covariance treated as dependent | split: R^d from the dependent part P^d, R^i from the independent part P^i |
| covariance fold after sending | – | no | yes, once per time step (P^d ← P^d + P^i, P^i ← 0) |
| SCI fusion weight ω | – | minimum trace (see below) | minimum trace |
| SCI velocity messages | – | rotated into the receiver's body frame | rotated into the receiver's body frame |

**SCI fusion weight ω.** For every received message (position, velocity and yaw are fused as
separate updates), the fusion node picks one scalar ω ∈ (0, 1) and forms
P₁ = P^d / ω + P^i and R₁ = R^d / (1 − ω) + R^i. It then runs a Kalman update with P₁ and R₁.
ω is chosen to **minimise the trace of the resulting (Joseph-form) posterior covariance**. The
search is a golden-section search on [10⁻⁴, 1 − 10⁻⁴] with 40 iterations. Both interval ends are
also checked, so an optimum on the boundary is not missed. If both dependent parts are zero, ω is
set to 0.5. The alternative criterion (minimum determinant) was not used.

When a velocity message is rotated into the body frame, the receiver uses its own yaw estimate,
and the yaw uncertainty is added to the independent noise.

Common to all variants:

| setting | value |
|---|---|
| time step | 0.05 s |
| real-time pacing | on (each step is paced by the wall clock) |
| delayed measurements | handled: late messages are fused by replaying the filter from the stored history |
| frame of relative positions | body frame of the observing car |
| consensus gain | ε = 1.0, normalised as γ = ε / (1 + ‖M‖_F) |
| sender covariance in consensus | used: R_eff = R_consensus + C P_sender Cᵀ |
| "more-certain sender" rule (accept consensus messages only from a sender less uncertain than the receiver) | **off** in all variants, so they are compared under the same rule (the offline default is on). Its certainty ratio of 0.25 has no effect |
| filter model error | none (no artificial perturbation of the model parameters) |
| gating | χ² 10.83 (1-D) / 13.82 (2-D) |
| gate lock-out release | after 40 consecutive rejections (consensus: 10) |

## 4. Filter noise (all variants)

The values below are diagonals per 0.05 s step. The state order is
[vx, x, vy, y, yaw rate, yaw].

| term | ego (SI EKF) | brick (DI EKF of a neighbour) |
|---|---|---|
| Q | 0.05, 0.01, 0.05, 0.01, 0.02, 0.002 | 0.5, 0.02, 0.5, 0.02, 0.05, 0.005 |
| R_pos [m²] | 0.5, 0.5 | 1.0, 1.0 |
| R_vel | 0.05, 0.05 | 0.25, 0.25 |
| R_yaw | 0.003 | 0.02 |
| R_yaw_rate | 0.0005 | – |
| R_consensus_pos / vel / yaw | 0.5, 0.5 / 0.5, 0.5 / 0.02 | – |
| R_z_pos / vel / yaw (SCI pseudo-measurement) | 1.0, 1.0 / 0.25, 0.25 / 0.02 | – |
| P0 | civic: 1, 1, 1, 1, 0.1, 0.05 | 4, 25, 4, 25, 0.1, 0.1 |
|  | captur, passat: 1, 25, 1, 25, 0.1, 0.1 | |

The civic gets the small P0 because its GNSS fixes start right away. The passat gets the large
one because its first VBOX fix arrives only after 30.25 s. The captur has no GNSS.

## 5. Data (exp3, full test, prepared by the data preparation tool)

| parameter | value |
|---|---|
| experiment / window | exp3, window selected automatically: synced 15.078–209.678 s (time 0 = synced 15.078 s) |
| grid | dt = 0.05 s, 3893 steps |
| measurement rates | vehicle speed and yaw rate every step (20 Hz); GNSS and CASP every second step (10 Hz) |
| world frame | local ENU around the first civic Mosaic fix (50.23692° N, 14.90589° E, 245.3 m) |
| civic GNSS | Mosaic receiver; heading taken from its attitude output (logged in the pitch channel), heading offset 9.10°. Clock offset estimated by speed correlation (r = 0.99998) **+ 0.25 s shift** |
| passat GNSS | VBOX, used as both measurement and reference. Sync correlation 0.99991. Heading = VBOX navigation heading while the VBOX filter reports status 61, else course over ground; minimum speed for a heading 1 m/s |
| captur | no GNSS; reference chained from the CASP detections of it by the other cars (see the companion reference-trajectory report) |
| CASP cleaning | orientation fold on, max relative yaw 45°, association check 10 m |

The vehicle model parameters were fitted per car. Steering ratio is 15.5 for all cars.

| car | wheel radius fit [m] | own GNSS fixes | yaw fixes | CASP rows sent (link: rows) |
|---|---|---|---|---|
| civic | 0.3197 | 1939 | 1882 | civic→captur 1499, civic→passat 454 |
| captur | 0.3361 | 0 | 0 | captur→passat 1837 |
| passat | 0.3303 | 1588 | 1572 | passat→civic 575, passat→captur 1049 |

Association check, dropped / total detections:

| link | dropped / total |
|---|---|
| civic→captur | 367 / 4536 |
| civic→passat | 1050 / 2192 |
| captur→passat | 550 / 10326 |
| passat→civic | 0 / 1478 |
| passat→captur | 1316 / 4298 |

## 6. Observed link

Source: the link analysis of the V2X evaluation. Latency is sender wall clock at encoding to
receiver wall clock at reassembly, given in ms as median / p95.

| link | DKF: applied | DKF: latency | SCI: applied | SCI: latency | SCI + fold: applied | SCI + fold: latency |
|---|---|---|---|---|---|---|
| 3 → 1 | 96 % | 40 / 60 | 97 % | 30 / 40 | 97 % | 30 / 40 |
| 1 → 2 | 93 % | −90 / 490 | 100 % | −90 / −80 | 99 % | −80 / −70 |
| 3 → 2 | 87 % | −90 / 0.5 | 100 % | −90 / −70 | 97 % | −80 / −70 |
| 1 → 3 | 93 % | 40 / 60 | 94 % | 30 / 50 | 94 % | 30 / 50 |
| 2 → 3 | **57 %** | 170 / 190 | 96 % | 160 / 170 | 96 % | 150 / 170 |

How to read the table:
- **Captur clock offset.** Latencies into the captur are negative, and latencies out of it are
  inflated. Averaging the 1→2 and 2→3 medians suggests a true one-way delay of about 35 ms and a
  captur clock about 125 ms behind the other two. The civic↔passat links (30–40 ms) are consistent
  with that delay. Latencies on captur links are therefore offsets, not delays.
- **DKF captur → passat.** Only 57 % of the messages were applied, with an apply age of up to
  1.25 s at p95. The larger JSON messages of the DKF variant suffer clearly more than the compact
  SCI binary.

## 7. Results (own SI estimate)

Source: the V2X evaluation. "node" is the real-link run; "twin" is the offline twin with a
zero-delay link. Each cell gives pos RMSE [m] / median [m] / mean NEES.

| car | DKF: node | DKF: twin | SCI: node | SCI: twin | SCI + fold: node | SCI + fold: twin |
|---|---|---|---|---|---|---|
| civic | 0.49 / 0.13 / 2.7 | 0.50 / 0.13 / 2.8 | 0.21 / 0.10 / 0.44 | 0.22 / 0.10 / 0.49 | 0.19 / 0.10 / 0.33 | 0.19 / 0.10 / 0.34 |
| captur | 2.18 / 1.05 / **33.7** | 2.24 / 0.85 / 1.65 | 2.10 / 0.42 / 11.3 | 2.12 / 0.48 / 11.4 | 2.02 / 0.30 / 13.1 | 2.04 / 0.32 / 13.0 |
| passat | 0.62 / 0.14 / 4.5 | 0.59 / 0.20 / 4.4 | 0.32 / 0.25 / 0.95 | 0.42 / 0.33 / 1.66 | 0.21 / 0.07 / 0.44 | 0.25 / 0.08 / 0.63 |

How to read the results:
- The real link reproduces the offline twins closely. The exception is the DKF captur NEES, which
  rises from 1.65 to 33.7 (46 % inside the 95 % bound): late DKF consensus messages make its
  covariance overconfident.
- The captur scores are against the reference chained from the CASP detections. See the
  companion reference-trajectory report for its limits.
- In the SCI runs the brick (DI) estimates of the neighbours diverge to hundreds of metres. This
  happens in both node and twin, so it is not a link effect. It is an open point to check.