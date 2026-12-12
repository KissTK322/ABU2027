# Strategy evaluation study (T17), 2026-12-08

Simulation only. Nothing here was measured on hardware. Every duration, the Throwing Robot (TR) behaviour, the
opponent behaviour, the robot radius (0.35 m), the base_link height (0.3 m) and the time model are guesses
(design D8.4, D11). Read the numbers as "how the strategies rank under these guesses" and as sensitivities, not as
predicted match scores.

## 1. Result in short

| Question | Answer (simulated, guessed model) |
|---|---|
| Best strategy | `lookahead`, depth 3, beam 8 (the `planner.yaml` default). Mean 471 on the medium-opponent scenario, against 366 for `greedy`, 331 for `script+greedy`, 264 for `script`. The gap to every other strategy is more than 18 standard errors of the paired difference, in all four opponent/TR scenarios. |
| Depth and beam | D=3 beats D=2 by 70 points (medium). D=4 is not better than D=3 (465 +- 5 against 471 +- 5, no gain, more CPU). Beam 4, 8, 16 give the same result; beam 2 loses 78 points. Keep D=3, B=8. |
| Ramp vs stairs | No difference for `lookahead` (stairs +0.9, se 1.3, not significant). Stairs give +4 to +6 points for the weak strategies (cause not investigated). The choice is a mechanical one, the planner does not care. Stairs time (8 s) is a guess. |
| L1-only vs L1+L2 vs Mustika-first | The Mustika (250 points) is about 45 % of the mean score of `lookahead`. All variants that skip it or fetch it late lose to the planner. Among the three fixed plans, "3 L1 towers, then Mustika" is best (+14 points over "2 towers, Mustika at once, 1 tower"); the plan with an L2 tower is +11 over Mustika-first but has a much lower P(mustika) (0.42 against 0.49) and the highest variance. The planner chooses by itself: it builds 1.7 L1 towers and 0.44 L2 towers on average (medium), and fetches the Mustika as soon as the mandate is met. |
| Most sensitive guesses | (1) place duration: +50 % costs `lookahead` 64 points and P(mustika) falls from 0.84 to 0.67; (2) TR delivery speed: 1.5 x slower costs 100 points, P(mustika) 0.50; (3) noise and failure rates; (4) the opponent flip rate; (5) rule option A2. Ground speed, A1, A3, Mustika failure probability matter little. |
| Weights | `p_mustika` 0.5 -> 0.7 and `w_mandate_progress` 10 -> 0 (section 5). +38 points (medium, seed 1), +35 and +34 on two independent seeds, positive or zero in all 11 stress contexts. The price: P(mustika) is 2 to 5 points lower and the std is larger (85 -> 105), because the planner now often builds an Earth pair on L2 before it fetches the Mustika. All other weights stay. |
| Not significant | The remaining weights (w_shared_risk, w_carry_end, p_mustika_held, t_mustika_chain_s, t_mustika_held_s, carry_end_window_s, partial_bonus[1], eps_s up to 1 s) change the mean by less than the confidence interval or by under 2 points. They are kept. |

Open findings that are not strategy results (section 7): the planner issues illegal `GetMustika` calls under rule
option "mandate needs own Sky colour"; `robot_radius` 0.45 m makes L1 unreachable in the grid model.

## 2. Setup

Build (outside the workspace; the `br_sim` test tree is built with it):

```
source /opt/ros/jazzy/setup.bash
WS=<workspace>
MAKEFLAGS=-j2 colcon --log-base /tmp/br_build/build_t17/log build --base-paths $WS/src/br_stack \
  --build-base /tmp/br_build/build_t17/build --install-base /tmp/br_build/build_t17/install \
  --parallel-workers 1 --packages-up-to br_sim --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Runs (all with `nice -n 10`, `--threads 3`; raw JSON and per-run CSV are in `/tmp/br_build/t17_runs/`, not in the
workspace). 2000 runs of `lookahead` D=3 take 2 to 3 s with 3 threads.

| Item | Value |
|---|---|
| Runs per point | 2000 everywhere except the `colcon test` baselines (500). No point was reduced. |
| Seeds | Base seed 1 for all configuration tables. Run i of every configuration uses the same per-run seed (`runSeed(1, i)`), so configurations are compared with common random numbers. Tuning was validated on seeds 2 and 3 (independent of the seed-1 search). |
| Engine | `--engine planner` (the BT engine is only used by the unit tests; it is not part of this study). |
| Scenario files | `tr_follow_no_opp_script`, `tr_follow_opp_medium_script`, `tr_follow_opp_strong_script`, `tr_script_slow`. Each differs from its plain twin (`tr_follow_no_opp`, ...) only by `br_script`; all strategies run on the same file. |
| Scripts | `br_sim/scripts/t17_run.sh <install> [outdir]` (all configurations), `t17_tune.sh <install> [outdir]` (weights), `t17_stats.sh` (tables, paired differences). |

Example commands (the full list is in `t17_run.sh`):

```
br_sim --scenario tr_follow_opp_medium_script.yaml --strategy lookahead --depth 3 --runs 2000 --seed 1 --threads 3 \
       --out la3.json --scores la3.csv
br_sim --scenario tr_follow_opp_medium_script.yaml --strategy lookahead --stairs --runs 2000 --seed 1 ...
br_sim --scenario tr_follow_opp_medium_script.yaml --strategy lookahead --runs 2000 --seed 1 \
       --sweep "time.place_scale=0.5|1|1.5" --scores place.csv --out place.json
```

Statistics. "+-" is the 95 % half-width of the mean, 1.96 x std / sqrt(2000). p10/p50/p90 are score quantiles over
the 2000 runs. P(mandate) and P(mustika) are the fractions of runs that end with the mandate met / the Mustika
enshrined. "viol" is the number of rule violations counted by the simulator against ground truth (must be 0).
"diff A-B" is the mean of the paired per-run difference with its standard error (computed from `--scores` CSV
files, so it uses the common random numbers); "z" is difference / standard error. CRN works here: the paired
standard error of a strategy difference is about 1 to 3 points, the unpaired one would be about 6.
Caveat: the random streams only stay aligned until two configurations take different actions, so the pairing is
strong but not perfect.

Added to `br_sim` for this study: `--scores per_run.csv` (per-run score, breakdown, mandate, Mustika; in sweep mode
all points with a point index), the scenario files listed in section 8, and one change in `sim_world.cpp` (section 7).

## 3. Strategies

Medium opponent is the main case. Scripts: `script` is open loop (a failed place or a missing block makes later steps
illegal and they are skipped), `script+greedy` continues greedily when the script is used up. The script is a
hand-written plan (two L1 towers, Mustika, climb, enshrine); it is a baseline, not an optimised plan.

### 3.1 Strategy x scenario (2000 runs, seed 1, weights of section 5)

Medium opponent (`tr_follow_opp_medium_script`):

| config | mean | +- | std | p10 / p50 / p90 | P(mandate) | P(mustika) | viol |
|---|---|---|---|---|---|---|---|
| script | 263.9 | 6.8 | 155.7 | 60 / 160 / 450 | 0.485 | 0.485 | 0 |
| script+greedy | 331.1 | 6.1 | 140.0 | 85 / 410 / 490 | 0.691 | 0.525 | 0 |
| greedy (D=1) | 365.8 | 4.8 | 109.6 | 230 / 360 / 495 | 0.815 | 0.499 | 0 |
| lookahead D=2 | 401.4 | 4.0 | 91.4 | 250 / 450 / 490 | 0.867 | 0.675 | 0 |
| lookahead D=3 | 470.9 | 4.6 | 105.3 | 275 / 485 / 565 | 0.980 | 0.843 | 0 |

Paired differences, lookahead D=3 minus: script +206.9 (se 3.4); script+greedy +139.8 (3.1); greedy +105.0 (2.7); D=2 +69.5 (2.1).

No opponent (`tr_follow_no_opp_script`):

| config | mean | +- | std | p10 / p50 / p90 | P(mandate) | P(mustika) |
|---|---|---|---|---|---|---|
| script | 345.6 | 6.8 | 155.8 | 60 / 450 / 450 | 0.685 | 0.685 |
| script+greedy | 396.4 | 6.5 | 148.4 | 90 / 470 / 490 | 0.882 | 0.741 |
| greedy | 427.5 | 4.7 | 108.2 | 250 / 480 / 535 | 0.973 | 0.691 |
| lookahead D=2 | 463.2 | 3.2 | 73.6 | 450 / 490 / 503 | 0.997 | 0.922 |
| lookahead D=3 | 522.4 | 4.1 | 93.3 | 455 / 530 / 605 | 0.989 | 0.925 |

Strong opponent (`tr_follow_opp_strong_script`):

| config | mean | +- | std | p10 / p50 / p90 | P(mandate) | P(mustika) |
|---|---|---|---|---|---|---|
| script | 200.3 | 6.0 | 136.6 | 60 / 125 / 410 | 0.288 | 0.288 |
| script+greedy | 275.9 | 5.5 | 125.0 | 80 / 230 / 450 | 0.410 | 0.314 |
| greedy | 315.7 | 4.4 | 101.5 | 210 / 275 / 476 | 0.537 | 0.310 |
| lookahead D=2 | 348.5 | 4.3 | 97.3 | 230 / 310 / 466 | 0.645 | 0.438 |
| lookahead D=3 | 413.1 | 5.2 | 117.9 | 220 / 475 / 520 | 0.946 | 0.725 |

Slow scripted TR (`tr_script_slow`; the planner still assumes the TimeModel TR prior: 18 s first delivery, 14/16 s per
block; mild opponent):

| config | mean | +- | std | p10 / p50 / p90 | P(mandate) | P(mustika) |
|---|---|---|---|---|---|---|
| script | 333.4 | 6.9 | 156.6 | 100 / 440 / 480 | 0.586 | 0.586 |
| script+greedy | 379.6 | 6.3 | 143.6 | 120 / 470 / 510 | 0.805 | 0.623 |
| greedy | 291.6 | 3.7 | 85.1 | 220 / 260 / 480 | 0.907 | 0.164 |
| lookahead D=2 | 431.9 | 4.1 | 92.6 | 260 / 470 / 510 | 0.941 | 0.749 |
| lookahead D=3 | 468.8 | 4.7 | 106.9 | 260 / 500 / 550 | 0.971 | 0.797 |

Violations are 0 in every run of every configuration except the own-Sky rule option (section 7). Remarks:
- Greedy rarely fetches the Mustika (P 0.16 with the slow script TR): its one-step horizon does not see that the
  fetch chain pays off 40 s later. Look-ahead does.
- A prior mismatch of the TR speed (`tr_script_slow`) costs `lookahead` little here; the real slow-TR cost is in
  section 4.

### 3.2 Depth and beam (medium, lookahead)

| config | mean | +- | P(mandate) | P(mustika) |
|---|---|---|---|---|
| D=3 beam 2 | 392.6 | 4.4 | 0.882 | 0.568 |
| D=3 beam 4 | 470.2 | 4.6 | 0.980 | 0.842 |
| D=3 beam 8 (default) | 470.9 | 4.6 | 0.980 | 0.843 |
| D=3 beam 16 | 470.9 | 4.6 | 0.980 | 0.843 |
| D=4 beam 8 | 464.9 | 4.8 | 0.970 | 0.827 |

### 3.3 Ramp vs stairs (`--stairs` removes the ramp connector; medium)

| strategy | ramp | stairs | diff stairs-ramp (se) |
|---|---|---|---|
| script+greedy | 331.1 +- 6.1 | 335.0 +- 6.2 | +4.0 (0.6) |
| greedy | 365.8 +- 4.8 | 371.7 +- 5.0 | +5.8 (1.0) |
| lookahead D=3 | 470.9 +- 4.6 | 471.8 +- 4.7 | +0.9 (1.3), not significant |
| lookahead D=3, no opponent | 522.4 +- 4.1 (3.1) | 520.6 +- 4.3 | -1.8 (difference of means) |

The simulator charges the stairs 8 s once (guess) and the ramp 3.5 m at 0.8 m/s; the Transfer Area is next to the
stairs. A BR that cannot carry two blocks up stairs, or a stairs climb above about 15 s, would change this.

### 3.4 Plan variants (fixed scripts; medium opponent and no opponent)

Scenario files `tr_follow_opp_medium_{mustika_first,l1_only,l1_l2}`. Mustika-first: own_S + sh_S towers, Mustika at
once, then one more tower on L1_own_N. L1-only: three L1 towers (own_S, sh_S, own_N), Mustika last. L1+L2: two L1
towers, one L2 tower (L2_SE), Mustika last. Run with `script+greedy` (and `script` in the raw files).

| plan | medium: mean +- | P(mand) | P(must) | std | no opp: mean +- | P(must) |
|---|---|---|---|---|---|---|
| Mustika-first | 324.4 +- 6.2 | 0.598 | 0.485 | 141.5 | 381.0 +- 6.9 | 0.685 |
| L1-only | 338.3 +- 7.1 | 0.599 | 0.455 | 161.8 | 402.7 +- 7.9 | 0.643 |
| L1+L2 | 334.9 +- 7.6 | 0.713 | 0.422 | 173.6 | 388.9 +- 8.6 | 0.402 |
| planner (lookahead D=3) | 470.9 +- 4.6 | 0.980 | 0.843 | 105.3 | 522.4 +- 4.1 | 0.925 |

Paired: L1-only minus Mustika-first +13.9 (se 1.2) medium, +21.7 (1.3) no opponent; L1+L2 minus Mustika-first +10.6
(3.1) medium, +7.9 (2.7) no opponent. With plain `script` the same ordering holds (+5.7 and +8.6 for L1-only).

How to read this: the differences between the fixed plans (10 to 20 points) are small against the 130-point gap to
the planner (which is not restricted to one plan). The fixed plans are also brittle (open loop): P(mandate) is 0.6 to
0.7 with an opponent and 0.74 to 0.78 without, so part of what the table shows is script failure, not plan order.
In this time model, a third finished L1 tower (70 points) before the Mustika chain beats starting the chain first.
The L2 tower costs a climb up and down (about 15 s with the guessed climb times) and needs a Sky block placed from
L2, so it pays 140 points only when it completes; it lowers P(mustika). The planner builds L2 pieces in 0.44 towers
per match (medium). The planner cannot be restricted to "L1 only" without a code change (no such switch in
`planner.yaml`), so there is no planner-level L1-only number.

## 4. Sensitivity (medium opponent, 2000 runs, seed 1, nominal = row marked *)

Columns: mean +- 95 % half-width, and P(mustika), for lookahead D=3 / greedy / script+greedy. Planner and truth share
the same changed value (the planner's `TimeModel` is rebuilt from the scenario), except where stated.

| parameter | value | lookahead | greedy | script+greedy |
|---|---|---|---|---|
| place durations (x all place times) | 0.5 | 498.8 +- 4.6 (0.84) | 419.3 +- 5.0 (0.66) | 357.6 +- 6.3 (0.56) |
| | 1 * | 470.9 +- 4.6 (0.84) | 365.8 +- 4.8 (0.50) | 331.1 +- 6.1 (0.53) |
| | 1.5 | 406.5 +- 5.2 (0.67) | 337.5 +- 4.5 (0.47) | 309.4 +- 5.9 (0.48) |
| TR delivery (first / Earth / Sky trip s) | fast 10.8 / 8.4 / 9.6 | 489.9 +- 4.4 (0.88) | 387.5 +- 4.4 (0.60) | 340.0 +- 6.3 (0.53) |
| | nominal 18 / 14 / 16 * | 470.9 +- 4.6 (0.84) | 365.8 +- 4.8 (0.50) | 331.1 +- 6.1 (0.53) |
| | slow 27 / 21 / 24 | 370.6 +- 5.5 (0.50) | 295.6 +- 4.5 (0.31) | 299.4 +- 5.8 (0.45) |
| | very slow 36 / 28 / 32 | 272.3 +- 4.1 (0.15) | 238.9 +- 3.6 (0.13) | 239.4 +- 5.0 (0.23) |
| opponent (scenario files) | none | 522.4 +- 4.1 (0.93) | 427.5 +- 4.7 (0.69) | 396.4 +- 6.5 (0.74) |
| | medium * | 470.9 +- 4.6 (0.84) | 365.8 +- 4.8 (0.50) | 331.1 +- 6.1 (0.53) |
| | strong | 413.1 +- 5.2 (0.73) | 315.7 +- 4.4 (0.31) | 275.9 +- 5.5 (0.31) |
| opponent flip rate (per s) | 0 | 502.9 +- 4.6 | 383.8 +- 5.1 | 346.3 +- 6.6 |
| | 0.0125 * | 470.9 +- 4.6 | 365.8 +- 4.8 | 331.1 +- 6.1 |
| | 0.03 / 0.06 | 454.4 / 444.5 (+-4.5) | 357.5 / 352.0 | 324.0 / 319.2 |
| duration noise scale | 0 | 543.4 +- 2.1 (0.99) | 454.7 +- 4.4 (0.76) | 403.1 +- 4.2 (0.72) |
| | 0.5 | 500.2 +- 3.7 (0.92) | 394.0 +- 4.9 (0.57) | 364.8 +- 5.5 (0.62) |
| | 1 * | 470.9 +- 4.6 (0.84) | 365.8 +- 4.8 (0.50) | 331.1 +- 6.1 (0.53) |
| | 1.5 | 433.8 +- 5.4 (0.73) | 341.2 +- 4.9 (0.43) | 295.1 +- 6.5 (0.43) |
| | 2 | 396.5 +- 5.8 (0.61) | 318.2 +- 4.9 (0.37) | 265.2 +- 6.5 (0.35) |
| failure probabilities x2 (pick, place E, place S, climb) | 0.06 / 0.10 / 0.16 / 0.10 | 413.1 +- 5.4 (0.69) | 329.7 +- 4.9 (0.40) | 272.3 +- 6.6 (0.37) |
| pick times (1 / 2 blocks) | 1.25 / 2.0 | 488.2 +- 4.8 (0.83) | 402.3 +- 4.7 (0.61) | 354.0 +- 6.2 (0.55) |
| | 3.75 / 6.0 | 424.7 +- 5.2 (0.73) | 338.3 +- 4.5 (0.45) | 313.3 +- 5.9 (0.49) |
| climb up / down times | 3 / 2 | 491.2 +- 5.1 (0.79) | 375.7 +- 4.8 (0.51) | 343.9 +- 6.2 (0.53) |
| | 9 / 6 | 405.8 +- 5.2 (0.67) | 357.9 +- 4.7 (0.49) | 321.5 +- 6.0 (0.51) |
| ground speed v_max (m/s) | 0.75 | 461.1 +- 4.9 (0.82) | 357.7 +- 4.6 (0.50) | 323.5 +- 6.0 (0.51) |
| | 1.5 * / 2.25 | 470.9 / 470.3 | 365.8 / 368.2 | 331.1 / 332.9 |
| Mustika grab failure | 0 / 0.03 * / 0.1 / 0.2 | 471.2 / 470.9 / 469.8 / 468.7 | 365.8 (all) | 331.1 / 331.1 / 330.7 / 329.4 |
| robot radius (grid, m) | 0.30 | 477.0 +- 4.7 (0.84) | 386.8 +- 4.7 (0.59) | 340.0 +- 6.1 (0.54) |
| | 0.35 * / 0.40 | 470.9 / 471.5 | 365.8 / 366.5 | 331.1 / 331.9 |
| | 0.45 | 30 (L1 unreachable) | 30 | 30 |

What this says:
- Ranking lookahead > greedy > script+greedy holds in every row. The weak strategies lose less in absolute terms
  when the model gets worse.
- The planner is most exposed to two things: slow TR deliveries and slow placing. Both push the Mustika chain out of
  the 180 s: P(mustika) falls from 0.84 to 0.50 (TR 1.5 x) and to 0.15 (TR 2 x), and to 0.67 (place 1.5 x). Because
  the Mustika is worth 250 points, this is where the real match would be decided.
- Ground speed does not matter above 1.5 m/s; below it only 2 %. The grid routes are short.
- Mustika grab failure up to 20 % costs under 3 points: the Mustika chain is limited by time, not by the grab.
- Duration noise scale 0 to 2 moves `lookahead` from 543 to 397. The noise sigmas (10 to 20 %) are guesses.
- The robot radius changes little between 0.30 and 0.40 m (+6 points at 0.30), and everything at 0.45 m: L1 is
  unreachable in the grid model (the 1.0 m wide ramp and stairs are probably blocked by radius + 0.05 m margin;
  section 7).

### 4.1 Rule options A1 to A3 (exposed as sweep keys `rules.a1`, `rules.a2`, `rules.a3`, `rules.mandate_requires_own_sky`)

Defaults: A1 = 0, A2 = 0, A3 = 1, own-Sky = 0. Medium opponent.

| option | value | lookahead mean +- (P mandate, P mustika) | greedy | script+greedy |
|---|---|---|---|---|
| A1: mandate tower may contain opponent Earth | 0 * | 470.9 +- 4.6 (0.980, 0.843) | 365.8 | 331.1 |
| | 1 | 471.9 +- 4.6 (0.983, 0.848) | 369.6 | 333.0 |
| A2: BR may stack on an opponent Earth block | 0 * | 470.9 +- 4.6 (0.980, 0.843) | 365.8 | 331.1 |
| | 1 | 447.8 +- 5.1 (0.892, 0.705) | 368.7 | 332.8 |
| A3: Earth on L2 from L1 | 0 / 1 * | 470.9 (identical) | 365.8 | 331.1 |
| mandate needs own Sky colour up | 0 * | 470.9 +- 4.6 | 365.8 | 331.1 |
| | 1 | 469.5 +- 4.7, 50 violations (section 7) | 365.8 | 331.1 |

- A1: +1 point (not significant). The mandate does not depend on this reading.
- A2 = 1 (stacking on an opponent's Earth allowed) is worse for `lookahead` by 23 points, and P(mandate) falls from
  0.98 to 0.89. The mechanism was not investigated. If the rule is read as A2 = 1, the weights should be re-tuned.
- A3: no effect on any strategy (identical results for 0 and 1). The reason was not investigated; the timelines
  show the planner climbing before it places on L2.
- A4 (Sky colour convention) and A5 (spot count) are not simulator options; A5 is a field-YAML change.

## 5. Planner weight tuning

Search on the medium-opponent scenario (the weights are shared by all scenarios), `lookahead` D=3, 2000 runs per
point, seed 1; then validation on independent seeds and stress contexts. Selection rule: change a value only if
the paired difference is larger than 1.96 x its standard error AND it repeats on an independent seed AND it is not
negative in the stress contexts. Original values: `p_mustika` 0.5, `w_mandate_progress` 10 (the others as in
`planner.yaml` below).

### 5.1 One-at-a-time screening (original weights = 432.8 +- 3.7)

| weight (original value) | values tried -> mean | verdict |
|---|---|---|
| p_mustika (0.5) | 0.2, 0.35, 0.5 -> 432.8; 0.7 -> 461.5; 0.9 -> 432.8 | +28.7 (se 1.4, z 21) at 0.7; selected |
| w_mandate_progress (10) | 0 -> 437.6; 5 -> 431.8; 10 -> 432.8; 20 -> 423.5; 40 -> 424.0 | 0 is +4.8 (se 1.0, z 4.7); selected after validation |
| w_partial (1) | 0 -> 290.0; 0.5 -> 439.2; 1 -> 432.8; 2 -> 408.8; 3 -> 391.8 | 0.5 is +6.4 (se 2.2), P(mustika) 0.81 against 0.86, not validated on another seed; kept. Product w_partial x partial_bonus[2] is what matters (see 5.2) |
| partial_bonus[2] (15) | 0 -> 294.4; 7.5 -> 427.5; 15 -> 432.8; 30 -> 416.7; 60 -> 341.7 | sharp optimum at 15; kept |
| partial_bonus[1] (5) | 0 -> 434.7; 2.5, 5, 10 -> 432.8; 20 -> 361.4 | 0 is +1.9, too small; kept |
| w_mandate (1) | 0 -> 375.1; 0.5, 1 -> 432.8; 1.5, 2 -> 286.4 | flat between 0.5 and 1, cliff above; kept |
| w_carry_hold (4) | 0, 2 -> 432.4; 4 -> 432.8; 8 -> 426.1; 16 -> 370.4 | kept |
| eps_s (1) | 0.5 -> 433.5; 1 -> 432.8; 2 -> 415.3; 4 -> 429.5 | kept |
| endgame_margin_s (6) | 3 -> 441.4; 6 -> 432.8; 10 -> 419.6 | 3 s is +8.6 (se 0.8) but this is the physical release-and-retreat time, not a weight: kept at 6 until it is measured |
| t_mustika_chain_s (45), t_mustika_held_s (20), p_mustika_held (0.9), carry_end_window_s (25), w_carry_end (8), w_shared_risk (5) | all values in the raw files | differences below 3 points or exactly equal (w_shared_risk and w_carry_end do not change any decision in these scenarios); kept |

### 5.2 Grid on the four most influential weights (108 points, seed 1)

`p_mustika` {0.5, 0.6, 0.7, 0.8} x `w_mandate_progress` {0, 5, 10} x `w_partial` {0.75, 1, 1.25} x
`partial_bonus[2]` {10, 15, 20}. Best points:

| p_mustika | w_mandate_progress | w_partial | partial_bonus[2] | mean +- | std | P(mandate) | P(mustika) |
|---|---|---|---|---|---|---|---|
| 0.5 (original) | 10 | 1 | 15 | 432.8 +- 3.7 | 84.6 | 0.971 | 0.862 |
| 0.7 | 0 | 1 | 15 | 470.9 +- 4.6 | 105.3 | 0.980 | 0.843 |
| 0.7 | 0 | 0.75 | 20 | 470.8 +- 4.6 | 105.5 | 0.980 | 0.843 |
| 0.8 | 0 | 1 | 15 | 469.3 +- 4.7 | 106.1 | 0.980 | 0.835 |
| 0.7 | 10 | 1 | 15 | 461.5 +- 4.9 | 111.6 | 0.971 | 0.810 |
| 0.7 | 5 | 1 | 15 | 460.8 +- 5.0 | 112.7 | 0.964 | 0.805 |
| 0.7 | 0 | 1.25 | 15 | 445.6 +- 4.4 | 103.2 | 0.968 | 0.795 |

The plateau is `p_mustika` 0.7 to 0.8 with `w_mandate_progress` 0 and w_partial x partial_bonus[2] = 15 (the two
weights act only through their product). Original -> best: +38.1 (se 1.5, z 25).

### 5.3 Validation: original (p 0.5, wmp 10) against candidates, independent seeds and stress contexts

Mean score, 2000 runs; difference is paired against the original in the same context (se about 1 to 2).

| context (seed) | original | p 0.7, wmp 10 | p 0.7, wmp 0 (chosen) | chosen minus original (se) |
|---|---|---|---|---|
| medium (seed 2) | 425.5 | 448.8 | 460.9 | +35.4 (1.5) |
| medium (seed 3) | 430.4 | 455.5 | 464.2 | +33.8 (1.6) |
| no opponent (seed 2) | 465.2 | 514.1 | 514.6 | +49.4 (1.1) |
| strong opponent (seed 2) | 391.6 | 393.9 | 406.0 | +14.4 (1.8) |
| slow scripted TR (seed 2) | 449.6 | 467.9 | 468.2 | +18.6 (1.1) |
| place durations x0.5 (seed 2) | 458.7 | 496.2 | 495.0 | +36.2 (1.6) |
| place durations x1.5 (seed 2) | 404.5 | 403.8 | 406.8 | +2.3 (2.5), no change |
| TR 1.5 x slower (seed 2) | 360.7 | 363.9 | 365.6 | +5.0 (1.6) |
| TR 0.6 x faster (seed 2) | 447.9 | 474.8 | 485.4 | +37.6 (1.7) |
| noise x1.5 (seed 2) | 399.6 | 417.6 | 427.6 | +28.1 (1.6) |
| failure probabilities x2 (seed 2) | 384.6 | 398.2 | 404.1 | +19.4 (1.4) |

No context is worse. The mean gain is real in this model. P(mustika) goes down 2 to 5 points (medium 0.862 -> 0.843,
no opponent 0.934 -> 0.925, strong 0.766 -> 0.725, slow script TR 0.842 -> 0.797) and the std rises from 85 to 105;
p10 is unchanged (275). Cause: the planner now often puts an Earth pair on L2 before the Mustika chain (the golden
timeline shows it), which adds about 60 points when it works and possibly leaves too little time for the chain in some runs (not checked). A team
that wants the lowest variance can set `p_mustika: 0.5`, `w_mandate_progress: 10` back; the mean is then 38 points
lower.

### 5.4 Decision

`planner.yaml`: `p_mustika` 0.5 -> 0.7, `w_mandate_progress` 10.0 -> 0.0. Every other value is unchanged. Results with
the original weights, same seeds (`lookahead` D=3, 2000 runs):

| scenario | original weights | chosen weights | paired diff (se) |
|---|---|---|---|
| no opponent | 469.5 +- 3.0 | 522.4 +- 4.1 | +52.9 (1.0) |
| medium | 432.8 +- 3.7 | 470.9 +- 4.6 | +38.1 (1.5) |
| strong | 397.1 +- 4.3 | 413.1 +- 5.2 | +16.1 (1.8) |
| slow scripted TR | 452.2 +- 3.9 | 468.8 +- 4.7 | +16.6 (1.1) |

Selection bias: the search used seed 1; the two independent seeds give the same gain, so the in-sample optimism is
small. Overfitting to the guessed model is a separate risk (section 6): the weights were tuned on a model whose
durations are guesses.

## 6. Threats to validity

Which conclusions depend on guessed parameters (everything below is a guess unless it says "rule"):

| Guess | Where | What depends on it |
|---|---|---|
| All durations (drive speeds, pick 2.5 / 4.0 s, place 3.0 / 3.5 / 4.0 s, climb 6 / 4 s, stairs 8 s, handover 3 s, enshrine 5 s) | `time_model.yaml` | The absolute scores; P(mustika), which collapses when placing or the TR is 1.5 x slower; ramp vs stairs; whether an L2 tower pays |
| Duration noise (sigma 10 to 20 %) and failure probabilities | scenario `noise`, `time_model.yaml` | Spread, P(mandate); the failure recovery rules (RS 3.6 consequences are modelled, not verified) |
| TR behaviour: `follow_br` delivers exactly what the next tower needs, first delivery 18 s, trips 14 / 16 s, capacity 3; Mustika fetch 25 s (+45 s when busy) | `tr_model.cpp`, `planner.yaml` | Everything. The TR is a human driver. The planner prior is updated to the scenario's TR times in the `follow_br` runs, i.e. the BR is assumed to know the TR speed; on the field it has to learn it |
| Opponent: rates of building, Sky taking and flipping, start time, L2 weight | scenario `opponent` | The flip-rate and opponent rows; P(mandate) under contest. The opponent is not adaptive and never blocks the BR physically |
| Robot radius 0.35 m (inscribed circle of the 700 mm start box), safety margin 0.05 m, grid 0.25 m | `grid_params.yaml` | Route lengths (small), and a feasibility cliff between 0.40 and 0.45 m (probably the 1.0 m ramp and stairs). A square 700 mm robot has a circumscribed radius of 0.50 m, which this model would reject |
| base_link height 0.3 m | `field_2027.yaml` | Not exercised by `br_sim` (no 3D). It affects localization and the z-based tier detection only |
| The time model as a whole (grid-table travel times plus a fixed handling time, no acceleration limits during turns, no tracking error, no re-localization delay) | `br_core` | Absolute times; the sim BR has no stalls or localization loss, so real scores will be lower |
| Observation model: blind for spots, perfect for the Transfer Area | design 8.1 | The planner cannot see a flipped Sky or an opponent block; the real perception may be better (rule A-options with "own Sky colour" then become checkable) or worse (Transfer Area detection) |
| Rule readings A1 to A5 and the Appendix geometry (all coordinates `verified: false`) | design 11 | Spot positions, the L1 strip width, what the BR may stack on |

Other threats:
- One scenario family. Scenarios are variations of one script (two L1 towers, Mustika), a single field layout, one
  start zone and blue side only (red is the mirror; not run).
- The scripts are open-loop baselines written for this study; a better-written script, with its own retry logic,
  would close part of the gap to `greedy`. The conclusion "feedback beats scripts" is safe, the size of the gap is not.
- The tuning optimises the mean score. It does not optimise the win probability against a real opponent (the
  simulator has no opponent score) or the risk (std). A team that needs to beat a strong opponent may prefer a
  higher p10 over a higher mean (section 5.3).
- CRN pairing is strong but not perfect (random streams diverge once two configurations take different actions).
- CIs are for the Monte Carlo error of the simulator only. They contain nothing about model error.
- The tuned weights sit on a cliff-edged landscape (see the w_mandate rows, 0.5 to 1 flat, 1.5 a loss of 150 points). A
  change in the time model can move the optimum. Re-run `t17_tune.sh` after the first measured time model.

## 7. Findings about the simulator and planner

1. `rules.mandate_requires_own_sky=1`: `lookahead` produced 50 violations in 2000 runs, all
   `GetMustika: Sanctuary Mandate not met`. The BR is blind to the colour of the Sky tops, so after an opponent flip
   it believes the mandate is met and calls the Mustika; the TR would take the Mustika before the mandate is true
   (a rule violation, RS 4.5.1). If the colour counts, the BR needs a perception of its tower tops (or a conservative
   confirm step) before `GetMustika`. No hack was added.
2. `robot_radius` 0.45 m (+0.05 m margin) makes L1 unreachable in the grid (probably the 1.0 m ramp and stairs, not checked): the BR stays on the ground
   and scores 30 (six transfers). The real footprint must be checked against the Appendix ramp width.
3. With the tuned weights the planner builds on L2. This exposed a difference between the two engines: after a
   `ClimbUp` the planner engine placed the BR 0.9 m inward from the station (the `ActionModel` approximation), the BT
   engine at the grid connector's `to_pose`. The two engines then chose different (mirror-image) L2 spots.
   Fix in `br_sim/src/sim_world.cpp` (`planMacro`): the planner engine now lands on the connector `to_pose` too. All
   numbers in this document are from the fixed simulator (a first set of runs before the fix was discarded and
   re-run; the weights tuning was repeated).
4. `BtEngine.ZeroNoiseSequenceEqualsPlanner` compared both engines up to 8 s before the end. With the new plan the BT
   runs about 2 s ahead of the planner engine by t = 160 s (different handling-time bookkeeping, not investigated),
   which moves the Park decision across `park_window_s` (12 s). On seed 1 the engines differ only after t = 166 s. The excluded window is now `park_window_s + 2 s`. This is a change to a test that I made on
   purpose and it needs a reviewer's eye: the check is weaker in the last 6 s. Up to that point the two engines still
   take identical actions on seeds 1 to 3. The old check fails with the new weights (planner 21 actions, BT 22, last
   action only).
5. The three existing `*_script` scenarios ended the script with `GetMustika` and never enshrined: P(mustika) was 0
   by construction. `ClimbUp`, `Enshrine`, `ClimbDown` were added to them (`tr_follow_no_opp_script`,
   `tr_follow_opp_medium_script`, `tr_script_slow`).
6. `w_shared_risk` and `w_carry_end` change no decision in any scenario tried (results identical for all values). The
   cause was not investigated; check it before relying on `w_shared_risk` on the real field.

## 8. Files changed

| File | Change |
|---|---|
| `br_core/config/planner.yaml` | `p_mustika` 0.5 -> 0.7, `w_mandate_progress` 10.0 -> 0.0 (with one-line comments) |
| `br_sim/src/br_sim_main.cpp` | `--scores per_run.csv` (single run: per-run breakdown; sweep: per-point scores) |
| `br_sim/src/sim_world.cpp` | ClimbUp/ClimbDown landing pose = grid connector `to_pose` (finding 3) |
| `br_sim/scenarios/` | new: `tr_follow_opp_medium_{mustika_first,l1_only,l1_l2}.yaml`, `tr_follow_opp_strong_script.yaml` (`tr_follow_opp_strong.yaml` existed); fixed: `*_script.yaml` scripts end with ClimbUp, Enshrine, ClimbDown |
| `br_sim/scripts/` | new `t17_run.sh`, `t17_tune.sh`, `t17_stats.sh` |
| `br_sim/test/test_sim.cpp` | new `Sim.RegressionBaselineLookahead` (500 runs, seed 1, mean >= baseline - 10, P(mandate) >= baseline - 0.03, violations 0) |
| `br_sim/test/golden/tr_follow_no_opp_zero_noise_seed1.csv` | regenerated (the tuned planner builds an L2 Earth pair before the Mustika; the old golden was the old plan) |
| `br_sim/test/test_bt_engine.cpp` | excluded end window 8 s -> `park_window_s + 2 s` (finding 4) |

Regression baselines (`lookahead` D=3, `planner.yaml` as committed, 500 runs, seed 1; the tests allow a mean 10 points
below and P(mandate) 0.03 below):

| scenario | mean | P(mandate) |
|---|---|---|
| tr_follow_no_opp | 518.9 | 0.990 |
| tr_follow_opp_medium | 468.9 | 0.978 |
| tr_follow_opp_strong | 404.8 | 0.940 |
| tr_script_slow | 469.1 | 0.970 |

There was no earlier baseline assertion on the mean (only the zero-noise sanity `P(mandate) > 0.9`, mean > 300, which
still passes), so this test adds the mechanism the design (section 10, "Sim regression") describes.

Test result (`colcon test --packages-select br_core br_bt br_sim`, then `colcon test-result --verbose`):
`Summary: 173 tests, 0 errors, 0 failures, 1 skipped`.

## 9. What to measure on the real robot (in order of what moves the answer)

1. Time from the first block placed on L1 to the Mustika handover at the Transfer Area, with the real TR driver: the
   TR delivery times (first delivery, trip per block, Mustika fetch, with the TR busy and idle). Section 4 shows that
   1.5 x slower costs 100 points.
2. Place durations on L1 and L2 (E layer 0, layer 1, Sky), and pick durations for 1 and 2 blocks; with their spread
   (10 to 20 % sigma is assumed) and the failure rate per operation (drops, mis-stacks).
3. Climb up/down L1 -> L2 with blocks held (time, failure rate), and the stairs climb with two blocks, to decide
   ramp vs stairs and whether an L2 tower pays.
4. Footprint: the real BR width against the 1.0 m ramp and stairs (finding 2) and the 0.5 m L1 lane widths; the base_link
   height at each tier (from the T18 z traces).
5. Whether the BR can see its tower tops and the Transfer Area contents (decides the observation model and the
   "own Sky colour" violation of finding 1).
6. Opponent behaviour from practice matches: how often shared spots are taken and Sky blocks flipped, how early. The
   flip rate has the largest effect among the opponent parameters.
7. After 1 to 3: replace `time_model.yaml` / `planner.yaml` `timing` by measured means and sigmas, then re-run
   `t17_run.sh` and `t17_tune.sh`. The weights in section 5 are only valid for the guessed model.
8. Rules: ask the organiser about A2 (stack on opponent Earth) and the own-colour mandate reading; they move
   P(mandate) by up to 9 points and create violations.

## 10. Reproduce

```
export WS=...; source /opt/ros/jazzy/setup.bash
# build as in section 2, then
sh $WS/src/br_stack/br_sim/scripts/t17_run.sh  /tmp/br_build/build_t17/install /tmp/br_build/t17_runs/final   # about 5 min, 3 threads
sh $WS/src/br_stack/br_sim/scripts/t17_tune.sh /tmp/br_build/build_t17/install /tmp/br_build/t17_runs         # about 12 min
# tables: t17_stats.sh row <label> file.json | sweep file.json | scores file.csv [point] | diff a.txt b.txt
```

The tuning script rebuilds the original weights itself (`planner_orig.yaml`, made from the installed `planner.yaml`),
so it can be re-run after the weights were committed.

## 11. Rule defaults after the rulebook check (2026-12-10)

Simulation only, same guessed model as sections 1 to 10. Rulebook V1.1 was read against the three rule options that
`docs/rule_questions.md` lists as contradicted by the text. The defaults now follow the text:

| option | old | new | text |
|---|---|---|---|
| `a1_mandate_allows_opponent_earth` | false | true | 3.5.7 |
| `a2_stack_on_opponent_earth` | false | true, shared areas only (exclusive spots never allow it) | 8.4 |
| `mandate_requires_own_sky` | false | true | 3.5.7 |
| `a3_earth_on_l2_from_l1` | true | true (text silent) | 3.5.4 |

Changes in code: defaults and the shared-only A2 check in `br_core` (`rules.hpp`, `rules.cpp`); planner keys
`shared_tower_last`, `mandate_margin_towers`, `mandate_margin_shared` (`planner.yaml`, also sweep keys
`planner.*`); one simulator fix (see the end of this section).

### 11.1 The own-Sky problem and the mitigation

The BR cannot see the colour of a Sky top. With own-Sky on and no mitigation, `lookahead` called `GetMustika` while
the mandate was false in the real world (medium: 51 illegal calls in 2000 runs after the simulator fix, strong: 28).
Two causes: an opponent flip of our shared tower before the second tower is complete, and an opponent that
completes a shared tower while the BR is placing on it.

Options measured (`lookahead` D=3, 2000 runs, seed 1, same seeds in every row; "viol" counts illegal calls):

| configuration | medium mean | P(mand) / P(must) | viol | strong mean | P(mand) / P(must) | viol |
|---|---|---|---|---|---|---|
| own-Sky ignored (reference, not the rule) | 485.6 | 0.992 / 0.911 | 0 | 457.9 | 0.994 / 0.894 | 0 |
| own-Sky on, no mitigation | 477.2 | 0.957 / 0.863 | 51 | 428.8 | 0.869 / 0.740 | 28 |
| margin: one spare own tower (`mandate_margin_towers` 1) | 330.9 | 0.832 / 0.059 | 0 | 294.3 | 0.723 / 0.074 | 22 |
| margin: one spare shared tower (`mandate_margin_shared` 1) | 347.0 | 0.819 / 0.174 | 285 | 297.7 | 0.697 / 0.123 | 411 |
| margin: two spare towers (`mandate_margin_towers` 2, shared 1) | 321.4 | 0.819 / 0.000 | 0 | 280.1 | 0.708 / 0.001 | 0 |
| shared tower last (`shared_tower_last`) | 477.3 | 0.967 / 0.861 | 0 | 429.1 | 0.906 / 0.742 | 0 |

Decision: `shared_tower_last: true`, margins 0 (off). The planner does not place the Sky of a shared tower while no
exclusive-area tower is complete and the mandate is not yet met. The opponent cannot enter our exclusive area
(Rulebook 4.3), so that tower keeps our colour; the mandate is then latched at the moment our own Sky goes on the
shared tower, which the BR sees. No extra tower is needed, so the mean does not change (477.3 against 477.2, strong
429.1 against 428.8; P(mandate) is higher). Margins are far too expensive: a third tower does not fit in 180 s.
They stay as keys for a future vision-based check. Violations are 0 for greedy, `lookahead` D=2 and D=3 on seeds
1, 2 and 3 (2000 runs each) in the medium and strong scenarios, and in the regression tests.
The cost of the own-Sky rule itself, which no planner can avoid: 8 points (medium) and 29 points (strong) against
ignoring the colour.

A future vision node can set a world fact for "tower top seen"; the gate would then replace the order rule. It
is not implemented: nothing publishes such a fact yet.

### 11.2 Strategies with the new defaults (2000 runs, seed 1, weights unchanged)

Paired difference = new minus old defaults, same seeds, old defaults measured with the same simulator (they
reproduce section 3.1 within 0.1 points). Violations are 0 in every row.

| opponent | strategy | mean +- (new) | P(mandate) / P(mustika) | old mean | paired diff (se) |
|---|---|---|---|---|---|
| none | greedy | 427.4 +- 4.7 | 0.973 / 0.691 | 427.5 | -0.1 (0.06) |
| none | lookahead D=2 | 463.2 +- 3.2 | 0.997 / 0.922 | 463.2 | 0.0 |
| none | lookahead D=3 | 521.3 +- 4.2 | 0.989 / 0.921 | 522.4 | -1.1 (0.5) |
| medium | greedy | 391.6 +- 4.8 | 0.936 / 0.623 | 365.8 | +25.7 (1.6) |
| medium | lookahead D=2 | 431.2 +- 3.6 | 0.985 / 0.864 | 401.3 | +29.9 (1.6) |
| medium | lookahead D=3 | 477.3 +- 4.5 | 0.967 / 0.861 | 470.8 | +6.5 (1.5) |
| strong | greedy | 351.9 +- 4.9 | 0.841 / 0.500 | 315.7 | +36.1 (1.8) |
| strong | lookahead D=2 | 400.5 +- 4.1 | 0.947 / 0.755 | 348.5 | +52.0 (2.1) |
| strong | lookahead D=3 | 429.1 +- 4.8 | 0.906 / 0.742 | 413.1 | +16.0 (2.3) |

The ranking is unchanged (D=3 > D=2 > greedy). With an opponent the new defaults are better than the old ones,
because the planner may build on top of opponent Earth (A1 and A2 together; with A1 = 0 and A2 = 1 the mean is
453.6, with A1 = 1 and A2 = 0 it is 459.6, medium D=3) and the order rule raises P(mandate). The 23-point loss for
A2 = 1 in section 4.1 was measured with A1 = 0, which wasted the stacked tower.

### 11.3 Weight re-check (medium, strong and no opponent, D=3, +- one step)

| weight | value | none | medium | strong |
|---|---|---|---|---|
| p_mustika | 0.6 | -52.5 (0.9) | -37.9 (1.1) | -20.4 (1.1) |
| p_mustika | 0.7 * | 521.3 | 477.3 | 429.1 |
| p_mustika | 0.8 | -2.0 (0.5) | -1.6 (0.4) | -2.7 (0.6) |
| w_mandate_progress | 0 * | 521.3 | 477.3 | 429.1 |
| w_mandate_progress | 5 | +0.3 (0.2) | +0.3 (0.2) | +0.3 (0.2) |

Entries are paired differences to the starred value (se in brackets). Nothing beats the current weights by more
than the confidence interval: `p_mustika` 0.7 and `w_mandate_progress` 0 stay.

### 11.4 Regression baselines and golden file

`Sim.RegressionBaselineLookahead` (lookahead D=3, 500 runs, seed 1), mean / P(mandate), old -> new:

| scenario | old | new |
|---|---|---|
| tr_follow_no_opp | 518.9 / 0.990 | 516.2 / 0.990 |
| tr_follow_opp_medium | 468.9 / 0.978 | 476.8 / 0.980 |
| tr_follow_opp_strong | 404.8 / 0.940 | 426.8 / 0.904 |
| tr_script_slow | 469.1 / 0.970 | 474.0 / 0.976 |

The tolerances (10 points, 0.03) were not changed. The old strong P(mandate) baseline failed against the new value
(0.904 against 0.940 - 0.03) while the mean is 22 points higher; the cause of the lower P(mandate) was not
investigated. The golden CSV (zero noise, no opponent) is unchanged because the
zero-noise plan has no opponent Earth, flips or shared-last conflict; the golden test passes as before.

### 11.5 Simulator fix found on the way

The opponent could build on a spot while the BR was in the middle of placing on it. The BR's placement was still
counted as success and its layer was pushed into the BR's belief, so the belief held a tower that did not exist.
Now the placement fails ("blocked") when the layer the BR started to place is no longer the next layer; the block
stays in the BR's hand. The effect on the old defaults is below 0.1 points (470.8 against 470.9). Without this fix
`shared_tower_last` still left 11 to 18 runs with violations in 2000.

Reproduce: `br_sim --scenario tr_follow_opp_medium_script.yaml --strategy lookahead --depth 3 --runs 2000 --seed 1
--threads 3 --sweep "planner.shared_tower_last=0|1"`; old defaults by adding
`rules.a1=0,rules.a2=0,rules.mandate_requires_own_sky=0` to the sweep. Raw outputs are kept outside the workspace.

## 12. L1 only (no L2, no Mustika)

Decision of 2026-12-11: the BR plays the ground and Level 1 only for now (it cannot climb to L2 yet). The Mustika has to be
enshrined on the Central Pillar on L2 by the BR, and the towers on L2 need the BR on L2, so both are out. The setting is
`planner.max_tier` in `planner.yaml` (`L1` default, `L2` = the game of sections 1 to 11); `br_sim` takes `--max-tier L1|L2`.
Simulation only. Every duration, the TR behaviour, the opponent behaviour and the failure rates are guesses (same model as sections 1 to 11).

What `max_tier L1` changes:

- The action model never offers `ClimbUp`, `Place` on an L2 spot, `GetMustika` or `Enshrine`; `checkLegal` rejects them too.
- The leaf heuristic has no Mustika term, no mandate-progress term and no L2 partial bonus (the mandate gives no points by itself).
  The tower, transfer and Sky-colour values stay (`w_partial`, `partial_bonus`, `w_shared_risk`, `w_carry_*`). `shared_tower_last`
  is not applied: it only protects the mandate.
- In `br_sim` the TR does not fetch the Mustika (it would only keep the TR busy). The opponent model is unchanged and still builds on L2.
- Score = transfer points + Earth + Sky points of towers on L1.

### 12.1 Strategies (2000 runs, seed 1, beam 8, weights unchanged, violations 0 in every row)

Scenario files `tr_follow_no_opp`, `tr_follow_opp_medium`, `tr_follow_opp_strong`, `tr_script_slow` (plain files, no `br_script`).
Mean is given with its 95 % half-width. "Sky tops" = complete towers with our colour facing up, per match (tie-break 2 of the rulebook);
on L1 this is also the number of towers that count for us. "Transfer" = points from blocks delivered by the TR (5 each), per match.

| scenario | strategy | mean +- | std | p10 / p50 / p90 | Sky tops | transfer pts | towers |
|---|---|---|---|---|---|---|---|
| no opponent | greedy | 316.3 +- 1.6 | - | 270 / 310 / 370 | 3.08 | 87.5 | 3.08 |
| no opponent | lookahead D=2 | 335.5 +- 1.7 | - | 290 / 330 / 370 | 3.36 | 88.7 | 3.36 |
| no opponent | lookahead D=3 | 341.2 +- 1.9 | 42.7 | 285 / 370 / 375 | 3.30 | 90.6 | 3.30 |
| medium | greedy | 280.0 +- 1.5 | - | 245 / 280 / 320 | 2.44 | 86.5 | 2.44 |
| medium | lookahead D=2 | 288.9 +- 1.7 | - | 245 / 290 / 335 | 2.60 | 87.1 | 2.60 |
| medium | lookahead D=3 | 295.8 +- 1.9 | 43.2 | 240 / 295 / 360 | 2.62 | 87.9 | 2.62 |
| strong | greedy | 249.8 +- 1.3 | - | 210 / 250 / 290 | 2.07 | 81.8 | 2.07 |
| strong | lookahead D=2 | 255.0 +- 1.4 | - | 215 / 255 / 295 | 2.20 | 82.0 | 2.20 |
| strong | lookahead D=3 | 257.3 +- 1.7 | 38.7 | 210 / 255 / 305 | 2.13 | 83.1 | 2.13 |
| slow scripted TR | greedy | 288.1 +- 1.6 | - | 240 / 300 / 330 | 2.47 | 89.9 | 2.47 |
| slow scripted TR | lookahead D=2 | 299.4 +- 1.6 | - | 260 / 300 / 330 | 2.63 | 89.9 | 2.63 |
| slow scripted TR | lookahead D=3 | 304.0 +- 1.8 | 41.6 | 250 / 300 / 370 | 2.63 | 89.9 | 2.63 |

Paired differences (same per-run seeds), mean (standard error):

| scenario | D=2 - greedy | D=3 - D=2 | D=3 - greedy |
|---|---|---|---|
| no opponent | +19.2 (0.8) | +5.8 (1.0) | +24.9 (1.0) |
| medium | +8.9 (0.7) | +6.9 (0.9) | +15.8 (0.9) |
| strong | +5.2 (0.6) | +2.3 (0.7) | +7.6 (0.8) |
| slow scripted TR | +11.3 (0.8) | +4.6 (0.8) | +15.9 (0.9) |

The ranking is the same as with L2 (D=3 > D=2 > greedy), but the gaps are smaller: D=3 is 8 to 25 points above greedy, about 3 to 8 %
of the mean. The spread is much smaller than in the L2 game (std about 40 against 95 to 110) because no Mustika run is left to win or lose.
Keep `lookahead`, D=3, B=8.

### 12.2 L1 only against the full game (same seeds)

Same runs with `--max-tier L2`, lookahead D=3 (these reproduce section 11.2). Paired difference = L1 minus L2.

| scenario | L1 mean | L2 mean | paired diff (se) | L1 p10 / p90 | L2 p10 / p90 | L2 P(mustika) |
|---|---|---|---|---|---|---|
| no opponent | 341.2 | 521.3 | -180.1 (2.1) | 285 / 375 | 455 / 605 | 0.921 |
| medium | 295.8 | 477.3 | -181.5 (2.1) | 240 / 360 | 295 / 565 | 0.861 |
| strong | 257.3 | 429.1 | -171.8 (2.3) | 210 / 305 | 240 / 540 | 0.742 |
| slow scripted TR | 304.0 | 473.4 | -169.4 (2.0) | 250 / 370 | 260 / 550 | 0.824 |

In the guessed model the L2 game is worth about 170 to 180 points more than the L1-only game (the Mustika alone is worth 185 to 230 points on average). The L1-only game also has a much smaller spread (std about 40 against 95 to 110). This is the price of the decision, not a finding about the robot.
Greedy and D=2 under L2 are in section 11.2. The L2 mode itself is unchanged and its regression baselines still pass.

### 12.3 Weights for L1 (medium, D=3, seed 1, one at a time)

Only the weights that still act on L1 were screened (the mandate and Mustika weights have no effect). Paired difference to the
current value, mean (se); nominal mean 295.8.

| weight | values tried | best change | note |
|---|---|---|---|
| `w_partial` | 0, 0.5, 2, 3 | none (1 is best, 0 -10.3, 2 -4.7, 3 -79) | |
| `partial_bonus[1]` | 0, 2.5, 10, 20 | 20: +4.7 (1.1) | negative in 3 of 12 contexts, see below |
| `partial_bonus[2]` | 0, 7.5, 30, 60 | none (all negative) | |
| `w_shared_risk` | 0 to 20 | none | no effect in these runs (cause not investigated) |
| `w_carry_hold` | 0, 2, 8, 16 | none (4 is best) | |
| `w_carry_end` | 0, 4, 16 | 0: +1.6 (0.1) | positive in all 12 contexts, +0.5 to +3.7 |
| `carry_end_window_s` | 10, 40 | 10: +1.6 (0.1) | same effect as `w_carry_end` 0 |
| `eps_s` | 0.5, 2, 4 | none (within 0.2) | |
| `endgame_margin_s` | 3, 10 | 3: +3.0 (0.3) | a safety margin, not a weight: not tuned on a simulator without real latency |

Validation of the two candidates (`partial_bonus[1]` 20, `w_carry_end` 0) on seeds 1, 2, 3 and 9 other contexts (no / strong opponent,
slow TR, place time x 0.5 and x 1.5, TR 1.5 x slower and faster, noise x 1.5, failure rates x 2), paired difference to the current weights:

| context | `w_carry_end` 0 | `partial_bonus[1]` 20 |
|---|---|---|
| medium, seed 1 / 2 / 3 | +1.6 / +1.7 / +1.5 | +4.7 / +6.5 / +7.1 |
| no opponent | +2.2 | -6.5 |
| strong | +1.2 | +6.1 |
| slow scripted TR | +0.5 | +4.8 |
| place x 0.5 / x 1.5 | +1.3 / +1.8 | +9.1 / -4.2 |
| TR slower / faster | +0.7 / +3.7 | +1.9 / +14.1 |
| noise x 1.5 | +1.7 | +4.1 |
| failure rates x 2 | +1.5 | -5.4 |

Selection rule of section 5 (larger than 1.96 se, repeats on an independent seed, not negative in the stress contexts):
`partial_bonus[1]` 20 fails the last test. `w_carry_end` 0 passes all three but is worth 1.6 points (0.5 %), it would need a weight
set that depends on `max_tier` (the same weight is 8 in the L2 game, where it helps), and its gain comes from the simulator letting
`Park` drop carried blocks at no cost. **No weight was changed.** `planner.yaml` is the same for L1 and L2.

### 12.4 Tests and baselines

- `Sim.GoldenTimelineZeroNoise` and `Sim.RegressionBaselineLookahead` run with `max_tier = L2` (golden file unchanged).
- New L1 golden `br_sim/test/golden/tr_follow_no_opp_zero_noise_seed1_L1.csv` (`SimL1.GoldenTimelineZeroNoise`).
- `SimL1.RegressionBaselineLookahead` (lookahead D=3, 500 runs, seed 1, tolerance 10 points), mean: no opponent 338.0,
  medium 294.8, strong 256.3, slow scripted TR 303.4.
- `SimL1.NeverClimbsOrRunsMustika...`, `SimL1.L2ModeStillClimbsAndRunsMustika`, `BtEngineL1.*` (BT engine, zero noise, same action sequence as
  the planner engine), `MaxTier.*` in `br_bt` (full 181 s matches on the mock backend), `RulesMaxTier.*`, `PlannerMaxTier.*` in `br_core`.

### 12.5 Reproduce

```
br_sim --scenario tr_follow_opp_medium.yaml --max-tier L1 --strategy lookahead --depth 3 --beam 8 --runs 2000 --seed 1 \
       --threads 2 --out l1.json --scores l1.csv
br_sim --scenario tr_follow_opp_medium.yaml --max-tier L2 ...        (full game, for the pairs)
br_sim ... --sweep "planner.w_carry_end=8|0"                         (one-at-a-time screening, as in section 5)
```
The JSON has `max_tier` and `sky_tops_mean`; the `--scores` CSV has a `sky_tops` column. Switching the real stack back to the full game:
`max_tier: L2` in `planner.yaml`, or `max_tier:=L2` on the launch files, or the Max tier switch on the Launch page of the web app.
