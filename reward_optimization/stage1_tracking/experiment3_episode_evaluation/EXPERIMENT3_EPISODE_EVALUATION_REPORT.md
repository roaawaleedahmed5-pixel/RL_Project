# Stage 1 Experiment 3 — Complete episode reward evaluation

**R1 at 0.020 is the stronger candidate to carry forward for review.** It is the lowest tested weight that favored all 647 Experiment 2 corrective probes, and safe continuation outranked hard failure in all three matched branches at every tested discount. R2 better distinguishes sustained outside-tolerance tracking from accurate tracking. It also increased the return advantage of some final-window failures and, at high discounts, sometimes ranked genuine hard failure above safe continuation.

The study evaluated **30 deterministic synthetic profiles and 61 Panda simulation cases**. All weights used the same trajectories. No reward was finalized.

## 1. [Complete episode tracking](results/figures/01_episode_tracking.png)

The five panels show measured Panda TCP error for representative episodes. The horizontal reference is 20 mm. The final assessment begins at 15 s and includes all 101 states from steps 300 through 400. Synthetic profiles and Panda data are identified separately in the tables.

The nominal Panda held approximately **2, 5, 10, 15 and 19.5 mm** within tolerance, and **25, 40, 60 and 100 mm** outside it. The lateral-offset trajectory held **60 mm** while moving approximately parallel to the target. Stationary tests at **6, 8 and 10 mm/s** ended at **120, 160 and 200 mm**. Four slower-seed constructions were rejected for TCP workspace violations. The two tuning resets moved the target at about **9.73 and 7.26 mm/s**. Results apply to the observed initial configurations, the configured target direction and the measured feasible profiles. [Scenario metrics](results/data/scenario_metrics.csv) · [Rejected constructions](results/data/rejected_scenarios.csv)

## 2. [Reward components over time](results/figures/02_reward_components.png)

The left column shows the ordinary R0 terms. The right shows each candidate’s separate addition at weight 0.025. Terminal bonuses or penalties are annotated rather than plotted on the ordinary component scale. For the stationary 10 mm/s episode, R1 adds about **−0.000625** per step while the error grows. During a steady 60 mm hold, R1 adds approximately zero and R2 adds about **−0.050** per step. R2 is exactly zero on every transition ending within tolerance. It therefore adds sensitivity to sustained error while leaving within-tolerance rewards intact. Its cumulative outside cost can also dominate comparisons between complete episodes. [Accumulated and discounted components](results/data/episode_returns.csv)

## 3. [Cumulative episode returns](results/figures/03_cumulative_return.png)

The curves add all rewards through each transition, with the terminal jump at 20 s. The nominal zero-action and Jacobian R0 returns reproduced **34.949077018** and **524.987028385**, with zero difference from the archived transition rewards. A large full-episode return can come from sustained early accuracy even when a late violation triggers the failure penalty. Under undiscounted R1 the contributions telescope to the weighted change in endpoint error. At gamma below one, intermediate error also enters the discounted sum, so recovery timing matters even when endpoints match. [Archived replay](results/data/baseline_replay.csv) · [Episode returns](results/data/episode_returns.csv)

The nominal fast and gradual recoveries started at 60 mm, re-entered tolerance in **1.05 s** and **4.70 s**, and ended below 0.001 mm. Their synthetic counterparts had exactly the same endpoints and zero undiscounted R1 contributions. At weight 0.025 their discounted R1 contributions at gamma 0.99 were **−0.0244** and **−0.0317**. The corresponding undiscounted R2 contributions were **−2.517** and **−4.333**. R2 therefore gives a larger return separation to faster recovery in this example, while R0 already preferred it.

The steady and oscillating 5 mm cases had the same mean error to four decimal places (**4.7562 mm**). Oscillation raised RMS error from **4.8337 to 5.2358 mm** and the summed squared action differences from **1.21e−7 to 9.92e−6 rad²**. Every tested variant preferred the steady Panda case. The experiment records these movement diagnostics under the original movement penalty.

## 4. [Episode returns and ranking](results/figures/04_episode_rankings.png)

The top panels show Panda returns at gamma 0.99 by scenario group and task outcome. The lower panels show the smallest preferred-minus-other margin within each priority. The table records each pair and its margin independently. Six planned comparisons lacked a valid premise, including four involving rejected trajectories and two synthetic movement comparisons.

| Panda comparison | Desired rankings at every tested variant, weight and gamma |
|---|---:|
| Accurate tracking above sustained poor tracking | 5/5 |
| Success above failure in the direct success contrasts | 8/8 |
| Successful recovery above continued growth | 2/2 |
| Faster recovery above slower recovery | 2/2 |
| Small sustained error above large sustained error | 5/5 |
| Efficient tracking above aggressive or oscillating tracking | 2/2 |
| Final-window success above excellent early tracking followed by failure | 0/11 |

Across the task-priority pairs, Panda scored **8/19 (42.1%)**, with **11 violations and zero ties**. The synthetic set scored **3/8 (37.5%)**. Engineering preferences were satisfied in **16/16** Panda pairs and **9/9** synthetic pairs. For example, the nominal poor-early episode entered the entire final window within tolerance and earned **48.51** under R0 at gamma 0.99. The excellent-early episode failed the final window and earned **122.19**. The brief-violation episode also failed despite ending nearly at zero. Its nine outside samples were enough to fail the window. All tested candidates left the final-window ordering problem unresolved. [Pair margins](results/data/paired_margins.csv) · [Ranking summary](results/data/ranking_summary.csv) · [Skipped pairs](results/data/skipped_pairs.csv)

## 5. [Weight and discount sensitivity](results/figures/05_weight_discount.png)

The upper curves overlap because none of the four discounts or candidate weights changed the sign of a tested ranking. Margins still shifted. At gamma 0.99 the worst Panda final-window margin was **−73.68** under R0, **−73.71** under R1 at 0.020 and **−75.20** under R2 at 0.020. At gamma 1 the R0 worst margin was **−206.04**, and R2 at 0.025 widened it to **−214.87**. R2 also increased the nominal accurate-versus-60 mm hold margin at gamma 0.99 from **83.03** under R0 to **85.05** at weight 0.025. Its effect depends on which trajectory accumulated outside error.

The lower-right panel uses Experiment 2’s existing corrective transitions. Both candidates favored **95.05%** of the 647 probes at 0.010, **99.54%** at 0.015 and **100%** at 0.020 and 0.025. At 0.015 both already favored every named small, medium and large probe. The remaining three were stronger archived corrections. The 0.020 values were computed from the saved action-level advantages and slopes. [Corrective coverage](results/data/corrective_coverage.csv) · [Ranking summary](results/data/ranking_summary.csv)

## 6. [Early termination and recovery](results/figures/06_early_termination.png)

Identical histories branched after **20, 160 and 330** executed steps, at errors of **21.48, 89.22 and 173.89 mm**. Each branch point offered stationary continuation, safe recovery and a genuine bounded action that violated the TCP workspace bound. The first branch transition receives discount exponent zero. Genuine failures always yielded **−25**. Safe recovery outranked hard failure in every tested condition, including at step 330 where recovery arrived after a final-window violation.

| Variant and weights | Gamma 0.99 | Gamma 0.995 | Gamma 0.999 | Gamma 1 |
|---|---:|---:|---:|---:|
| R0 and R1 at all tested weights | 0/3 | 0/3 | 0/3 | 0/3 |
| R2 at 0.010 | 0/3 | 0/3 | 0/3 | 1/3 |
| R2 at 0.015 | 0/3 | 0/3 | 1/3 | 2/3 |
| R2 at 0.020 | 0/3 | 0/3 | 2/3 | 2/3 |
| R2 at 0.025 | 0/3 | 0/3 | 2/3 | 3/3 |
| R2 at 0.10 (diagnostic) | 2/3 | 3/3 | 3/3 | 3/3 |

Cells count how often genuine failure outranked stationary continuation. At gamma 0.99, R2 at 0.025 still preferred stationary continuation at step 330 (**−15.71** versus **−25**). At gamma 1, R2 at 0.010 already preferred failure over stationary continuation at step 160 (**−25** versus **−25.51**). The separate invalid-action diagnostic reproduced the prior reset-level concern at gamma 1 and weight 0.10, where nominal stationary continuation returned **−127.50**. That diagnostic uses an input outside the action space. The genuine branches establish a local comparison against the tested continuations. They do not estimate how often a policy would encounter those states or favor failure over other safe alternatives. [Branch definitions](results/data/safety_branches.csv) · [Remaining returns](results/data/safety_remaining_returns.csv)

## Methods and metric definitions

Synthetic profiles are deterministic norms of the longitudinal and lateral recipes in `experiment3Profiles.m`. They begin at zero error and use zero movement cost. Panda cases use measured TCP errors and applied increments. Controller actions used external damped position-Jacobian feedback and bounded increments. The original environment determined the next state, reward and outcome. Exact 6 and 8 mm/s stationary fixtures selected legal speeds at reset and stepped with the original configuration. The new tuning seeds were 46740 and 46741. An archived validated trajectory used seed 46520. The primary discount is the requested diagnostic value of 0.99.

| Metric | Definition |
|---|---|
| Duration and outcome | Executed transition count times 0.05 s, plus the actual success flag and termination reason |
| Mean, RMS, maximum and final error | Euclidean TCP-to-target distance in mm. The first three use post-transition samples d₁ through dₙ. Final error uses dₙ |
| Tolerance and final-window metrics | Percent of post-transition samples at or below 20 mm. Window mean, maximum and percentage use observed states k = 300 through 400, including endpoints. A hard stop can yield a partial or absent window |
| Recovery time | From the specified recovery-start step to first re-entry at or below 20 mm after the tracked excursion. Missing if no re-entry was observed |
| Integrated tracking and outside errors | Sample time of 0.05 s times the sum of post-transition distances or outside-tolerance excesses, in m·s |
| Joint movement and smoothness | Mean and maximum absolute applied increment across joints and steps in rad. Smoothness is the sum of squared differences between consecutive applied joint increments, in rad². Synthetic movement metrics are absent |
| Return and pair margin | Sum of rewards over executed transitions, or the same sum weighted by gamma to the power k − 1. Margin subtracts the other case’s return from the preferred case’s return. Margins within 1e−10 of zero are ties |

The local transition CSV gives raw ordinary terms and included terms. The unweighted R1 and R2 columns are multiplied by the applicable variant’s weight independently. Gamma-1 rows give undiscounted component sums. At a hard stop, the ordinary included terms are all zero and the telescoping check stops at the last ordinary state. For an ordinary episode the undiscounted R1 total is the weight times initial minus final error, divided by the 20 mm tolerance. Discounted R1 also depends on intermediate errors. R2 accumulates outside excess over time.

Nine MATLAB tests passed. The run checked the saved R0 transition histories, zero-weight equivalence, exact within-tolerance R2 equality, included-component sums, hard overrides and R1 identities. Reserved evaluation cases were unused and no agents were trained. [Acceptance log](results/logs/experiment3-test-log.txt)

## Reproduction and evidence

From the repository root, use MATLAB R2025b with Robotics System Toolbox.

```powershell
matlab -batch "addpath('reward_optimization/stage1_tracking/experiment3_episode_evaluation'); runExperiment3"
```

The same commands in the MATLAB desktop display the six figures. `runExperiment3(true)` reuses the saved trajectories to rebuild the scores and figures. Full trajectories, reward arrays and `results/data/transition_components.csv` remain local. The review ZIP contains the report, PNGs, key tables, test log and MATLAB source.
