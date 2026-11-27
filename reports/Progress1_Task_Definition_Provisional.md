# Moving-target tracking: superseded provisional task definition

> **Historical record only.** This 60 mm/qRef proposal was superseded by the
> validated qReady, 20 s, 200 mm diagonal task in Steps 01P-01R. The current
> formulation is `reports/Progress1_RL_Formulation.md`.

**Status:** first-pass proposal under review. The 60 mm line, six-second episode,
and target-behind-TCP start are being reconsidered before Step 01M.3 is revised.
Do not treat the numbers below as the selected task. Replace team-specific
values if the instructor's team configuration or starter code arrives. This
document does **not** claim that the robot can track the target under a
joint-increment limit.

## 1. What the instructor specifies

| Requirement | Source |
|---|---|
| Seven arm joint angles form the kinematic state; actions are seven joint-angle increments; gripper opening is fixed. | `RL Franka Panda Project Description.pdf`, p. 2 |
| The target follows a straight line at known constant speed no greater than 0.01 m/s; target velocity is observed; no direction reversal or obstacle. | Project description, p. 1 |
| Position tolerance is 0.02 m; tracking is assessed over the final five seconds. | Project description, pp. 1–2 |
| Start configurations and targets come from a small validated region in front of the robot; joint limits and self-collision are checked at each step. | Project description, p. 2 |
| Simulated time is steps times 0.05 s. | Project description, p. 3 |
| Progress 1 includes home and task-start forward kinematics, full RL formulation, two algorithm rationales and a five-person work breakdown before environment code. | `Progress.pdf`, p. 1 |

The PDFs do not give a target-line length, episode duration, numerical action
increment limit, start/target ranges, or evaluation seed. The project brief refers
to a missing team configuration file and starter code for some of these values.

## 2. Reference frame and robot start

All positions are in the Panda base frame and refer to the **fingertip-center TCP**
used in the earlier validation. The model's default home configuration is retained
for comparison; it is not the task reset state because its collision check reported
self-collision.

The canonical Progress 1 robot start is the validated reference:

```text
q_ref,arm = [0, 0, 0, -1.5708, 0, 1.8675, 0] rad
q_ref,fingers = [0.02, 0.02] m (fixed)
p_ref = TCP(q_ref) ≈ [0.61216908, 0, 0.55601991] m
```

The stored numerical source is `results/progress1/data/P01_Validated_Reference.mat`;
the joint validation is in `P01_Reference_Joint_Validation.csv`. Earlier local
screens checked this configuration for joint limits, self-collision and dexterity.

## 3. Canonical moving-target case

Let **d** be a unit direction vector. For the full provisional task, define

```text
Δt = 0.05 s                 T = 6 s                    k = 0,…,120
v = 0.010 m/s               L = vT = 0.060 m
p_target(0) = p_ref − 0.015 d
v_target = 0.010 d
p_target(k) = p_target(0) + kΔt v_target
p_target(120) = p_ref + 0.045 d
```

The initial TCP-to-target separation is **15 mm**, inside the 20 mm tolerance.
The target travels **60 mm** at constant speed. It initially approaches the
reference TCP, crosses that point at 1.5 s, and then moves away. This is a
deliberate, documented behavior of the baseline case.

```text
Along direction d, relative to the reference TCP (millimetres)

core face       target start     robot start        target end    core face
   −50  ─────────── −15 ─────────── 0 ─────────────── +45 ───────── +50
                        └────── target travels 60 mm ──────┘
                                                   5 mm margin
```

The validated **provisional** core is the axis-aligned box
`|p_j − p_ref,j| ≤ 0.050 m` for each coordinate `j ∈ {x,y,z}`. The task-generation
box uses a 5 mm margin: `|p_j − p_ref,j| ≤ 0.045 m`. A straight line remains
inside this convex box when both endpoints satisfy the bound. Because
`|d_j| ≤ 1`, every canonical case from `q_ref` satisfies this margin, including
axis-aligned directions.

The full-task speed is fixed at 0.010 m/s until team-specific ranges arrive.
Stationary and slower cases may be used only as curriculum/baseline cases and
must be labeled separately. At 0.005 m/s with this initial geometry, a robot
that never moves would remain within 15 mm of the target for all six seconds;
that is too easy to serve as the full tracking task.

## 4. Reset distribution beyond the canonical case

For the first environment smoke test, reset deterministically to `q_ref` and
one documented direction. For varied training resets, a proposed start bank is
the 196 configurations in `P01M2_Reference_Paths.csv` whose reference-anchored
paths passed and stayed inside the core. Each configuration itself passed the
saved joint-limit, self-collision and dexterity screens. A reset still rechecks
the selected state with the current robot model.

For each chosen start `q_0`, use its measured TCP position `p_0` in the same
target rule:

```text
p_target(0) = p_0 − 0.015 d
p_target(T) = p_0 + 0.045 d
```

For the provisional varied-reset distribution, form 26 unit directions from
the nonzero vectors in `{-1,0,1}^3`. Retain a start/direction pair only if
the complete line is inside the 5 mm margin box and the initial robot
configuration passes current checks. An offline count using the 196 saved
starts found **1,275 compatible pairs from 144 starts** with this margin.
At reset, sample uniformly among those 144 eligible starts, then uniformly
among the compatible directions for the chosen start. The canonical
single-case smoke test uses `q_ref` and `d = [1,0,0]`. This is a geometry
catalog, not an action-limited tracking result. Seeds, and a separate
30-case unseen evaluation set, will be frozen in the RL formulation once
the instructor's evaluation seed is available.

## 5. Tracking measurement and provisional success interpretation

At each environment step, measure actual TCP-to-target position error:

```text
e_k = ||p_TCP(q_k) − p_target(k)||_2
final-five-second sample indices: k = 20,…,120 (101 samples; t = 1,…,6 s)
provisional tracking pass: max_{k=20,…,120} e_k ≤ 0.020 m
```

Report both mean and maximum error over this window. Do not terminate early
merely because error temporarily exceeds 20 mm: the robot can recover before
the final assessment. Joint-limit or self-collision violations terminate as
failures. The exact action limit and reward weights are **not** set here and
must be defined in the Progress 1 RL formulation before environment code.

At maximum target speed the target moves `vΔt = 0.0005 m = 0.5 mm` per step.
A stationary robot at `q_ref` ends 45 mm from the target, so it fails the
provisional tracking-pass rule. This checks that the task requires motion;
it does not establish that any bounded-action controller can succeed.

## 6. What the previous evidence does and does not establish

- Step 01M checked 1,252 sampled configurations in the outer local box;
  all passed the chosen collision and dexterity screens.
- Step 01M.2 checked 196 reference-to-endpoint **joint interpolations**;
  all passed at sampled subdivisions and stayed inside the ±50 mm core.
- Step 01M.3 checked target-line **geometry** with a 10 mm initial offset;
  its 52 moving cases passed and six deliberate boundary controls failed.
  Its data must be revised to the 15 mm offset and 5 mm margin before being
  used as evidence for this task definition.
- None of these tests measures the TCP tracking a moving target, proves
  continuous collision freedom, or validates a numerical action limit.

## 7. Work order

1. Revise Step 01M.3 to use this 15 mm offset, 10 mm/s full-task speed,
   60 mm line, 5 mm margin, and separately labeled curriculum/control cases;
   rerun and inspect the results.
2. Complete the Progress 1 RL formulation: observation, numerical action
   bound, reward, reset sampling, success/failure/termination, two methods and
   five-person work breakdown.
3. Implement and validate reset/step functions. Keep any future 30-case
   evaluation set unseen and separate from training and tuning. Replace
   provisional ranges and seeds if the instructor supplies them.
