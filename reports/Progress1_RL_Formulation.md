# Progress 1 - Moving-Target RL Formulation

**Status:** Step 01R formulation draft for team review.  
**Configuration source:** `config/frankaTrackingConfig.m` (`P01R-v1`).

## 1. Confirmed task

The Franka Panda tracks a target moving along a straight line. The target has
known constant velocity, no reversal and no obstacle. All task measurements use
the validated fingertip-center TCP in the Panda base frame. The fingers remain
fixed at 0.02 m each, giving a total nominal opening of 0.04 m.

The canonical robot start is

```text
qReady = [0, -0.785, 0, -2.356, 0, 1.571, 0.785] rad.
```

The target starts at the TCP. Its canonical direction and velocity are

```text
d = [1, 1, -1]/sqrt(3)
vTarget = 0.01 d m/s.
```

With `dt = 0.05 s` and 400 steps, the episode lasts 20 s and the target
travels 0.20 m. Steps 01P and 01Q established that the complete target line is
inside the workspace and that a collision-free, nonsingular robot path exists.
The offline IK interpolation is evidence of feasibility only and is never used
to generate actions in the RL loop.

## 2. State, observation and action

The physical robot state is the seven arm-joint angles. The environment also
carries target position, target velocity, step number and final-window error
history in `LoggedSignals`.

The 16-entry policy observation is

```text
o_k = [q_k; p_target,k; v_target; e_k]
e_k = p_target,k - p_TCP(q_k).
```

| Entries | Quantity | Reason |
|---|---|---|
| 1-7 | Normalized joint angles | Robot posture, redundancy and joint-limit context |
| 8-10 | Normalized target position | Absolute workspace context |
| 11-13 | Target velocity / 0.01 | Required known target motion |
| 14-16 | Position error / 0.02 | Direct direction and magnitude of correction |

Joint angles are normalized using their model limits. Target position is
normalized using the workspace centre and half-range. Error is scaled but not
clipped, so the policy can distinguish errors larger than the tolerance.

The action is

```text
a_k = Delta q_k in R^7,
-0.01 <= Delta q_k,j <= 0.01 rad.
```

Raw policy actions are clipped component-wise to these bounds before forming
the candidate next configuration

```text
q*_k+1 = q_k + clip(a_k,-0.01,0.01).
```

The candidate is then checked for joint limits, self-collision, valid numerical
values and TCP workspace containment. The policy alone supplies the action; no
IK, trajectory generator or planner is called by reset or step.

## 3. Target transition

For a valid step,

```text
p_target,k+1 = p_target,k + dt v_target.
```

The nominal debugging reset is deterministic: `qReady`, target at its TCP,
canonical direction and 0.01 m/s. The proposed full reset distribution samples
each arm joint within +/-0.05 rad of `qReady` and target speed uniformly from
0.006 to 0.010 m/s while retaining the confirmed diagonal direction. A sampled
case is accepted only if the start passes joint-limit, collision, TCP-box and
dexterity checks and its complete target segment remains inside the workspace.
This gives 120-200 mm comparable target travel. The training and evaluation
seeds are separate.

## 4. Reward

Let

```text
epsilon_k = ||e_k||_2,
u_k = Delta q_k / 0.01.
```

The ordinary step reward is

```text
r_k = exp(-(epsilon_k/0.02)^2)
      + 0.25 I(epsilon_k <= 0.02)
      - 0.01 mean(u_k.^2).
```

The exponential term gives a smooth Cartesian tracking signal. The tolerance
bonus makes the engineering requirement visible to the policy. The small
action penalty discourages unnecessary joint motion without overpowering
tracking. Step 01R plots the complete reward scale from 0 to 60 mm for zero,
half-limit and full-limit actions.

A safety failure receives `-25` and terminates immediately. At the normal final
step, strict task success receives `+25`; a completed episode that fails the
final tracking criterion receives `-10`.

No successive-action penalty is included in the first formulation. Smoothness
is still measured during evaluation. This keeps the reward Markov without
adding the previous action to the observation; a smoothness term may be added
later only with documented evidence.

## 5. Success, failure and termination

The final assessment contains the last five seconds, including both endpoints:
101 samples at `dt = 0.05 s`. An episode succeeds when

```text
max final-window error <= 0.02 m
```

and no safety failure occurred. Tracking error alone never terminates an episode
early because the robot must be allowed to recover.

Immediate failure and termination occur for:

- a joint-limit violation;
- self-collision;
- invalid or non-finite numerical state;
- the TCP leaving the supplied workspace box.

Normal termination occurs after 400 steps. Every failure is retained in the
reported statistics.

## 6. Reproducibility and evaluation

```text
training seed   = 46401
evaluation seed = 46430
training budget = 300,000 environment steps per algorithm
evaluation cases = 30 unseen valid cases
```

The evaluation seed is never used for training, curriculum design, reward
tuning or hyperparameter selection. Evaluation policies are frozen and use
deterministic actions. Reported metrics are success rate, final-window mean and
maximum error, violations, mean and maximum joint increment, sum of squared
successive-action differences, simulated time and wall-clock time.

## 7. Selected RL algorithms

### Soft Actor-Critic (SAC)

SAC is the primary method because it is an off-policy algorithm suited to a
continuous seven-dimensional action. Its stochastic actor supports broad
exploration, while twin critics and replay-buffer reuse improve sample
efficiency under the fixed 300,000-step budget. Entropy regularization reduces
premature convergence to a single poor joint-motion pattern. During frozen
evaluation, the actor mean is used with no exploration sampling.

### Twin Delayed Deep Deterministic Policy Gradient (TD3)

TD3 provides a contrasting deterministic off-policy formulation for the same
continuous action. Twin critics reduce positive value bias, delayed actor
updates stabilize policy learning, and target-policy smoothing discourages
exploitation of narrow critic errors. Exploration noise is added only during
training and removed for evaluation. SAC and TD3 use the same observation,
reward, seeds, network starting size and environment-step budget.

Both start with two fully connected hidden layers of 128 ReLU units for the
actor and every critic, as required by the starter code.

## 8. Work breakdown through Progress 2

| Member | Primary responsibility | Review responsibility |
|---|---|---|
| 1 | Central configuration, robot/TCP integration | Verify reset reproducibility |
| 2 | Observation construction and normalization | Review reward implementation |
| 3 | Reward, success and termination logic | Review collision handling |
| 4 | Reset sampling and 20-valid-reset tests | Review hand-built sequences |
| 5 | Step function, `rlFunctionEnv` assembly and random baseline | Consolidate plots and report |

All members review the final environment validation evidence. Named ownership
can replace Member 1-5 without changing the technical division.

## 9. Next gate

Progress 2 implementation begins only after team approval of:

1. the 16-entry observation;
2. the reward coefficients;
3. the proposed +/-0.05 rad and 0.006-0.010 m/s reset ranges;
4. seeds 46401 and 46430;
5. SAC and TD3 as the compared methods.

