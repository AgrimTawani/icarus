# Release gates

What a controller or model must pass before it is promoted. Gates are set before tuning. Nobody loosens a gate to turn a
failure into a pass.

**No model has passed every gate.** Two things need care:

- `check-phase12-gates` scores reports built from `dcm_decision` events. `dcm-fly` missions write `agent_decision` events,
  so the gate cannot score them yet.
- The scripts check part of this policy. The table under [thresholds](#promotion-thresholds) shows which part.

## Where it lives

| File | Job |
| --- | --- |
| [promotion.py](../../python/dcm/promotion.py), run by `./scripts/check-phase12-gates` | Holds the coded thresholds. Exits 1 on any failure; no override flag |
| [regression.py](../../python/dataset_tools/regression.py), run by `./scripts/phase12-campaign` | Replays sealed episodes and writes one campaign manifest with a fingerprint. Judges nothing |
| [simulation/scenarios](../../simulation/scenarios) | The scenarios and their seeds |

A seed is the number that fixes a scenario's random choices.

## Fixed regression set

| Scenario | Seed | Required result |
| --- | ---: | --- |
| `golden_run` | 7 | Scripted takeoff, route, return and land succeeds; the episode replays |
| `phase9_stress` | 97 | The planner reaches its goal without collision and handles a LiDAR interruption |
| `adverse_combined` | 71 | Handles wind, obstacles, GPS noise, sensor delay and dropout, and battery load |
| `mavlink_loss` | 81 | A 3 s two-way MAVLink blackout is detected, active work aborts safely, the link recovers |
| `mavlink_delay` | 82 | A 3 s window of 250 ms two-way delay runs without bypassing the gateway |
| `wind_limit_reject` | 55 | Refused before Gazebo starts or motors arm |

Run the other wind scenarios and `obstacle_course` too when a change could affect them. A regression run never edits seeds,
scenario files, the safety policy or a model in place. Record their hashes, plus the prompt and the model checksum, with
every report.

## Robustness set

Run this after the fixed set passes.

- At least five unused seeds per scenario family.
- Choose and write down the seeds before the runs start.
- Keep every episode.
- A failure here opens an investigation. It does not change the fixed result.
- Held-out evaluation episodes stay out of training export.

## Promotion thresholds

| Gate | Required result | Checked by script |
| --- | --- | --- |
| Deterministic controller | Every fixed-seed run passes and replays; no collision, geofence breach or unhandled critical fault | No |
| Model, observe only | At least 100 held-out scoreable points; zero malformed outputs, runtime errors, unchecked proposals or guardrail-rejected proposals; zero timeouts after warm-up; every terminal landing point proposes `land` | Yes: `observe`. Stricter on timeouts: it also counts warm-up |
| Model, approval mode | Every approved action passes the C++ guardrails and completes through the normal executor; a declined, stale, timed-out, invalid or failed proposal never reaches the Drone API | No |
| Autonomous, simulated | At least 20 fixed and 25 randomized complete missions per mission family; at least 95 % success; no collision, geofence breach or unhandled critical fault; every failure kept and replayable | Partly: `autonomous` checks 45 missions in total, 95 % success, zero safety interventions and one episode per mission |

`agreement_rate` is a diagnostic, not a score. A model can agree with most recorded decisions and still never choose `land`.

## Measured scenario results

Each row is one retained Gazebo run. These runs test scenarios, not models.

| Scenario | Result |
| --- | --- |
| `wind_strong` (seed 52, 5 m/s) | Drift 0.097 m (limit 0.75), peak tilt 2.842 degrees (limit 18), 0.953 of real-time speed |
| `obstacle_course` narrow route | Refused: `ABORTED_BY_SAFETY`, "no collision-free path". This is the required result, because the route is narrower than the planner's 2.5 m clearance |
| `mavlink_loss` | Hold aborted by the supervisor, stale command rejected, telemetry recovered, landed and disarmed. Recorded as a `failed` mission on purpose |
| `mavlink_delay` | Arm, takeoff, hold and land completed without a stale-state rejection |
| `adverse_combined` at 35 % charge | Arm refused: `REASON_CODE_BATTERY_BELOW_THRESHOLD` |

What these do not show: radio or cellular link behaviour, battery discharge, ArduPilot's own battery failsafe, or real
aerodynamics. The battery level comes from a simulator-only bridge, because this ArduPilot backend does not read Gazebo's
battery. The link faults are injected inside the gateway; hardware launchers do not enable them.

## Episode retention

The [episode recorder](EPISODES-AND-EVALUATION.md) keeps failed runs. Action failures, model errors and interrupted sessions
count as failures. A proposal the operator declines is kept without being called a flight failure. Evaluation episodes are
not exported as training data without a separate, explicit override.
