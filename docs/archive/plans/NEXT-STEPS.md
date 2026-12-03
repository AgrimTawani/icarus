# Next Steps / Agent Handoff

> **Archived.** This page describes an older version of Icarus. See the [current documentation](../../README.md).

## Latest — 2026-10-02 adaptive Phase 1

Start with [the adaptive mission handoff](../architecture/PHASE1-ADAPTIVE-MISSIONS.md).
Implementation and offline verification are complete; **manual simulator/model
acceptance is next**, deliberately not run during this development pass.
Do not resurrect source-text regex/numeric grounding. Do not start Phase 2 yet.
The handoff documents supported conditionals, runtime references, camera
concurrency, surface limits, sensor summaries and all four launch terminals.

Status originally written 2026-09-19; current addendum 2026-09-28. Read this with [`MASTER-PLAN.md`](MASTER-PLAN.md) and
[`reference/PROJECT-STATUS.md`](../../reference/PROJECT-STATUS.md). This is a handoff,
not a claim that Phase 10 or Phase 11 has passed its full exit gate.

## Current addendum — 2026-09-28

The historical sections below describe the route taken; they do not describe
the current implementation state by themselves.

Prompt v9 corrects a transcript-proven fixed-target failure in prompt v8. The
live V3 path now asks Qwen to semantically compile every free-form prompt into
ordered objectives, while deterministic code validates copied source coverage,
arguments, capabilities and geometry. It labels YOLO/VLM requirements, refuses
invalid or incomplete coverage before arming,
supports typed relative yaw with accumulated-angle verification, filters
scenario landmarks unless explicitly named, and prints objective results and
operator answers at mission end. Macros are explicit overlays only. The new
prompt and yaw path pass unit/C++ tests and two fresh headless live missions:
one unseen-paraphrase yaw flight and one YOLO+VLM mission, both with complete
replay. A full frozen promotion campaign is still required; the 2026-09-27 v8
flights below remain historical evidence, not v9 promotion evidence. See
[`architecture/DCM-OBJECTIVE-PIPELINE.md`](../architecture/DCM-OBJECTIVE-PIPELINE.md).

## V2 Phase-1 closeout — 2026-09-23

Phase-1 implementation is complete, but promotion is intentionally not. The
compact V3 contract, five reviewed macros, semantic live BODY,
one compiled mission contract, closed reason-code trace, automatic sealed
feedback queue, suppressing circuit breaker, independent control-lease
heartbeat, AirSim/ArduPilot full stack and conformance tests are implemented.
The frozen comparison returned `retain-v1` because the earlier feedback prompt
had 1.6% vs 0.8% timeouts and 1,216 ms vs 676 ms steady median latency, despite
better recovery. The later compact prompt removed model-visible hashes, paths,
empty facts, duplicate vocabulary and duplicate freshness/mission
representations; its representative rendered size fell 41%. It has not
inherited the old evaluation result. V3 is the CLI context default, with
`--context v2` retained for comparison. Historical prompt v8 limited progress
vocabulary to the active objective, enforces mission completion after inference
and has passing live Gazebo evidence for alternative wording, visual building
inspection, nearest-entry orbit, four-person forward-camera detection, building
hover, gusting wind and strict replay. The larger frozen promotion campaign is
still required before unattended use.

AirSim has passed a real Drone API takeoff/hold/land and stale-LiDAR refusal.
The optional AerialVLN v2 archive is digest-pinned and all 25 external city
scenes are installed. Default scene 6 also executed a prompt-driven live-camera
building inspection, reviewed hover, detector count and RTL/land; the count is
now correctly inconclusive because that scene lacks reviewed crowd truth. The
remaining research task is a frozen Gazebo/AirSim scenario subset with pinned
environment conditions; the city track must not replace Gazebo promotion
evidence. The full closeout is
[`architecture/V2-PHASE1-IMPLEMENTATION.md`](../architecture/V2-PHASE1-IMPLEMENTATION.md).

## Edge-vision V1 closeout — 2026-09-23

The simulation-only edge-vision implementation is complete and has a dedicated
closeout record at [`simulation/EDGE-VISION-V1.md`](../simulation/EDGE-VISION-V1.md).
It adds Qwen Q4/4096 edge configuration, pinned YOLO11n and Qwen2-VL artifacts,
the deterministic building/person scenario, sealed edge evidence,
dual-camera grid streaming, and targeted tests. The retained early episode is
replay-valid but semantic-count-invalid. The corrected acceptance mission now
passes in `20260927T041123_0a62e3f27053`; rerun the documented workflow after
any material prompt, model, scenario or camera change.

| Area | Current state | What remains before promotion |
| --- | --- | --- |
| Live DCM | Qwen/Llama runtime adapters, terminal chat, explicit approval and simulator-only autonomous modes are implemented behind typed Drone API actions. | Neither evaluated model meets the autonomous promotion threshold. |
| Episode integrity | Every live DCM session seals an episode truthfully on success, action failure, exception or interruption; strict replay verifies compact sensor/config hashes, native guardrails and deterministic replay output. | Physical-flight privacy review remains a later hardware gate; the schema is already shared and unit-verified. |
| Model comparison | Qwen3-4B Q5, Q4, Llama-3.2-3B Q4 and scripted baseline have versioned comparison reports with checksum, latency, VRAM/RAM, validity and guardrail results. Prompt v4 removed Q5 timeouts and guardrail rejections on the retained corpus, but only landed correctly in 7/10 terminal situations. | Grow the held-out mission corpus; do not select a winner from the current inadequate model results. |
| Phase 12 link faults | Simulator-only bidirectional MAVLink loss and fixed-latency cases ran headlessly and replayed. Loss aborted active work, refused stale commands, recovered and landed; latency completed nominally. | Continue the rest of the fixed/randomized scenario campaign. |
| Phase 12 battery/timeout | A 35% scenario SOC reaches the simulator-only API battery bridge and rejects Arm; a live DCM deadline records no action and replays. | Battery-discharge dynamics, native ArduPilot battery failsafe, and model-promotion evidence remain open. |
| Visual semantics | Grounding-DINO Tiny runs through the bounded `detect` tool. The calibrated downward RGB-D source passed a live depth assessment, and Qwen2-VL-2B Q4 provides bounded `inspect_scene` qualitative interpretation with no flight authority. | Physical depth calibration remains a hardware gate. |

Phase 11 now has closed-loop scoring for mission outcome, tool annotations,
recovery, action count/completion time and safety interventions. Phase 12 has
a reproducible campaign manifest and executable non-relaxable promotion gate.
They expose the current model failures; they do not hide them.

The authoritative promotion thresholds and exact Phase 12 fault episode IDs are
in [`architecture/PHASE-12-REGRESSION-POLICY.md`](../../architecture/PHASE-12-REGRESSION-POLICY.md).

## What is verified now

Re-verified 2026-09-19 after the corpus run: 63 Python unit tests, both C++
suites, the Phase 10 replay gate on every usable episode, and five
consecutive headless flights across scenario profiles.

- Phases 0–9 are reported complete in the project plan.
- The Phase 10 **simulation slice** records sealed episodes and replays the
  recorded actions through native C++ guardrails. Its unit gate and replay of
  `logs/episodes/20260919T194115_6626de1c0e21` passed on 2026-09-19.
- The first Phase 11 **observe-only wiring slice** is in
  `python/dcm/observe.py` and `scripts/observe-dcm`. It consumes a sealed episode,
  calls a mock runtime at pre-action points, strictly parses a narrow action
  schema, and writes a separate report. The mock always proposes `none`; it is
  not Qwen, a trained DCM, or evidence of mission success. On the stress
  episode it produced four valid mock proposals, refused one decision point as
  stale, and executed **zero actions**. The refused point is the one the
  episode records as `REASON_CODE_SAFETY_INTERVENTION`.
- The **model contract** is in `python/dcm/contract.py` behind explicit
  versions, with 36 unit tests. The **model artifacts** are downloaded and
  pinned; llama.cpp is built with CUDA at a pinned revision. No adapter
  connects them yet, so no model has proposed anything.
- Python unit tests and the existing Phase 8/9 C++ tests passed after this
  slice. No GUI or flight was launched for the observe-mode test.

Recheck the local baseline:

```bash
./scripts/test-phase10 logs/episodes/20260919T194115_6626de1c0e21
.venv/bin/python -m unittest discover -s tests/unit -p 'test_*.py' -v
ctest --test-dir build/phase8 --output-on-failure
./scripts/observe-dcm logs/episodes/20260919T194115_6626de1c0e21
```

The example episode is a **local ignored artifact** and will not exist on a
fresh clone. Use another sealed episode under `logs/episodes/` or generate one
with the documented simulation mission workflow. Observe reports are under
`logs/dcm/observe/` and are also local/ignored.

## Immediate implementation order

1. ~~**Review and stabilize the existing worktree.**~~ **Done 2026-09-19.**
   Phase 10 and the observe slice are committed. Phase 10's complete mission
   coverage, full planner/MAVLink trace, physical-flight data governance and
   full exit gate remain open; those hardware and data-policy items do not
   block offline Phase 11 work.
2. ~~**Make a provider-neutral model contract.**~~ **Done 2026-09-19.**
   `python/dcm/contract.py` holds the curated observation, the action table,
   the generated prompt, freshness limits and `RuntimeDescriptor`, behind
   versions `dcm-contract-v1`/`dcm-contract-v2-history`,
   `dcm-actions-v3-vision` and `dcm-prompt-v2`. `curate`
   cannot receive the recorded next action. 36 unit tests cover invalid JSON,
   unknown actions, unsafe arguments, stale data and runtime failure. See
   `docs/architecture/DCM-OBSERVE-V1.md`.
3. ~~**Connect the first local model in observe mode.**~~ **Done 2026-09-19.**
   `python/dcm/llama_runtime.py` runs the pinned Qwen3-4B Q5_K_M behind a
   wall-clock deadline that abandons the request and restarts the server.
   `./scripts/observe-dcm <episode> --runtime llama`. Read the measured
   behaviour in `docs/architecture/DCM-OBSERVE-V1.md` before trusting any
   number from it: the first decision is 3.5-6x steady state and timed out in
   one run of three, and at one decision point the model proposed climbing
   immediately after a safety abort where the flight landed. Add a replaceable llama.cpp-compatible
   adapter; pin and record model checksum, quantization, prompt, sampling
   settings and latency. Enforce a real process/network deadline, not merely
   the current post-return timeout check. Do not install OpenClaw or ZeptoClaw
   as a prerequisite.
4. ~~**Build the offline evaluation harness.**~~ **Done 2026-09-19.**
   `python/dcm/evaluate.py` and `./scripts/evaluate-dcm` replay a corpus with
   repeats and report invalid/timeout/error rates, agreement over comparable
   points, stale refusals, latency distributions and determinism.
   `./scripts/fly-episode-corpus` builds the corpus headlessly across scenario
   profiles. Points whose recorded action is outside `contract.ACTIONS` are
   reported as unscoreable rather than as model failures.

   What remains is the **campaign**, not the machinery: a frozen scenario set
   with held-out episodes, a deterministic no-LLM baseline, and at least two
   models compared. See `docs/architecture/DATA-AND-EVALUATION.md`. Compare proposals to the scripted
   baseline without treating that baseline as a perfect label. Report invalid
   actions, timeouts, model errors, safety-rule outcomes and latency. Keep eval
   episodes excluded from training exports.
5. ~~**Investigate the `land` result.**~~ **Done 2026-09-20.** The cause was
   the contract, not the model: the v1 observation never said what had already
   been done. Contract v2 (`--history`) adds the completed-action sequence and
   cut `land -> takeoff` from 18 to 1 while raising `land -> land` from 0 to 9,
   touching no other action.

   Three further variants were then run, each changing one thing. Mission
   elapsed time made it **worse** (3/9 correct landings down to 1/9) and is
   not recommended: the episodes record no target altitude or hover duration,
   so there is nothing for a bare time count to measure against. A directive
   ending-guidance prompt scored best but produced the only invalid output
   seen in this work, twice, and increased climbing after a safety abort. Q4
   scored higher than Q5 on every axis, contradicting the reasoning that
   selected Q5.

   **Do not act on any of those three.** They separate by two or three
   situations out of nine, which is not evidence. Only the history result is
   established, and only because its effect is large: dangerous climbs fell
   from 18 to 1.

6. **Re-fly the corpus with real instructions.** The mission field in ten of
   eleven episodes is a name (`takeoff_hover_land`), not something an operator
   typed. The scripted baseline beats Qwen 9/10 to 1/10 on landing, but Qwen
   lands correctly on the single episode that actually contains an
   instruction. The corpus cannot currently separate an incapable model from
   an uninstructed one. `./scripts/dcm-fly --mission "<text>"` produces
   episodes with real instructions; fly a varied set, then repeat the
   comparison.

7. **Grow the corpus before deciding anything else.** Nine distinct
   mission-ending decision situations cannot separate a 3/9 from a 5/9. This
   is now the binding constraint on every open question — default contract,
   quantization, prompt wording. `./scripts/fly-episode-corpus --repeat N`
   already does the work; it needs more varied missions and more failure
   cases, not new code.

8. **Only then add mission orchestration and controlled SITL modes.** Add
   persistent mission state, bounded reusable sequences and recovery logic.
   Progress from observe mode to explicit operator approval, then autonomous
   simulation behind the same Drone API, guardrails and safety supervisor. The
   model must never receive shell, raw MAVLink, motor or safety-policy access.
9. **Run the Phase 12 scenario campaign.** Freeze seeds, prompts, model and
   policy versions; compare models against the deterministic baseline across
   wind, obstacles, sensor dropouts, link faults and recovery. Hardware work
   remains a separate later gate.

## Needed from the owner

The user-selected VLM download command/artifact is needed before qualitative
visual interpretation can be implemented. Do not infer a model or download URL
on the owner's behalf. The Jetson module is confirmed as **AGX Orin
64GB** (2026-09-20). Its developer kit ships with 64 GB eMMC and no SSD, which
is enough for one deployed model but not for holding several artifacts during a
comparison, so a 512 GB M.2 2280 NVMe Gen4 x4 drive is recommended alongside
the plain kit; see `docs/architecture/DCM-MODEL-SELECTION.md`. Hardware work
remains gated behind Phase 13 and none of it is needed yet.
No Claw framework installation or hardware-flight approval is needed now.

## Boundaries and caveats

`python/dcm/observe.py` is offline only and imports neither the Drone API nor
MAVLink. Its initial action vocabulary is deliberately smaller than the Drone
API (`none`, `arm`, `takeoff`, `hold`, `return_home`, `land`). It checks response
shape, not the complete flight safety policy. A future live DCM must go through
the existing API and independent guardrails. The current timeout is measured
after the mock returns; an actual model adapter needs an enforceable deadline.
Neither Phase 10 nor Phase 11 is complete, and nothing here authorizes physical
autonomous flight.
