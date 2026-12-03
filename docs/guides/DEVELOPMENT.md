# Development guide

How to change Icarus safely. First read the [system overview](../architecture/README.md).

## Layout

| Folder | Contents |
| --- | --- |
| `python/dcm/` | Mission loop, tools, local model runtime |
| `python/model_runtime/` | Cloud runtime and the local/cloud switch |
| `python/perception/` | Camera models, object location |
| `cpp/` and `perception/` | Drone API, safety, MAVLink, LiDAR |
| `proto/icarus/v1/` | Messages between Python and C++ |
| `scripts/` | Commands you run |
| `tests/unit/` | Tests (C++ ones in `tests/unit/cpp/`) |

Full list: [Repository map](../reference/REPOSITORY-MAP.md).

## Set up and check

```bash
./scripts/bootstrap --profile dev
.venv/bin/python -m pytest -q tests/unit        # Python tests
.venv/bin/ruff check scripts tests python/dataset_tools python/dcm   # lint
./scripts/check-workspace --scope dev           # everything CI runs
```

`check-workspace` runs package checks, lint, Python tests, message generation, the C++ build and C++ tests.
`--scope simulation` (the default) adds model-file, plugin and pinned-source checks.

On 2026-11-18, 1,325 unit tests passed. **Unit tests do not fly.** A change to flight behaviour also needs a simulated
flight.

Without the ArduPilot source (the `dev` profile), CMake leaves out the Drone API and the C++ tests that need MAVLink.

## CI

CI means "continuous integration": checks GitHub runs by itself. See
[`ci.yml`](../../.github/workflows/ci.yml).

| Job | When | Does |
| --- | --- | --- |
| `portable-development-runtime` | Push, pull request | Clean Ubuntu 24.04: `bootstrap --profile dev`, then `check-workspace --scope dev` |
| `development-container` | Push, pull request | Builds and runs `containers/Dockerfile.dev` |
| `simulation-image` | Started by hand | Builds the full simulator image |

CI never flies a simulator. Reading the scripts suggests the hand-started image fails its last check, because
`bootstrap` does not download llama.cpp but the check requires it. This was not run.

## Work flow

1. Branch from `main`.
2. Write the test, then the code.
3. Run the checks above.
4. If flight behaviour changed, fly it ([Running the simulators](SIMULATION-OPERATIONS.md)) and keep the episode id.
5. Open a pull request. CI must pass.

Do not commit `logs/`, `output/`, `build/`, `third_party/`, model files or keys. Do not edit `third_party/`; put a
patch in `config/dependencies/patches/` or `simulation/patches/`.

## Add a model tool

A tool is one thing the model may call, such as `takeoff`. All are in
[`python/dcm/agent_tools.py`](../../python/dcm/agent_tools.py).

1. **Schema.** Add it to `FLIGHT`, `TARGET_FLIGHT`, `WORKFLOW_FLIGHT` or `SKILLS` (or the `SCHEMAS.update` block if it does not
   fly). Use `obj(...)` so unknown arguments are refused.
2. **Description.** Add one short entry to `DESCRIPTIONS`.
3. **Offer it.** Add the name to `AGENT_TOOLS`. Only names there reach the model.
4. **Run it.** Handle it in `ToolExecutor` in the same file. A skill made of several steps goes in
   [`skills.py`](../../python/dcm/skills.py).
5. **Prompt.** Change [`system.md`](../../config/dcm/prompts/system.md) only if the model needs a rule.
6. **Versions.** Raise `DIRECT_TOOL_VERSION` or `DIRECT_PROMPT_VERSION` in
   [`runtime_config.py`](../../python/dcm/runtime_config.py).
7. **Tests.** Add schema, refusal and run tests.

Rules:

- The tool list must not change during a mission. A change makes the local model re-read everything (about 9 s).
- Return a result that says what happened and what comes next. In testing, result text changed the model's
  choices; description edits did not.
- Replay recorded flights before and after with `scripts/autonomy/replay_decision_latency.py --current`. One changed
  sentence in the prompt changed about 6% of choices.
- Update the count of 23 tools in the [tool catalogue](../reference/TOOL-CATALOGUE.md).

## Add a flight action

An action is a command the Drone API runs. Needed only if existing actions cannot do the job.

1. Add the messages and the `ActionType` in [`action.proto`](../../proto/icarus/v1/action.proto), and the call in
   [`drone_api.proto`](../../proto/icarus/v1/drone_api.proto).
2. Run `./scripts/generate-proto`.
3. Add checks in [`guardrails.cpp`](../../cpp/guardrails/guardrails.cpp).
4. Add execution in [`action_executor.cpp`](../../cpp/mission_executor/action_executor.cpp).
5. Wire the call in [`drone_api_server.cpp`](../../cpp/drone_api/drone_api_server.cpp) and advertise it in
   [`capability_metadata.hpp`](../../cpp/drone_api/capability_metadata.hpp).
6. Build the request in [`actions.py`](../../python/dcm/actions.py), then add a model tool as above.
7. Add C++ tests and Python tests, then fly it.
8. Record it in episodes: [`episode.py`](../../python/dataset_tools/episode.py) lists action names.

The model must never send MAVLink itself. Every command goes through the guardrails. See
[ADR-0001](../architecture/ADR-0001-SAFETY-AUTHORITY.md).

## Documentation rules

- The code is right; documents follow it.
- Plain words, short sentences. Explain each short form the first time.
- Say what is not built and not tested.
- Never name a company that sells an AI API.
- Link to files, not line numbers.
- A result needs a date and an episode or report.
- Old documents go to `docs/archive/`; do not keep two current versions.
- Update [Project status](../reference/PROJECT-STATUS.md) when a result changes.
