# Design decisions

Three rules the Icarus harness is built on. Each gives up something to gain something more useful.

## 1. The model proposes, fixed code decides

A language model can be slow, give a malformed answer, or be unavailable. So it never holds flight authority.

| Layer | Its part |
|---|---|
| Agent loop (DCM) | Sends only typed, high-level actions |
| Guardrails | Check each action |
| Mission executor | Flies each action with fixed rules |
| Safety supervisor | Can override any action |
| ArduPilot | Keeps stabilization and its own failsafes |

**Cost:** the model has less direct control.
**Gain:** any model can be swapped in, every decision can be audited, and the aircraft still has fixed responses when the
model or its program fails. Those responses, and their gaps, are in [Safety](SAFETY.md).

## 2. Same contracts in simulation and on an aircraft

Mission, safety, model, logging and evaluation code should depend on Icarus's own message types, not on Gazebo topics or
hardware libraries. Simulators and hardware plug in underneath as adapters. Gazebo and AirSim adapters exist; hardware sensor
adapters do not. The flight-controller link and its remaining hardware work are in
[MAVLink gateway](MAVLINK-GATEWAY.md#work-left-for-a-hardware-link).

**Cost:** adapter work comes early.
**Gain:** simulator tests exercise the same harness code, and there is no second software stack to build for an aircraft.

## 3. Scenarios are source, worlds are generated

Versioned JSON scenarios and the builders that turn them into worlds are committed. Generated worlds, scenario-specific
model copies and run logs are not. Each scenario states its seed (the number that fixes its random choices), its inputs and
its pass criteria.

**Cost:** worlds must be built before use.
**Gain:** reviews stay readable, no stale generated files, and anyone can rebuild a test world from source.

Scenarios: [simulation/scenarios](../../simulation/scenarios). Pass rules for a release: [release gates](RELEASE-GATES.md).
