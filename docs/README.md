# Icarus documentation

New here? Read these in order:

1. [Project README](../README.md): what Icarus is.
2. [Architecture](architecture/README.md): the whole system on one page.
3. [Getting started](guides/GETTING-STARTED.md): run your first simulated mission.
4. [Mission guide](guides/MISSION-GUIDE.md): what you can ask for.

Don't know a word? Check the [glossary](reference/GLOSSARY.md).

```mermaid
flowchart LR
    S["New to Icarus"] --> A["Understand it<br/>Architecture"]
    S --> R["Run it<br/>Guides"]
    S --> L["Look something up<br/>Reference"]
    S --> E["See the evidence<br/>Research"]
```

## Understand it

| Page | What it explains |
| --- | --- |
| [Overview](architecture/README.md) | Every layer and how they connect |
| [DCM](architecture/DCM.md) | How a mission becomes one step at a time |
| [Models](architecture/MODELS.md) | Local and cloud AI |
| [Perception](architecture/PERCEPTION.md) | How the drone sees and measures |
| [Drone API](architecture/DRONE-API.md) | Requests, checks and actions |
| [MAVLink gateway](architecture/MAVLINK-GATEWAY.md) | How commands reach the autopilot |
| [Flight control](architecture/FLIGHT-CONTROL.md) | How ArduPilot drives the motors |
| [Safety](architecture/SAFETY.md) | What can stop the drone, and known gaps |
| [Episodes and evaluation](architecture/EPISODES-AND-EVALUATION.md) | How missions are recorded and checked |
| [Simulation](simulation/README.md) | How Gazebo and AirSim connect |

## Run it

| Guide | Use it to |
| --- | --- |
| [Getting started](guides/GETTING-STARTED.md) | Set up a new computer |
| [Model setup](guides/MODEL-SETUP.md) | Connect a local or cloud model |
| [Mission guide](guides/MISSION-GUIDE.md) | Write good missions |
| [Simulation operations](guides/SIMULATION-OPERATIONS.md) | Start, watch and stop the simulators |
| [Development](guides/DEVELOPMENT.md) | Change and test the code |
| [Troubleshooting](guides/TROUBLESHOOTING.md) | Fix common problems |

## Look something up

| Page | Contents |
| --- | --- |
| [Project status](reference/PROJECT-STATUS.md) | What works and what does not |
| [Roadmap](ROADMAP.md) and [goal](GOAL.md) | What comes next, and why |
| [Tool catalogue](reference/TOOL-CATALOGUE.md) | Every action the AI can choose |
| [Configuration](reference/CONFIGURATION.md) | Settings, variables and flags |
| [Glossary](reference/GLOSSARY.md) | Words explained |
| [Repository map](reference/REPOSITORY-MAP.md) | Where the code is |
| [Dependencies](reference/DEPENDENCIES.md) and [third-party software](reference/THIRD-PARTY.md) | What Icarus uses |

## More detail

- **Design decisions:** [who has authority](architecture/ADR-0001-SAFETY-AUTHORITY.md), [simulation and real drones](architecture/ADR-0002-SIMULATION-REAL-PARITY.md), [repeatable tests](architecture/ADR-0003-REPRODUCIBLE-SCENARIOS.md)
- **Simulators:** [AirSim](architecture/AIRSIM-SIMULATION.md), [Icarus7 in AirSim](simulation/AIRSIM-ICARUS7-READINESS.md), [Gazebo sensors](simulation/GAZEBO-HARDWARE-FIDELITY.md), [coordinates](simulation/COORDINATE-FRAMES.md), [flight model](simulation/COMPACT-FLIGHT.md)
- **Drone hardware design:** [parts list](vehicle/MARK4-V2-BOM.md), [3D model review](vehicle/AKSHU-STL-ASSESSMENT.md), [packaging](vehicle/AKSHU-CUSTOM-PACKAGING.md)
- **Dated test reports:** [Drone API](simulation/PHASE-8-ACCEPTANCE.md), [obstacle avoidance](simulation/PHASE-9-ACCEPTANCE.md), [recording](simulation/PHASE-10-EPISODES.md), [release rules](architecture/PHASE-12-REGRESSION-POLICY.md)
- **Research:** [summary and reports](research/README.md)
- **Images:** [sources and credits](assets/media/README.md)
- **Old documents:** [archive](archive/README.md), kept as history only

## If two documents disagree

The code and its tests win, then [project status](reference/PROJECT-STATUS.md). Archived pages never win.

Check every link after an edit:

```bash
./scripts/check-docs
```
