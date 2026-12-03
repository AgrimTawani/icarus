# Vision

**Anyone should be able to speak to a drone and have it carry out the mission.**

Icarus is the voice-first agentic harness that makes this possible. It sits between any AI model and the drone.

## The problem

- Drones need skilled pilots or fixed plans.
- Fixed plans break when the scene changes.
- AI models can reason, but they can't see, measure or control a drone alone.

## What we are building

| Principle | Meaning |
| --- | --- |
| **Voice first** | You state the goal. You don't plan the flight. |
| **Agent in the loop** | The AI decides during the mission, not just before it. |
| **Grounded in measurement** | The AI spots a target. Sensors decide where it is. |
| **Any model** | Models improve fast, so the harness must let you swap them. |
| **Yours to run** | It can run on your own machine, with no network. |
| **One path to the motors** | Every action goes through the same control path. |
| **Proof over demos** | Every mission is recorded, replayed and scored. |

## Where it goes

1. **Simulation:** prove the harness on many missions. *This is where we are.*
2. **Real aircraft:** the same harness on a real drone.
3. **Better with use:** train models on recorded missions.

## What success looks like

- One spoken sentence starts the mission.
- The same mission runs in simulation and on a real aircraft.
- Changing the AI model is a setting, not a rewrite.
- Every result can be repeated and checked.

See the [roadmap](ROADMAP.md) and [status](reference/PROJECT-STATUS.md).
