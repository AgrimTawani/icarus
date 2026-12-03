# Roadmap

Each item is done when its test passes.

## Now

| Build | Why it matters | Done when |
| --- | --- | --- |
| **Speech input** | Completes voice to flight | A spoken mission starts a simulated flight |
| **Hosted AI test** | Opens the harness to larger models | The service check passes and both simulators complete their missions |
| **Smarter surveys** | Surveys stop at tall objects | The 20 m city survey completes by going around them |
| **Close the safety gaps** | Needed before any real flight | Each gap on the [safety page](architecture/SAFETY.md) has a fix and a test |

## Next

| Build | Why it matters | Done when |
| --- | --- | --- |
| **Train on recorded missions** | Makes small models steadier | The trained model beats the current one on the same recorded decisions |
| **Cloud-only install** | Runs without a graphics card | A fresh computer flies with no local model files |
| **Simple install** | Anyone can set it up | One command takes a fresh computer to a first flight |
| **New detector and a licence** | Lets others use Icarus | [Issue #1](https://github.com/AgrimTawani/icarus/issues/1) is closed |

## Then: real aircraft

1. Choose the drone.
2. Connect it on the bench with no propellers.
3. Add its camera and LiDAR.
4. Replace simulated values with measured ones.
5. Add a working pilot override, and get legal permission to fly.
6. Hover on a tether, then fly one simple mission.
