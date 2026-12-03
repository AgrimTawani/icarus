# Troubleshooting

Find your symptom, check the cause, try the fix. Start with these four checks:

```bash
cat /sys/class/power_supply/A*/online        # 1 = plugged in
ss -ltnup | grep -E '5760|9002|50051|41451'  # which ports are busy
ls -l logs/simulation/*active_session.json   # which simulator thinks it is running
nvidia-smi                                   # is the graphics card free?
```

## Installing

| Symptom | Cause | Fix |
| --- | --- | --- |
| `Icarus bootstrap supports Ubuntu 24.04 (Noble) only` | Other system | Use Ubuntu 24.04 |
| `Missing checkout: .../third_party/llama.cpp` at the end of `bootstrap --profile simulation` | That profile does not download llama.cpp, but the check needs it | Run `./scripts/setup-model-runtime --runtime-only`, then `./scripts/check-workspace --scope simulation` |
| `bootstrap --profile simulation` stops silently on a second run | It refuses a changed checkout, and it changed `third_party/ardupilot_gazebo` itself (the battery patch) | Do not rerun it. To reinstall, move that folder away first |
| `nvidia-smi not found` | No NVIDIA driver | Install the driver. Local models need it |
| `hf CLI missing` | AI packages not installed | `./scripts/bootstrap --profile ml` |
| `Missing .venv` | Python environment not made | `./scripts/bootstrap --profile dev` |

## Starting a simulator

| Symptom | Cause | Fix |
| --- | --- | --- |
| `Address already in use` | Port 5760, 9002 or 14562 is taken, often by the other simulator | Stop it: Ctrl+C in its terminal, or `./scripts/stop-airsim` |
| `Another compact launcher is active` | A second Gazebo launch | Stop the first one |
| `Missing dependency: ...` | Something was not built | `./scripts/check-workspace --scope simulation` tells you what |
| `No desktop display; omit --gui` | No screen available | Leave out `--gui` |
| Simulator never reaches `SIMULATOR READY` | GPS or position estimate not ready in 120 s | Check power; try `--navigation-ready-timeout 300` |
| `AirVLN scene env_N is not found` | Cities not installed | `./scripts/fetch-airvln-environments` |
| `edge-vision` fails on missing people files | Person models not installed | `./scripts/setup-edge-vision-runtime` |
| `wind_limit_reject` does not start | Correct: wind is over the limit | Nothing to fix |

## Starting the Drone API

| Symptom | Cause | Fix |
| --- | --- | --- |
| `No active simulator` | Simulator not running | Start it first |
| `Active simulator is not ready` | Started too early | Wait for `SIMULATOR READY` |
| `Simulator session is stale` / `AirSim session has stale ...` | The simulator died but its session file stayed | Start the simulator again. For AirSim run `./scripts/stop-airsim` first |
| `Drone API port 50051 is already in use` | An old Drone API is running | Ctrl+C in its terminal. `ss -ltnp \| grep 50051` shows which process |
| `edge-vision requires ./scripts/start-sim --profile edge-vision` | World and profile differ | Use the same profile for both |
| `Simulator session ended; stopping the owned Drone API` | You stopped the simulator | Restart both |

## Starting dcm-fly

| Symptom | Cause | Fix |
| --- | --- | --- |
| `ICARUS_LLM_BASE_URL is not set; use --runtime local to fly offline` | Cloud is the default and has no settings | Set the variables ([Model setup](MODEL-SETUP.md)) or add `--runtime local` |
| `... must be an https:// URL` | Plain `http://` to another computer | Use `https://` |
| `rejected the API key` | Wrong key | Check `ICARUS_LLM_API_KEY` |
| `model artifact missing` | Wrong path in the manifest (often `/home/agrim`) | Make your own copy, pass `--manifest` |
| `model artifact checksum mismatch` | File is damaged or different | Download it again. Do not edit the checksum to hide it |
| `No such file ... models/edge/MANIFEST.json` | Camera models not set up | `./scripts/setup-edge-vision-runtime` |
| `edge manifest missing roles` / `pinned detector ...` | Camera list incomplete | Run `./scripts/setup-edge-vision-runtime` again |
| Very slow or out of memory | Other programs use the graphics card | Close them; check `nvidia-smi` |
| Provider check exits 3 | Test images are not in Git, so checks were skipped | Use `--frames-dir`. Code 3 is not a pass |

## In flight

| Symptom | Cause | Fix |
| --- | --- | --- |
| Many aborts, stale sensor messages, long pauses | **Laptop on battery** | Plug it in. Restart the simulator. Ignore results made on battery |
| `ABORTED_BY_SAFETY` | Something was too close, or data was too old. The safety layer braked the drone | This is correct behaviour. Fly higher or farther away, or add distance |
| Survey stops at 20 m in the AirSim city | Survey path does not go around tall objects | Survey from 30 m, or choose a clearer area |
| Takeoff itself aborts after failed missions | The drone is parked next to an obstacle | Restart the simulator |
| Takeoff or arm refused: battery | Below 50% | Restart the simulator for a full battery |
| Refused: too far or too high | Over 100 m from home or 30 m up | Ask for less |
| `Unknown tool` / `INVALID_ARGUMENT` | The model made a bad call | It retries. After 3 in a row the mission stops |
| `VIEWPOINT_REQUIRED` | This view cannot settle the question | Say how to search, for example "turn clockwise" |
| Object seen but cannot be measured | Out of LiDAR view, or too far | Ask to go closer or lower |
| `Finish check: completed claimed with unresolved ...` | The model claimed success although a step failed | Expected. The outcome after it counts |
| `incomplete` although it looked fine | A failed step was fixed by a different tool | Known. Read the message |
| Same mission, different result | The small model is sensitive to tiny changes | Repeat it a few times |
| Text typed in flight does nothing | Only safety commands work then | Use `/hold`, `/land`, `/rtl` |
| Cloud call fails in flight | Network or service problem | Mission ends `incomplete` and the drone holds. Nothing switches to the local model |

## Cameras and control

| Symptom | Cause | Fix |
| --- | --- | --- |
| `view-camera` shows STALE | No simulator, or different port | Match `--port` with `--video-port` |
| No video on another computer | Firewall | Open UDP 5600 and 5601 there |
| Keys do nothing in `manual-control` | Window not focused | Use `--hud` and click it |
| Two programs fight for the drone | Two control programs | Run only one |

## Clean up after a crash

1. Ctrl+C in every Icarus terminal, newest first.
2. `./scripts/stop-airsim` if AirSim was used.
3. Run the port check at the top. If ports are still busy, find the process with `ss -ltnup` and stop only that one.
4. Start again from the simulator.

## Where to look

| File | Holds |
| --- | --- |
| `logs/simulation/<run>/` | Simulator and ArduPilot logs |
| `logs/episodes/<id>/events.jsonl` | Every decision, step and result |
| `logs/model-runtime/` | Model setup logs |

Still stuck? Known problems: [Project status](../reference/PROJECT-STATUS.md).
