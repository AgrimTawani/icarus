# Roadmap

What comes next, as of 2026-12-03. There are no dates. An item is done only when its test passes.
Where things stand now: [Project status](reference/PROJECT-STATUS.md).

```mermaid
flowchart LR
  N["Now: simulation works"] --> H["Hosted service test"]
  N --> L["Licence and detector"]
  N --> S["Surveys go around obstacles"]
  H --> P["Later: physical drone"]
  L --> P
  S --> P
```

## Next

### 1. Test with a real hosted AI service

**Why:** cloud is the default, but only a stand-in server on the same laptop has been used.

| Step | Done when |
| --- | --- |
| Run `check_cloud_provider.py` | Exit code 0, nothing skipped |
| Check how the service reports image boxes | Boxes land on the right object |
| Replay the 170 decisions recorded on 2026-11-06 | Results and times written down |
| Fly the Gazebo and AirSim mission sets | Outcomes compared with the local model |

**Waiting for:** API keys. Results go in [Cloud API results](research/CLOUD-API-RESULTS.md).

### 2. Choose a licence and replace the detector

**Why:** there is no licence, so nobody may reuse the code. YOLO (Ultralytics) is AGPL-3.0, which clashes with the
licence proposed in [issue #1](https://github.com/AgrimTawani/icarus/issues/1). No licence has been chosen.

| Step | Done when |
| --- | --- |
| Pick a detector with a freer licence | It matches YOLO on recorded frames |
| Replace it in `python/perception/` | Ultralytics is gone from `requirements/ml.txt` |
| Add a `LICENSE` file | Issue #1 is closed |

### 3. Make surveys go around obstacles

**Why:** at 20 m in the AirSim city, surveys stopped for a tall object in 2 of 2 runs.

| Step | Done when |
| --- | --- |
| Plan survey lanes around or above obstacles | Works with the current safety limits unchanged |
| Let a retry fit inside the distance limit | Retry is not refused as too far |
| Fly the 20 m survey | Completes, and the count matches the scene |

### Smaller fixes

| Fix | Why |
| --- | --- |
| Make model paths work for any user | They contain `/home/agrim` |
| Fix `bootstrap --profile simulation` check and rerun | See [Troubleshooting](guides/TROUBLESHOOTING.md) |
| Offer a cloud-only install | Camera setup still needs the local model |
| Fix or remove `test-phase12-dcm-timeout` and `run-golden-run` | They use removed features |

## Later

| Idea | State |
| --- | --- |
| Train the small model on recorded flights | Not started. Expected to make its choices steadier |
| Turn-and-describe tool | Not started |
| Custom Icarus7 drone in AirSim | Source exists; no runnable world |

## Physical drone: not started

Nothing in Icarus is approved for real flight. Before any real flight, at least these are needed:

- A flight-controller board connected and tested with propellers off
- Every simulated number (weight, sensors, braking) replaced with measurements
- A real camera and LiDAR driver
- Safety limits checked on that drone
- A human pilot with a working override
- Legal permission to fly

No step in this list has begun. The `hardware-bench` and `hardware-flight` profile names are only placeholders.
