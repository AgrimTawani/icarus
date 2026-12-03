# Evaluation

This page shows how Icarus is tested and what happened, including what failed. Every run is simulated, on the laptop named in [Research](README.md).

## Methods

| Method | What it does | Keep in mind |
| --- | --- | --- |
| Simulated flight | Full mission in Gazebo or AirSim | Mostly one run each |
| Replay | Sends saved decisions to a model again | The same choice is not proof of a right choice |
| Picture test | 24 hand-labelled pictures, 3 questions each | Small; one picture has a car |
| Episode reading | Reads times from saved missions | Includes computer load |

Tools: [episode_latency.py](../../scripts/autonomy/episode_latency.py) reads times, [replay_decision_latency.py](../../scripts/autonomy/replay_decision_latency.py) replays, [check_cloud_provider.py](../../scripts/autonomy/check_cloud_provider.py) checks a model server.

The outcome of a mission is the model's own report, checked against the tool results. AirSim has no known correct counts.

## Final flights

2026-11-06, local Qwen3.5-4B, one build, AC power. The car flight that counted 0 ran before the empty-search text below was added.

| Simulator | Mission | Result |
| --- | --- | --- |
| AirSim | Find the nearest house and orbit it at 6 m | 3 of 3 completed (5, 5 and 7 decisions) |
| AirSim | Surveillance loop around the closest house | 1 flight, completed; orbit retried after a climb |
| AirSim | Rotate, detect, approach to 5 m, orbit | 1 flight, completed |
| AirSim | Search the area for cars | 3 flights: 5 cars; 0 cars (turned in place); stopped for clearance |
| AirSim | Count houses in 60×60 m, at 20 m | **0 of 2**; stopped for a tall object. A third flight finished its route but was cut off by the test tool |
| AirSim | Count houses, at 30 m | 1 flight, completed, 4 houses |
| Gazebo | Find a building and fly around it | 1 flight, completed, 5 decisions, 0.14 m radial error |
| Gazebo | Rotate, detect, approach, orbit | 1 flight, completed, 0.08 m radial error |
| Gazebo | Count people; colour condition; simple moves | 1 flight each, all completed |

Median decision: 1.1 to 2.9 s. Every mission with a failed step ended `incomplete`, with the drone home.

## Time

13 flights on 2026-11-06, 3,423 s in total:

| Part | Time | Share |
| --- | --- | --- |
| Model decisions | 223 s | 7 % |
| Camera questions | About 704 s | 21 %, mostly while flying |
| Flying and the rest | The remainder | |

One decision (median 2.2 s) is 1.8 s of writing the action and 0.26 s of reading. The model reads a median of 145 new tokens; the other 8,000 or more come from the cache. The first prompt is 8,399 tokens.

More decision speed saves at most a few percent of a mission.

### Same requests, before and after

AirSim city, same words, decision time added up:

| Request | Before | After | After: result |
| --- | ---: | ---: | --- |
| Orbit the nearest house at 6 m | 81.3 s | 15.7 s | Completed |
| Count cars | 44.9 s | 6.7 s | Turned in place; 0 cars, against 3 found before |
| Surveillance loop | 143.0 s | 18.1 s | Completed after a safety stop and climb |
| Count houses, 60×60 m | 53.3 s | 16.9 and 16.2 s | Completed 2 of 2 in that run; 8 houses (7 before) |
| 15 m circle around launch | 23.5 s | 7.4 s | Completed, 0.30 m radial error |

Total: 346 s before, 65 s after, down 81 %. The "before" median of 14.9 s is from logged flights of 23–24 October 2026 (184 decisions in 30 episodes; a wider set of 480 decisions in 60 episodes gives the same). The two sets are different flights, so compare the periods, not single decisions. AirSim flights in this table were not confirmed to be on AC power, and battery power slows the simulator. The house survey failed 2 of 2 before picture work was given lower priority on the processor.

## Design choices that were tested

| Choice | Test | Result |
| --- | --- | --- |
| Mission and camera use separate memory slots | Memory over 33 flights; decision after a survey | 2.5–3.7 GiB steady; 1.5–1.9 s. With one slot: 10–11 s, 3 of 3 |
| Search result says "seen, not measured yet" | Next action after a search | Orbit in 9 of 9 and 8 of 9 replays. Without, in flight: 9 of 15 and 1 of 16 |
| Same change, "go close, then orbit" | Does it still approach first? | 7 of 7 |
| Empty search says it has not counted | 2 count requests; 12 find-and-orbit requests | 2 of 2 go to a survey; 0 of 12 pushed into one |
| Position updates at 5 Hz, not 20 Hz | Seven AirSim missions, one run each | 5 of 6 finished missions completed at 5 Hz; 2 of 7 at 20 Hz. No cause found |
| Finish claim is checked against receipts | Four missions with failed surveys | All four ended `incomplete` or stopped |

The 5 Hz result is a warning sign from single runs, not proof.

## Picture questions

24 pictures from AirSim and Gazebo. Correct answers of 24, and the median time:

| Setup | Building | Person | Car | Median time |
| --- | --- | --- | --- | --- |
| Qwen2.5-VL-3B, loaded per question | 23 | 22 | 21 | 3.9 s |
| Qwen3.5-4B, loaded, full size | 22 | 23 | 23 | 0.8–1.4 s |
| Qwen3.5-4B, loaded, 256-token limit | 22 | 24 | 23 | 0.7–2.5 s |

Qwen3.5 gives boxes as 0–1000 coordinates whatever the prompt asks, so the harness expects them.

## Cloud path

The cloud code ran against a stand-in: a model server on the same laptop with Qwen3.5-4B. This tests the client, tool calls, pictures and records. It does not measure a hosted service. No hosted service has been tested.

**Provider check** (2026-11-18): passed.

```
PASS provider_reachable  2 ms
PASS catalogue_takeoff  3383 ms  tokens prompt=8345 cached=8341 out=74  arm {} (23 tools)
PASS validate_call  0 ms
PASS condition_true  1350 ms  f02: found=True expected=True
PASS condition_false  769 ms  f00: found=False expected=False
PASS pixel_box  1152 ms  f02: present=True box=[69.12, 28.08, 470.4, 359.64] image=640x360
RESULT PASS
```

A disarmed drone answers "take off" with `arm`. The check accepts `arm` or `takeoff`.

**Replay**, 4 episodes of 2026-11-06, 22 decisions:

| Measure | Result |
| --- | --- |
| Errors | 0 |
| Same tool as recorded | 20 of 22 |
| Same tool and arguments | 10 of 17 steps that were not `finish` |
| Median decision after the first | 2.2 s |

One difference is known: a survey mission chose `survey_count` again where the recording went home. The output that would explain the other was not kept.

**Flight**, Gazebo, 2026-11-18, one run: "Go up to about 5 meters, look around until you find a building, then fly around it once keeping the camera pointed at it, and come back and land."

| Measure | Result |
| --- | --- |
| Outcome (the model's report) | Completed in 5 decisions |
| Orbit | 360.3°, 0.12 m largest radial error, 1.9° heading error |
| Median decision | 3.8 s |
| Camera questions | 9, median 3.4 s |
| Prompt read from cache after the first decision | 97–99 % |
| Episode | `20261118T042512_11db69c9e184`; host and model recorded, key not stored |

Next checks: a hosted service with a vision model, the 170 recorded decisions, and both simulators.

## Tried and not used

| Idea | Why not |
| --- | --- |
| Tell the model to leave out default values | Output fell 2 %; 10 of 170 decisions changed, some worse |
| Looser success check | Let a failed survey be reported as completed |
| Start the next action while the model still writes | About 2 % of mission time, and it acts before seeing the result |
| Change the tool list at each step | Empties the cache |
| Shorter custom command language | Leaves the format the model was trained on |
| A different runtime loop from another agent library | No speed gain; repeats what the loop already does |
| Speculative decoding | This model server build ignores the extra prediction layer |

## Open problems

- Surveys do not route around tall objects; the retry is refused as too far from home.
- Choices flip on small state changes. One-sentence prompt edits change about 6 % of recorded decisions, so prompt edits need a replay.
- A recovered failure can still end `incomplete`.
- "Take a look around" checks one view.
- A hedged picture answer counts as found; LiDAR must confirm it before the drone acts.
- Repeat runs are few.
