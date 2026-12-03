# Research

This page sums up what the project tested, what it found, and what is still unknown.

All results come from simulation on one laptop: Ryzen 7 7435HS, 15.8 GB memory, RTX 4050 with 6 GB. The main tests ran in October and November 2026. Most missions were flown **once**. Read those as examples, not success rates.

LLM means large language model, the AI that picks the next step. VLM means vision language model, the AI that answers questions about pictures. Laya is a decision library that was tested and rejected.

## Questions

1. Why did each decision take about 15 seconds?
2. Can one local model both decide and look at pictures?
3. Would another framework do better?
4. Did the speed work break anything?
5. Can the same loop use a cloud model?

## Methods

| Method | What it does | Limit |
| --- | --- | --- |
| Episode measurement | Reads saved times from real missions | Includes computer load |
| Decision replay | Sends saved decisions to a model again | Matching is not the same as being correct |
| Picture test | 24 hand-labelled frames, 3 questions each | Small set; only 1 frame has a car |
| Simulated flight | Full mission in Gazebo or AirSim | Mostly one run each |
| Reading other projects | Papers and code | Their numbers were not re-tested |

Tools are explained in [Episodes and evaluation](../architecture/EPISODES-AND-EVALUATION.md).

## Finding 1: decisions got much faster

```mermaid
xychart-beta
    title "Median decision time (seconds)"
    x-axis ["October 2026", "After changes"]
    y-axis "Seconds" 0 --> 16
    bar [14.9, 2]
```

*Before: 14.9 s (the goal note says 184 decisions in 30 episodes). After: about 2 s; run medians were 1.1 to 2.9 s in the final flights on 2026-11-06. The missions were not identical, so this compares two periods.*

The model was re-reading its whole prompt at each step. About 6,800 of 8,000 to 9,000 tokens were the tool list, and it kept changing.

| Change | Measured effect | Sample |
| --- | --- | --- |
| Keep the tool list fixed | Median 9.9 s to 2.1 s | **One** recorded orbit mission, replayed |
| Let the running model answer picture questions | Next decision about 1.7 s, no reload | Recorded missions |
| Warm up with the real tool list | First decision about 8 s to 1-3 s | Recorded missions |

Five AirSim missions with the same words:

```mermaid
xychart-beta
    title "Total model time, same five AirSim requests (seconds)"
    x-axis ["Before", "After"]
    y-axis "Seconds" 0 --> 360
    bar [346, 65]
```

*346 s to 65 s, down 81 %. Each request is one flight per side, except the house survey. The car request took a different path and found no cars, so it is faster but worse.*

Across 13 later flights, model decisions were 7 % of total time, camera questions 21 %, and the rest was flying. Many camera questions run while flying. More decision speed would now save little.

## Finding 2: one local model can also see

Each cell is correct answers out of 24 pictures.

| Setup | Building | Person | Car | Total of 72 | Typical time |
| --- | --- | --- | --- | --- | --- |
| Qwen2.5-VL-3B, loaded for each question | 23 | 22 | 21 | 66 | 3.9 s |
| Qwen3.5-4B, kept loaded, full picture size | 22 | 23 | 23 | 68 | 0.8-1.4 s |
| Qwen3.5-4B, 256-token picture limit | - | - | - | 69 | See report |

These differences are too small to claim better accuracy. Both made mistakes. Keeping the model loaded is clearly faster here.

Raw data: [vision-bench](vision-bench/labels.json).

## Finding 3: speed work caused three problems

An audit found them, and they were fixed.

| Problem | Evidence | Fix |
| --- | --- | --- |
| Pictures pushed the mission text out of the cache | 3 of 3 decisions after a survey took 10-11 s | Separate model slots; then 1.5-1.9 s |
| Model stopped choosing `orbit` after a search | Direct orbit: 9 of 15 before, 1 of 16 after | Clearer search result; replay gave 9 of 9 and 8 of 9 |
| 20 Hz position updates | 2 of 7 missions completed, against 5 of 6 at 5 Hz | Back to 5 Hz |

The 20 Hz result is **one run per mission**, with no cause found. It is a warning sign, not proof.

Four rewrites of tool descriptions did not fix the second problem. Changing the *result text* did. This is the clearest design lesson: put guidance where the model makes its next choice.

Final flights on 2026-11-06 used the same build and AC power:

| Simulator | Mission | Result |
| --- | --- | --- |
| AirSim | Find and orbit nearest house | 3 of 3 |
| AirSim | Count cars | 3 flights: 5 cars, 0 cars, stopped by safety |
| AirSim | Count houses at 20 m | 0 of 2 |
| AirSim | Count houses at 30 m | **1 flight**, 4 houses |
| AirSim | Surveillance loop | **1 flight**, completed |
| AirSim | Rotate, find, approach, orbit | **1 flight**, completed |
| Gazebo | Find and orbit building | **1 flight**, 0.14 m radial error |
| Gazebo | Rotate, find, approach, orbit | **1 flight**, 0.08 m radial error |
| Gazebo | Count people; colour condition; simple moves | **1 flight each**, completed |

Counts in AirSim have no independent truth.

## Finding 4: cloud path works with a local stand-in

The cloud code ran against a server on the same laptop, not a hosted service. It passed the provider check. It repeated the recorded tool in 20 of 22 decisions, so two differed. The model reported success on **one** Gazebo mission, with a median decision of 3.8 s and nine camera questions.

![Timeline of five decisions and how the 247 second mission was spent](../assets/media/decision-time.png)

*Gazebo, 18 November 2026, one flight, local stand-in server: time for each decision and for the whole mission.*

This says nothing about a hosted service's speed or limits. See [Cloud results](CLOUD-API-RESULTS.md).

## Rejected ideas

| Idea | Why rejected |
| --- | --- |
| Laya | Its picture reader said "yes" almost every time: it "saw" a building in all 3 pictures without one, people in 15 without any, and cars in 23 without any. Its text model chose the right tool 1 of 8 times. It did not fit beside the main model on the GPU |
| DSPy while flying | No speed gain, and it repeats work the loop already does |
| ZeroClaw | Offers nothing for prompt reuse or speed here |
| Tell the model to leave out default values | Output fell only 2 %; 10 of 170 decisions changed, some worse |
| Looser success check | Reported a failed survey as completed |
| Start the next step early | About 2 % possible saving, but acts before seeing the result |
| Choose a different tool list each step | Breaks the prompt cache |
| Shorter custom command language | Not shown to work with an untrained small model |
| 20 Hz position updates | See Finding 3 |

A fitted yes/no version of Laya was right on 7 of 8 pictures. That is too few to rely on, so it stays an idea. Laya is not in the system.

Training a small model on Icarus's own flights is the main unused idea. It has not been tried.

## Open problems

- Surveys do not route around tall objects.
- Small changes in text can change the model's choice. "3.0 m" instead of "2.9 m" once changed a survey into a search.
- Vague picture answers can count as "found".
- "Take a look around" may check only one view.
- A recovered failure can still be reported as incomplete.
- No hosted service has been tested.
- No real drone has been tested.
- Few repeat runs exist, so success rates are unknown.
- The test pictures are not in Git; only the labels and results are.

## Reports

| Report | Contents |
| --- | --- |
| [Goal](LAYA-DECISION-SPEED-GOAL.md) | Starting numbers and targets |
| [Speed results](LAYA-DECISION-SPEED-RESULTS.md) | Changes and flight times |
| [Audit](AUDIT-2026-11-06.md) | Three problems, fixes, final flights |
| [Handover](HANDOVER-2026-11-06.md) | How to repeat the tests, as of that date |
| [Laya findings](LAYA-FINDINGS.md) | Full Laya test |
| [Tool-calling frameworks](TOOL-CALLING-FRAMEWORKS.md) | DSPy, ZeroClaw and other methods |
| [Drone agent survey](UAV-AGENT-ARCHITECTURES.md) | Other projects, with a list of unverified claims |
| [Cloud results](CLOUD-API-RESULTS.md) | Local stand-in test |

Older reports are records from their dates. Two counts of the starting data differ: the goal note gives 184 decisions in 30 episodes; the framework note gives 480 decisions in 60 episodes. Both report a 14.9 s median.
