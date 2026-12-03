# Research

Icarus is a harness: everything around an AI model that turns it into a working drone pilot. These pages measure the harness.

The main result: **a 4-billion-parameter model on a 6 GB laptop graphics card searches, measures, orbits and counts in simulation, with a typical decision of about 2 seconds.**

All numbers come from simulated flights, or replays of them, on one laptop (Ryzen 7 7435HS, 15.8 GB memory, RTX 4050 6 GB). Most missions were flown once, so each result shows its sample size.

| Term | Meaning |
| --- | --- |
| Decision | The model picks the next action |
| Replay | Saved decisions are sent to a model again, without flying |
| Cache | Text the model has already read and does not read again |
| Median | The middle value |

## Results at a glance

| Question | Result | Sample |
| --- | --- | --- |
| How fast is a decision? | Run medians 1.1 to 2.9 s | Final flights, 2026-11-06 |
| Where does mission time go? | Decisions 7 %, camera questions 21 %, rest is flying | 13 flights, 3,423 s |
| Find and orbit a house (AirSim) | 3 of 3 completed | 3 flights |
| Final Gazebo missions | 5 of 5 completed | 1 flight each |
| Orbit accuracy (Gazebo) | 0.14 m and 0.08 m radial error | 1 flight each |
| Yes/no camera questions | 69 of 72 correct | 24 pictures, 3 questions each |
| Another model path, same harness | 1 mission completed; 20 of 22 replayed decisions chose the same tool | 1 flight; 4 episodes |

Full tables, with the failures: [Evaluation](EVALUATION.md).

## Finding 1: a fixed prompt makes decisions fast

![Median decision time is 14.9 s before and about 2 s after; model time for the same five requests is 346 s before and 65 s after](../assets/diagrams/decision-speed.png)

The prompt is 8,000 to 9,000 tokens. About 6,800 of them list the tools. If that list changes, the model reads everything again. Icarus keeps the list fixed and only adds to the end of the conversation.

| Design choice | Measured effect | Sample |
| --- | --- | --- |
| Tool list never changes | Median 9.9 s to 2.1 s | One orbit mission, replayed |
| One loaded model for decisions and pictures | Next decision about 1.7 s, no reload | Recorded missions |
| Warm up with the real tool list | First decision about 8 s to 1–3 s | Recorded missions |
| All of these, same five spoken requests | Model time 346 s to 65 s (−81 %) | AirSim; one flight per side, except the house survey |

The five-request set includes one that got faster and worse: the car request took a different path and found no cars.

## Finding 2: one small model can fly and see

The same Qwen3.5-4B model picks actions and answers picture questions. Nothing is swapped in or out of memory.

| Setup | Correct, of 72 | Typical time per question |
| --- | --- | --- |
| Qwen3.5-4B, kept loaded, 256-token picture limit | 69 | 0.7–2.5 s |
| Qwen3.5-4B, kept loaded, full picture size | 68 | 0.8–1.4 s |
| Qwen2.5-VL-3B, loaded for each question | 66 | 3.9 s |

The accuracy differences are too small to rank the models. The speed difference is clear. Data: [labels](vision-bench/labels.json) and [results](vision-bench/resident_cpu256_results.json).

A camera answer never moves the drone by itself. LiDAR measures the target first.

## Finding 3: say it where the model chooses

After finding an object, the model should orbit it directly. The choice is fragile: 9 of 15 cases in one set of flights, 1 of 16 in the next. Four rewrites of the tool descriptions changed nothing. One clearer sentence in the **search result** gave 9 of 9 and 8 of 9 when orbit cases from those two sets were replayed.

| Text in the result | Next action after a search |
| --- | --- |
| Without the sentence | Orbit in 9 of 15 and 1 of 16 cases, in flight |
| "Seen by the camera, not measured yet: ..." | Orbit in 9 of 9 and 8 of 9 replayed cases |

The lesson for any agent: guide the model in the tool result, right before its next choice.

## Finding 4: check claims against receipts

A small model sometimes says "done" when a step failed. Icarus compares the claim with the tool results and sends unresolved failures back to the model. In the final flights, every mission with a failed step ended as `incomplete`, with the drone home.

## Finding 5: the model is replaceable

The cloud code ran on a model server on the same laptop. It passed the provider check, replayed 22 decisions with no errors, and completed one Gazebo mission.

![Timeline of five decisions and how the 247 second mission was spent](../assets/media/decision-time.png)

*Gazebo, one flight, local stand-in server: time for each decision and for the whole mission.*

This measures the harness, not a hosted service. No hosted service has been tested.

## What does not work yet

- Surveys stop at tall objects instead of going around: 0 of 2 at 20 m in the AirSim city.
- Tiny text changes flip choices. "3.0 m" instead of "2.9 m" once turned a survey into a search.
- A vague picture answer counts as "found", until LiDAR checks it.
- "Look around" may check one view.
- Success rates need more repeat flights.
- The test pictures are not in Git; labels and results are.

All limits: [project status](../reference/PROJECT-STATUS.md).

## Pages

| Page | Read it for |
| --- | --- |
| [Evaluation](EVALUATION.md) | Methods, full tables, failures, experiments |
| [Related work](RELATED-WORK.md) | Other drone and robot agents, and what Icarus takes from them |
| [Episodes and evaluation](../architecture/EPISODES-AND-EVALUATION.md) | How to record, replay and score |
