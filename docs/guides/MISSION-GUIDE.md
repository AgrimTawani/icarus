# Mission guide

Say what you want in plain English. Icarus turns it into a mission and flies it.

> "Go up to about 5 meters, look around until you find a building, fly around it once keeping the camera pointed at it,
> and come back and land."

The agent picks one step, sees the result, then picks the next. You give the goal. It works out the route.

## Say a good mission

| Do | Example |
| --- | --- |
| Name one target | "the nearest house", "the red car" |
| Give numbers and units | "climb to 5 meters", "orbit at 6 meters", "at 2 meters per second" |
| Say the order | "take off, then face east, then land" |
| Say how to search | "turn clockwise in 30 degree steps" |
| Give size and height for counting | "a 60 by 60 meter area from 30 meters up" |
| Say how to end | "come home and land" |

Leave a number out and Icarus uses its default:

| Thing | Default |
| --- | --- |
| Takeoff height | 3 m |
| Distance from an object | 5 m |
| Height above an object when flying over it | 3 m |
| Ground speed | 3 m/s |
| Turn speed | 30 degrees per second |
| Survey area | 60 m square |
| Survey height (from the model's instructions) | 20 m |

Source: [`default_policy.json`](../../config/dcm/default_policy.json).

Ask for a mission inside these limits:

| Limit | Value |
| --- | --- |
| Height | 30 m |
| Distance from home | 100 m |
| Speed | 5 m/s across, 2.5 m/s up, 1.5 m/s down |
| Battery needed to take off | 50% |
| Closest to an obstacle while moving | 2 m |

Source: [`config/safety/v1.yaml`](../../config/safety/v1.yaml). How they are enforced: [Safety](../architecture/SAFETY.md).

## What you can ask for

These missions were flown in simulation with the local model. Some wording is shortened.

| World | Say | Result |
| --- | --- | --- |
| Gazebo | "Go to about 5 m, look around for a building, fly around it once facing it, come back, land" | Completed. Orbit within 0.14 m of its circle |
| Gazebo | "Rotate at 30 degrees a second until you see a building, go to 5 m from it, orbit facing it" | Completed. Within 0.08 m |
| Gazebo | "Climb to 4 m. If there are people, say how many, else come down" | Completed. Found 4 people |
| Gazebo | "At 3 m look north. If there is a grey building fly a 2 by 1 m rectangle, else wait. Go home" | Completed |
| Gazebo | "Go up 3 m, face east, wait 5 s, land" | Completed |
| Gazebo | "Hop up, look around, tell me what you see, land" | Completed, but looked one way only |
| AirSim city | "Take off to 10 m, find the nearest house, orbit at 6 m facing it, return, land" | 3 of 3 completed |
| AirSim city | "Do a surveillance loop around the closest house" | Completed after a climb and one retry |
| AirSim city | "Rotate until you find the house, approach to 5 m, orbit" | Completed |
| AirSim city | "Count houses in 60 by 60 m from 30 m" | Completed. 4 houses |
| AirSim city | Same count from 20 m | 0 of 2: stopped for a tall object |
| AirSim city | "Search the area and count cars" | 1 of 3 counted cars (5). One turned in place and said 0. One aborted |
| AirSim city | "Fly a circle of 15 m radius around launch at 12 m, 2 m/s" | Completed. Within 0.30 m |

Methods and full results: [Evaluation](../research/EVALUATION.md).

## Pass a mission in today

Speech input is the next build. Until it is wired, the words reach Icarus as text. From there on the path is the same.
Start the simulator and the Drone API first ([Getting started](GETTING-STARTED.md)).

```bash
./scripts/dcm-fly --runtime local
./scripts/dcm-fly --runtime local --mission "Go up 3 m, face east, wait 5 s, land"
```

Without `--mission` you get a `mission>` prompt. With it, one mission runs and the program exits. Use the prompt for a
mission that may need to ask you a question.

## Take over at any time

These act at once, even while the model is thinking:

| Command | Drone does |
| --- | --- |
| `/hold` or `/stop` (also `hold`, `stop`) | Stops and holds position |
| `/land` (also `land`, `land now`) | Lands here |
| `/rtl` or `/abort` (also `rtl`, `abort`, `return home`, `return to home`, `go home`) | Returns home and lands |

Each one ends the mission. Other text given during a flight is ignored.

At the `mission>` prompt:

| Command | Does |
| --- | --- |
| `/state` | Prints the drone's state |
| `/prompts on` or `off` | Shows what is sent to the model |
| `/mode approval` | Asks you `[y/N]` before each flight step |
| `/mode autonomous` | Runs without asking (default) |
| `/quit` | Ends the session. A flying drone returns home first |

When the model asks a question you see `clarification>`. Answer it, or enter `cancel`.

## Outcomes

| Outcome | Meaning |
| --- | --- |
| `completed` | The model reports every step done. Icarus checks that claim once against the step results |
| `incomplete` | Something failed or stopped. The message says what |
| `rejected` | The model declined the request |
| `cancelled` | You stopped it |
| `awaiting_user` | It needs an answer |

A mission also stops after 3 failed calls in a row, the same failed call 3 times, or 64 decisions.

| Exit code | Meaning |
| --- | --- |
| 0 | Completed |
| 1 | Cloud settings missing, or a crash |
| 2 | Any other outcome, or a failed recovery |
| 130 | Ctrl+C |

## Before you ask

| Request | What to know |
| --- | --- |
| Survey a wide area | Pick a height above the tallest object. Survey paths do not go around obstacles |
| "Look around and describe everything" | Ask for each turn. One "look around" checks one view |
| "Go to the north gate" | Add a [waypoint file](../reference/CONFIGURATION.md#waypoint-file) or give coordinates |
| Find a building or tree | Use a described search. YOLO knows 80 fixed kinds and neither is one of them |
| Tilt or zoom a camera | Cameras are fixed. Turn or climb instead |
| Follow a moving object, use several drones, drop a payload | Not available |

The small local model can choose different steps for the same words. Run a mission several times before you judge it.
All limits: [Project status](../reference/PROJECT-STATUS.md#limits).
