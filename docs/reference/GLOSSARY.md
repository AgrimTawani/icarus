# Glossary

## The six that matter most

| Term | Meaning |
| --- | --- |
| Agentic harness | Everything around the AI model that turns it into a working pilot: tools, skills, perception, execution, recovery, receipts, recording and replay. Icarus is one. The model is a part you can swap |
| Agent loop | The cycle that flies a mission: the model picks one action, the harness runs it, the model sees the result and picks again |
| Tool | One action or question the model may ask for, such as `takeoff` or `detect`. Icarus has 23 |
| Skill | A tool that bundles many moves into one call, such as `survey_count` or `search_for_object` |
| Grounding | Tying words to the real world. The vision model finds where in an image the named object is; LiDAR or depth then measures its position |
| Receipt | The Drone API's record of what happened to one command. The agent sees it, and a claim of success is checked against it |

## All terms

| Term | Meaning |
| --- | --- |
| Action | One flight command the Drone API can run, such as `Takeoff` or `Orbit` |
| AGL | Above ground level. In Icarus missions, height above home |
| AGPL-3.0 | A software licence that requires sharing source code. YOLO's supplier uses it |
| AirSim | Simulator with realistic images, built on Unreal Engine |
| AirVLN | A set of city worlds for AirSim, for non-commercial research |
| Approval mode | `dcm-fly` asks you before each flight step |
| ArduPilot | Open-source autopilot. It keeps the drone stable and spins the motors |
| ArduCopter | ArduPilot for multi-rotor drones |
| Armed | Motors are allowed to spin |
| Authority | Who may control the drone right now |
| Body frame | Directions from the drone's view: forward, right, down |
| BRAKE | ArduPilot mode that stops quickly and holds |
| Catalogue | The list of tools the model may call |
| Chat-completions API | A common web format for asking an AI model. Icarus cloud mode uses it |
| CI | Continuous integration: checks run by GitHub on each change |
| Clearance | Distance to the nearest obstacle |
| Cloud runtime | The AI model runs on someone else's computer |
| Context length | How much text a model can hold at once |
| D435i | The depth camera being simulated, facing forward |
| DCM | Decision and Control Model: the Python agent loop plus the model it asks |
| Deadline | Time limit for one model decision |
| Drone API | C++ service `icarus-drone-api`. The one command path to flight control |
| EKF | Extended Kalman filter: ArduPilot's way of combining sensors into a position |
| Episode | The full record of one flight session |
| Gateway | The C++ code that talks MAVLink to ArduPilot |
| Gazebo | Physics simulator, the main test world |
| Geofence | The area the drone may not leave |
| GGUF | File format for local AI models |
| gRPC | The way Python talks to the Drone API |
| Guardrails | Checks that refuse unsafe commands before they run |
| GUIDED | ArduPilot mode that accepts position commands |
| Home | The point the drone returns to, set by the autopilot |
| Lease | Short permission to control the drone. It must be renewed, and losing it makes the drone stop and return |
| LiDAR | Laser distance sensor |
| llama.cpp | Program that runs AI models on your own computer |
| LLM | Large language model: the AI that reads the mission |
| Local planner | C++ code that finds a path around obstacles |
| Local runtime | The AI model runs on your computer |
| LOITER | ArduPilot mode that holds position, used with sticks |
| Manifest | File listing exact model files and checksums, or sealing an episode |
| MAVLink | Message format used by ArduPilot |
| Mission executor | C++ code that runs actions and tracks their progress |
| mmproj / projector | File that lets a language model read images |
| NED | North, east, down. Down is positive, so height is negative |
| Operator | The person giving missions |
| Orbit | Flying a circle around something |
| Pixhawk | A flight-controller board |
| Prefill | The model reading the prompt before it answers |
| Profile | A named simulator setup |
| Prompt cache | Keeping what the model already read, so it answers faster |
| Protobuf | The format of gRPC messages, in `proto/` |
| Quantization (Q4) | Making a model smaller by storing numbers less precisely |
| Radial error | How far the drone strayed from the ideal circle in an orbit |
| Registered target | An object already measured, with a `target_id` |
| RTL | Return to launch |
| Runtime | The code that runs the AI model |
| Safety supervisor | C++ code that watches flight and can brake, land or return |
| Scenario | World, wind, faults and seed for one simulator test |
| SDF | Gazebo's world and robot file format |
| SITL | Software in the loop: the real autopilot program running on your computer |
| Stale | Too old to trust |
| Standoff | Distance kept from an object's surface |
| State engine | C++ code that keeps the latest drone state |
| Survey | Flying over an area to count things |
| Target | The object a mission is about |
| Token | A piece of a word. Models measure text in tokens |
| Voice first | You speak the mission; the harness does the rest |
| VLM | Vision language model: answers questions about images |
| Waypoint | A saved place |
| YAML / JSON | Settings file formats |
| YOLO | Fast detector of 80 fixed kinds of object |
