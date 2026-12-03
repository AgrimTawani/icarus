# Glossary

| Term | Meaning |
| --- | --- |
| Action | One flight command the Drone API can run, such as `Takeoff` or `Orbit` |
| ADR | Architecture Decision Record. A short note on why something was designed a certain way |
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
| DCM | Decision and Control Model: the Python mission loop plus the model it asks |
| Deadline | Time limit for one model decision |
| Drone API | C++ service `icarus-drone-api`. The only door to flight control |
| EKF | Extended Kalman filter: ArduPilot's way of combining sensors into a position |
| Episode | The full record of one flight session |
| Gateway | The C++ code that talks MAVLink to ArduPilot |
| Gazebo | Physics simulator, the main test world |
| Geofence | The area the drone may not leave |
| GGUF | File format for local AI models |
| Grounding | Finding where in an image a described object is |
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
| Phase N | A numbered step of the project's early plan. It survives in names such as `test-phase9` |
| Pixhawk | A real flight-controller board. Not used yet |
| Prefill | The model reading the prompt before it answers |
| Profile | A named simulator setup |
| Prompt cache | Keeping what the model already read, so it answers faster |
| Protobuf | The format of gRPC messages, in `proto/` |
| Quantization (Q4) | Making a model smaller by storing numbers less precisely |
| Radial error | How far the drone strayed from the ideal circle in an orbit |
| Receipt | The Drone API's answer saying what happened to a command |
| Registered target | An object already measured, with a `target_id` |
| RTL | Return to launch |
| Runtime | The code that runs the AI model |
| Safety supervisor | C++ code that watches flight and can brake, land or return |
| Scenario | World, wind, faults and seed for one simulator test |
| SDF | Gazebo's world and robot file format |
| SITL | Software in the loop: the real autopilot program running on your computer |
| Skill | A tool made of several steps, such as `survey_count` |
| Stale | Too old to trust |
| Standoff | Distance kept from an object's surface |
| State engine | C++ code that keeps the latest drone state |
| Survey | Flying over an area to count things |
| Target | The object a mission is about |
| Token | A piece of a word. Models measure text in tokens |
| Tool | One thing the model may ask for |
| VLM | Vision language model: answers questions about images |
| Waypoint | A saved place |
| YAML / JSON | Settings file formats |
| YOLO | Fast detector of 80 fixed kinds of object |
