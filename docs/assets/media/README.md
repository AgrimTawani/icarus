# Media

These images come from recorded simulation runs. No real drone was flown.
They are made by [`make_media.py`](../make_media.py).
The recordings in `logs/` and `output/` are not stored in git, so the script works only on the computer that has them.
On any other computer it stops and lists what is missing.

**Edits:** only cropping, resizing, compression, fewer GIF colours, and added labels. Brightness was not changed.

**Credit:** the AirSim city images show a scene from the AerialVLN Simulators v2 asset pack, licensed CC BY-NC 4.0 (credit required, non-commercial use only).
Those images are affected by those terms. The pack itself is not in this repository.

**Terms:** AirSim and Gazebo are simulators. LiDAR measures distance with a laser. The camera model is the AI that answers questions about pictures.

| File | Simulator and date | What it shows | What it does not prove | Edits |
|---|---|---|---|---|
| `airsim-house-orbit.gif` | AirSim city, 24 Oct 2026 | Forward camera during one full circle of a house. 26 frames, about 4 s apart, play at 0.35 s each (about 12 times real speed). | It was the second try: the safety check stopped the first circle, then the model climbed to 14 m. The circle is level and the low parts of the house are sometimes out of view. | GIF colours |
| `gazebo-building-orbit.gif` | Gazebo, 19 Oct 2026 | Forward camera during one full circle of a building. 16 frames, about 5 s apart, play at 0.45 s each (about 12 times real speed). | Works in other places: this is a simple test world. | Resize to 640 px, GIF colours |
| `airsim-city.jpg` | AirSim city, 24 Oct 2026 | Forward camera view of a street and the target house, before the first circle. | Anything about flight quality. | Compression |
| `gazebo-people-building.jpg` | Gazebo, 19 Oct 2026 | Forward camera view of the test building with three people in view. | That the people were detected. | Compression |
| `search-sequence.jpg` | AirSim city, 24 Oct 2026 | Seven looks during a turn-and-look search, with headings and the camera model's logged answers. The last answer is "yes". | The frames were recorded for review and matched by time; they are not the exact pictures sent to the model. | Resize, labels |
| `icarus7-airsim.jpg` | AirSim Blocks, 24 Oct 2026 | Chase view of the Icarus7 drone model. | Not a flight by the Icarus software. On-screen text in the original shows AirSim's own control interface was in use. | Crop to the simulator view, compression |
| `flight-path.png` | Gazebo, 18 Nov 2026 | Track from above, and height over time, with each tool call shaded. | Position is the autopilot's own estimate. Only the near face of the building was measured. One flight. The small step before takeoff is the home height being reset when the motors were armed. | Drawn from the log |
| `decision-time.png` | Gazebo, 18 Nov 2026 | Time for each of five decisions, and how the 247 s mission was spent. | One flight, so not an average. Models ran on the same laptop behind a stand-in server, so it says nothing about a hosted service. "Flying and everything else" is the time left over. "Looking and locating" includes a short LiDAR measurement. | Drawn from the log |

## Source runs

| Files | Source |
|---|---|
| `airsim-house-orbit.gif`, `airsim-city.jpg`, `search-sequence.jpg` | Frames: `logs/review/20261024T072006_house_orbit_regression`. Log: `logs/episodes/20261024T072007_f9fcd4edbab9` |
| `gazebo-building-orbit.gif`, `gazebo-people-building.jpg` | Frames: `output/phase1-hardening-20261019/v3-acceptance/camera`. Log: `logs/episodes/20261019T201435_e02585b65855` |
| `icarus7-airsim.jpg` | [`icarus7-blocks-chase.png`](../../simulation/images/icarus7-blocks-chase.png) |
| `flight-path.png`, `decision-time.png` | `logs/episodes/20261118T042512_11db69c9e184` |

The AirSim logs used here do not record the scene number.
The model reported mission success in these runs; no separate program checked it for the Nov 18 flight.
