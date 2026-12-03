# Perception

Perception is how Icarus finds out what is around the drone. It turns sensor data into facts the rest of the system can use.

There are two jobs, and they are kept apart:

- **Understanding**: "Is that a building?" Cameras and AI models do this. They can be wrong.
- **Measuring**: "How far away is it?" LiDAR and geometry do this. Only measurements may set where the drone flies.

LiDAR is a sensor that measures distance with laser light. Everything on this page has run in simulation only. Nothing here is approved for real flight.

Related pages: [system overview](README.md), [safety](SAFETY.md), [models](MODELS.md), [simulation](../simulation/README.md).

## The main rule

An AI model may say *which* object. It may not say *where* the object is.

If a picture shows a building but the LiDAR cannot measure it, Icarus refuses to fly to it. No distance is ever guessed from a picture.

Simulator truth (the simulator's own list of object positions) is never shown to the models.

## Sensors

The Gazebo values come from the [vehicle model](../../simulation/models/akshu_compact_sitl/model.sdf). The AirSim values come from the [city settings](../../config/simulation/airsim/settings.realistic-city.json).

| Sensor | Gazebo | AirSim city | Used for |
| --- | --- | --- | --- |
| Forward camera (`forward_d435i`) | 848 x 480, 86.1 degrees wide, level | 640 x 360, 90 degrees wide, tilted 20 degrees down | Detection, questions, finding targets |
| Forward depth | 0.3 to 10 m | 320 x 180, 90 degrees wide | Extra check when choosing a target |
| Downward camera (`downward_brio`) | 1280 x 720, 82.1 degrees wide | 640 x 360, 90 degrees wide | Survey counting, downward views |
| Landing depth | 320 x 180, 0.1 to 30 m | None | Landing assessment |
| LiDAR | 500 x 40 rays, 10 scans per second, 40 m, -7 to +52 degrees up/down | 16 channels, 50,000 points per second, 10 turns per second, -25 to +10 degrees | Obstacles, distances, target shapes |

A depth image stores a distance at each pixel.

The landing depth sensor is a stand-in that exists only in Gazebo. The planned real camera (a Logitech BRIO) has no depth. See the [landing configuration](../../config/perception/landing_zone.json).

## Three kinds of "seeing"

```mermaid
flowchart TD
    CAM["Camera picture"] --> YOLO["YOLO detector<br/>always local"]
    CAM --> VLM["VLM<br/>local or cloud"]
    LID["LiDAR scan"] --> MAP["Obstacle map<br/>C++"]
    YOLO --> MODEL["Decision model<br/>chooses the next tool"]
    VLM --> MODEL
    VLM -->|"which part of the picture"| LOC["Target measurement"]
    MAP -->|"distance and shape"| LOC
    LOC --> FLY["Target flight:<br/>approach, orbit, overfly"]
    MAP --> SAFE["Planner and safety stops"]
```

| | YOLO detection | VLM question | LiDAR measurement |
| --- | --- | --- | --- |
| What it is | A fast detector with a fixed list of 80 object types | A vision language model: an AI that answers questions about a picture | Laser distances grouped into objects |
| Good at | Counting people or cars in one frame | Anything you can describe, such as "grey building" | Distance, outline, height |
| Cannot do | Name things off its list, such as "building" | Measure distance | Name an object |
| Runs | Local only | Local or cloud | Local, inside the Drone API |
| May decide | Answers for the decision model | Answers, and which picture area is the target | Target position, safe paths, safety stops |
| May not decide | Any movement | Any position, distance or landing safety | What an object is |

Every detector and VLM result carries `flight_authority: false`.

### YOLO detection

The `detect` tool takes one picture and runs a pinned YOLO11n model. "Pinned" means the file's checksum must match the manifest.

- Minimum confidence: 0.35.
- Input size: 640 pixels.
- Speed limit: one picture per 0.2 s.
- It reports counts for that one frame only.
- It uses the GPU if one is available, otherwise the CPU.

Code: [edge_vision.py](../../python/perception/edge_vision.py), [classes.py](../../python/perception/classes.py).

The default profile for `dcm-fly` is `edge-vision`, which uses YOLO. The `default` profile uses a different local detector, Grounding DINO ([vision.py](../../python/perception/vision.py)).

YOLO software from Ultralytics uses the AGPL-3.0 licence. Check that before sharing a product built on it.

### VLM questions

The `inspect_scene` tool sends one picture and one question of up to 240 characters. The answer must follow a fixed JSON format:

| Question type | Answer fields | Meaning of "cannot tell" |
| --- | --- | --- |
| `condition` | `seen`, then `found` (true, false or null) | `found: null` |
| `description` | `answerable`, `answer` | `answerable: false` or null |
| `count` (internal) | `count`, `answer` | `count: null` |

`seen` comes first on purpose. The model must list what it sees before giving a verdict.

A "cannot tell" answer becomes `OBSERVATION_UNAVAILABLE`. It is never treated as "yes". Code: [vlm.py](../../python/perception/vlm.py).

The skill `search_for_object` repeats this question while the drone turns. Its default is 30 degrees per step, up to 360 degrees. It stops at the first "yes". It cannot count. Code: [skills.py](../../python/dcm/skills.py).

![Seven forward views during a turning search, with the camera model's answers](../assets/media/search-sequence.jpg)

*AirSim city, 24 October 2026: a turning search. The last answer is "yes". Frames were matched by time, so they are not the exact pictures sent to the model. Scene from AerialVLN Simulators v2, CC BY-NC 4.0.*

### LiDAR measurement

The Drone API groups LiDAR points into objects called clusters. Each cluster has an outline, a height range and a point count. The VLM then picks the picture area, and geometry finds the matching cluster.

## From picture to measured target

```mermaid
flowchart TD
    A["1. Record drone pose,<br/>picture, depth, LiDAR"] --> B["2. Ask VLM:<br/>is it here, and where?"]
    B -->|"not seen"| X["Not found.<br/>No target flight"]
    B -->|"box in picture"| C["3. Project LiDAR clusters<br/>into the picture"]
    C --> D{"4. Does a cluster<br/>match the box?"}
    D -->|"no"| R["Turn to centre it or<br/>step closer, up to 5 tries"]
    R --> A
    D -->|"yes"| E["5. Measure distance,<br/>outline, height"]
    E --> F["6. Register target<br/>with an ID"]
    F --> G["7. Fly using the ID"]
```

1. The pose (position and angle) is read before the picture is taken. The LiDAR and depth data follow right after.
2. The VLM returns a box. The box is converted to the original picture's pixels.
3. Each LiDAR cluster is drawn into the same picture using camera geometry.
4. A match must pass all the limits below.
5. After the VLM finishes, the LiDAR is read again. The fresh cluster is used if it is within 1.5 m of the first.
6. A repeat sighting gets the same ID if exactly one known target fits. If two fit about equally well, registration fails.
7. Flight tools refuse a target that is not registered.

| Match limit | Value |
| --- | --- |
| Overlap of the two boxes (IoU, the shared area divided by total area) | At least 0.05 |
| Share of the VLM box width covered by the cluster | At least 0.25 |
| LiDAR points in the cluster | At least 10 |
| Cluster nearer than everything in the box, by depth | Rejected if more than 2 m nearer |

The overlap limits are loose. They are a check against a wrong match, not proof of a right one.

The retry step (`acquire`) moves forward at most 4 m at a time. It stops if something is close ahead: a step may not go within 7 m of a LiDAR return in the forward cone.

Code: [target_localization.py](../../python/perception/target_localization.py), [target_registry.py](../../python/perception/target_registry.py), [configuration](../../config/perception/target_localization.json).

## Obstacle map and clearance

The obstacle map is C++ code inside the Drone API: [obstacle_map.cpp](../../perception/obstacle_map/obstacle_map.cpp).

It keeps only the latest scan, and makes two products from it:

| Product | Contents | Used by |
| --- | --- | --- |
| Collision slice | Points from 1 m above the drone to 0.05 m below it | Path planner, safety stops |
| Clusters | Points at least 1 m above local ground, within 40 m, nearest 64 groups | Finding and tracking targets |

A cluster needs at least 3 points. The grid cell is 0.5 m. The cluster list does not control safety stops.

```mermaid
flowchart LR
    S["LiDAR scan"] --> M["Obstacle map<br/>expires after 750 ms"]
    M --> P["Planner<br/>keeps 2.5 m"]
    M --> L["Live check<br/>floor 2.0 m"]
    M --> Q["Safety supervisor<br/>stop at 2.5 m in front"]
    P -->|"no path"| B["BRAKE"]
    L -->|"too close now, or<br/>could not stop in time"| B
    Q --> B
    M -->|"data too old"| B
```

BRAKE is an ArduPilot mode that stops the drone. Values come from the [safety policy](../../config/safety/v1.yaml).

| Rule | Value |
| --- | --- |
| Oldest allowed map | 750 ms |
| Normal planning clearance | 2.5 m |
| Lowest live clearance (a request may raise it, never lower it) | 2.0 m |
| Emergency stop distance, within 50 degrees of straight ahead | 2.5 m |

The live check also predicts the stopping distance. It allows 1.5 s of reaction time, plus the map's age, then slowing at 1 m/s². It covers flight to a point, routes, orbits and turns. Takeoff, hold, land and return-home flight are exempt. The safety supervisor's obstacle stop is also skipped during landing and return home. [SAFETY.md](SAFETY.md) explains all stops.

## Survey counting

`survey_count` flies over an area once and counts objects. Code: [skills.py](../../python/dcm/skills.py).

1. The drone flies back and forth in lanes. The spacing is 80 % of the picture's ground height, and at least 2 m.
2. While it flies, a second thread takes downward pictures and asks the VLM for every box.
3. Each box centre is projected onto flat ground.
4. Points outside the area are dropped.
5. Points within 8 m of each other count as one object.

With no size given, it surveys a 60 m square ahead and reports that assumption. The result also says whether the path was completed. A partial survey is not a full count.

**Important:** the 8 m rule merges neighbours. It suits houses. Four people standing 3 m apart would be counted as one.

## Landing assessment

`assess_landing_zone` checks the ground from a downward depth picture. It uses plain geometry, not AI. Code: [landing_zone.py](../../python/perception/landing_zone.py).

| Check | Limit |
| --- | --- |
| Camera points down | Within 15 degrees |
| Area checked | Circle of radius 0.5 m (0.35 m drone + 0.15 m margin) |
| Usable depth pixels in the circle | At least 90 %, and at least 128 pixels |
| Slope | At most 8 degrees |
| Roughness | At most 0.04 m |

The result is advice. It sends no command. It works in Gazebo only; in AirSim it returns an error.

## Calibration

Calibration means knowing each camera's size, view angle and mounting position.

| Use | Gazebo source | AirSim source |
| --- | --- | --- |
| Camera geometry | Vehicle model file | Settings file the running simulator loaded |
| Target matching | [target_localization.json](../../config/perception/target_localization.json) | Same file, with the AirSim camera swapped in |
| Landing depth | [landing_zone.json](../../config/perception/landing_zone.json) | Not available |

Code: [camera_geometry.py](../../python/dcm/camera_geometry.py). An unknown camera gives "unavailable", never a default guess. No real camera has been calibrated.

Pose and picture are not taken at exactly the same instant. Icarus reads the pose before and after, and reports how far the drone moved between ([capture_pose.py](../../python/perception/capture_pose.py)).

## Privacy of pictures

Pictures go into temporary folders and are deleted after use. Episodes keep the picture's hash and the answer, not the pixels.

With a cloud VLM, each picture **does** leave the computer and goes to the configured service. Use a local VLM when that is not acceptable.

## Known limits

- **Vague answers count as found.** If the VLM writes "possible structure" and `found: true`, search accepts it. The LiDAR check can still stop flight to it. This happened in the [24-frame test](../research/README.md).
- **Low objects can be missed.** Points more than 0.05 m below the drone are not in the collision slice. Clusters ignore anything under 1 m above ground. The Gazebo LiDAR sees only 7 degrees below level.
- **Flat ground is assumed** in survey counting. Slopes and tall roofs shift the projected position.
- **Only visible sides are measured.** Hidden sides stay unknown.
- **Height may be unknown.** If a point hits the LiDAR's top beam, the height is only a lower bound. The AirSim adapter does not report its top beam, so AirSim heights are *always* lower bounds.
- **The LiDAR mounting offset is not applied** in the map. Points are treated as if measured from the drone's centre.
- **Depth reaches 10 m** in Gazebo. Beyond that, only LiDAR measures.
- **One scan, no memory.** The map does not remember obstacles seen earlier.
- **Cameras do not tilt.** The drone must turn or move to change the view.
- **No real sensor drivers.** Only the Gazebo and AirSim LiDAR adapters exist. The folders `perception/camera` and `perception/landing_detector` are empty.
- **No separate observer runs.** `start-autonomy` does not start the old continuous detector, so the multi-second count window has no data. The agent's `detect` tool uses one frame instead.
