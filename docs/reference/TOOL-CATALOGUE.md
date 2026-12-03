# Tool catalogue

A tool is one thing the AI model may ask for. The model gets exactly these **23 tools**, calls one at a time, and
sees the result before the next.

Source: [`agent_tools.py`](../../python/dcm/agent_tools.py) and [`destinations.py`](../../python/dcm/destinations.py).
The list below was printed from the code on 2026-12-03 with the default settings and no waypoint file.

## Rules for every tool

- Unknown tools, unknown arguments and missing required arguments are refused before anything moves.
- Numbers must be finite.
- Passing this check is not enough to fly. The Drone API checks each flight command again
  ([Safety](../architecture/SAFETY.md)).
- Speed maximums come from [`v1.yaml`](../../config/safety/v1.yaml): 5 m/s across, 2.5 m/s up.
- **Bold** arguments are required. "> 0" means more than zero.
- AGL means height above home. NED means north, east, down. A heading of 0 is north and 90 is east.

| Group | Tools |
| --- | --- |
| Basic flight | `arm` `disarm` `takeoff` `land` `return_home` `hold` `cancel` |
| Move | `yaw` `face_heading` `move_relative` `goto` `fly_pattern` |
| Move around an object | `orbit` `approach_target` `overfly_target` |
| Look | `detect` `inspect_scene` `localize_target` `assess_landing_zone` `search_for_object` `survey_count` |
| Talk | `ask_user` `finish` |

## Basic flight

| Tool | Does | Arguments | Limits |
| --- | --- | --- | --- |
| `arm` | Starts the motors | `reason` (logged only) | 200 characters |
| `disarm` | Stops the motors | `reason` | 200 characters |
| `takeoff` | Goes to a height. Arms first if needed. In the air, changes height only | **`target_altitude_agl_m`**, `maximum_climb_rate_mps` | > 0; climb rate at most 2.5, only from the ground |
| `land` | Lands here | `reason` | 200 characters |
| `return_home` | Flies home and lands | `land_at_home` | true (default) lands; false holds over home |
| `hold` | Stays in place | `duration_s` | > 0; 1 s if left out |
| `cancel` | Cancels the mission | `reason` | 200 characters |

## Move

| Tool | Does | Arguments | Limits |
| --- | --- | --- | --- |
| `yaw` | Turns by an angle | **`angle_deg`**, **`direction`**, `rate_deg_s` | angle 0 or more; `clockwise` or `counterclockwise`; rate 5 to 60 |
| `face_heading` | Turns to a compass direction | **`view`** | See "View" below |
| `move_relative` | Moves from where it is | `forward_m`, `right_m`, `up_m`, `maximum_ground_speed_mps`, `minimum_clearance_m` | Negative goes the other way; speed at most 5 |
| `goto` | Flies to a place | **`destination`**, `maximum_ground_speed_mps` | Speed at most 5. No objects: use the object tools |
| `fly_pattern` | Flies a shape at the current height, with no camera | **`shape`**, **`coverage`**, `width_m`, `length_m`, `radius_m`, `lane_spacing_m`, `heading_deg`, `clockwise`, `maximum_ground_speed_mps`, `camera_heading_deg`, `hold_time_s`, `repetitions` | shape: `square`, `rectangle`, `circle`; coverage: `perimeter`, `area`; sizes > 0; repetitions 1 to 10 |

For `fly_pattern`: a square uses `width_m`, a rectangle `width_m` and `length_m`, a circle `radius_m`. Area coverage
needs `lane_spacing_m`.

## Move around an object

| Tool | Does | Arguments | Limits |
| --- | --- | --- | --- |
| `orbit` | Circles a place or object | **`destination`**, **`camera`**, `clockwise`, `revolutions`, `maximum_ground_speed_mps` | camera: `forward_d435i`, `downward_brio`, `none`; revolutions > 0; speed at most 5 |
| `approach_target` | Flies to a set distance from an object | **`destination`**, `maximum_ground_speed_mps` | Object destinations only |
| `overfly_target` | Flies above an object. Does not land | **`destination`**, `clearance_above_m`, `maximum_ground_speed_mps` | Clearance > 0, default 3 m; object destinations only |

## Look

| Tool | Does | Arguments | Limits |
| --- | --- | --- | --- |
| `detect` | Counts YOLO objects in one image. Cannot see buildings or trees | **`classes`**, `camera`, `view` | 1 to 80 of the 80 fixed kinds, no repeats |
| `inspect_scene` | Asks the vision model one question about one image | **`question`**, **`question_type`**, `camera`, `view` | 240 characters; `condition` (yes or no) or `description` |
| `localize_target` | Measures where a seen object is. Returns a `target_id` | **`visual_query`**, **`view`**, `new_target` | `new_target` true starts over |
| `assess_landing_zone` | Checks the ground below | `reason` | Gazebo only: uses a simulated depth sensor |
| `search_for_object` | Turns in place until it sees the object | **`visual_query`**, `clockwise`, `step_deg`, `rate_deg_s`, `max_sweep_deg`, `camera` | 120 characters; step 5 to 90 (30); rate 5 to 60 (30); sweep 0 to 1080 (360) |
| `survey_count` | Flies an area once and counts objects | **`visual_query`**, `shape`, `width_m`, `length_m`, `radius_m`, `altitude_agl_m`, `maximum_ground_speed_mps`, `camera` | 120 characters; default shape square; speed 0.5 to 5 (2); default camera downward |

`search_for_object` stops at the first match, so it cannot count. `camera` is `forward_d435i` or `downward_brio`.

**A vision-model answer is never a measurement.** LiDAR and depth give distances.

## Talk

| Tool | Does | Arguments | Limits |
| --- | --- | --- | --- |
| `ask_user` | Asks the operator one question | **`question`** | Not empty |
| `finish` | Ends the mission with a report | **`outcome`**, **`message`** | `completed`, `incomplete`, `rejected`, `cancelled` |

A `finish` that says `completed` while the latest call of some tool failed is sent back to the model once.

## Destinations

`destination` is an object with a `type`:

| Type | Required | Optional | Used by |
| --- | --- | --- | --- |
| `coordinates`, frame `home_relative_ned` | `north_m`, `east_m`, `coordinate_frame`, `altitude_agl_m` | `minimum_clearance_m`, `heading_deg` (`goto` only) | `goto`, `orbit` |
| `coordinates`, frame `local_ned` | Same, plus `origin_id` | Same | `goto`, `orbit` |
| `home`, `launch` | For `goto`: none. For `orbit`: `altitude_agl_m` | `altitude_agl_m`, `minimum_clearance_m`, `heading_deg` (`goto` only) | `goto`, `orbit` |
| `named_waypoint` | `waypoint_name` | `altitude_agl_m`, `minimum_clearance_m` | `goto`; `orbit` only if a saved point has the role `orbit_center` |
| `visible_object` | `visual_query`, `view`; `standoff_m` for `orbit` and `approach_target` | `altitude_agl_m` | `orbit`, `approach_target`, `overfly_target` |
| `registered_target` | `target_id`; `standoff_m` for `orbit` and `approach_target` | `altitude_agl_m` | `orbit`, `approach_target`, `overfly_target` |

- `overfly_target` takes no `altitude_agl_m` or `standoff_m`.
- For `orbit` around a place, `radius_m` is also required. Optional: `target_altitude_agl_m`, `face_center`
  (default true), `viewpoints`, `viewpoint_dwell_s`.
- For `orbit` around an object, the nose always faces it.
- `standoff_m` is the distance from the object's surface. The default is 5 m.
- A `target_id` must come from an earlier result. Others are refused.

## View

`view` is the direction to look from the current place: `current`, a compass name (`north`, `northeast`, `east`,
`southeast`, `south`, `southwest`, `west`, `northwest`) or a number from 0 up to, not including, 360. Cameras cannot tilt.

## Not offered to the model

`scan_heading`, `resume_heading_scan`, `scan_area`, `resume_scan`, `get_context` and `orbit_target` exist for Python
code and tests. The model cannot call them.

## Print the list yourself

```bash
PYTHONPATH=.:build/generated/python:scripts/autonomy .venv/bin/python -c "
import json, check_cloud_provider as c
for t in c.takeoff_request()[1]: print(json.dumps(t['function']))"
```
