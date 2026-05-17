# bear_auto_pick

Standalone ROS 2 Python node for automatic bear pick/place control.

This folder does not change existing Wildbot configuration files. It only adds
an extra node that can be run after the normal car bringup.

## Files

- `workspaces/src/bear_auto_pick/bear_auto_pick_node.py`

## What It Uses

Existing ROS topics:

- YOLO detection input: `/yolo/detections`
- Base command output: `/base_controller/cmd_vel`
- Arm trajectory output: `/arm_controller/joint_trajectory`
- Joint feedback input: `/joint_states`

The base command uses `geometry_msgs/msg/TwistStamped`, matching the current
`kros_car` README.

## Recommended Test Steps

Follow this order on the robot.

### Step 1. Go To Workspace

```bash
cd wildbot_workspace
```

Function: enter the Wildbot workspace.

### Step 2. Start Robot Services

Full startup:

```bash
./scripts/00_start_all.sh
```

Function: starts car control, camera, LiDAR, rosbridge, and related services.

Car and arm only:

```bash
./scripts/kros_car.sh
```

Function: starts only `kros_car`. Use this when testing base and arm control
without camera/LiDAR services.

### Step 3. Open Another Terminal And Enter Container

```bash
cd wildbot_workspace
./launch_shell.sh
```

Function: opens the ROS 2 container where the auto-pick node can run.

### Step 4. Run Self-Check

Inside the container:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args -p self_check:=true
```

Function: checks internal sub-functions. The car and arm will not move.

If YOLO and `kros_car` are already running, use strict topic checking:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p self_check:=true \
  -p self_check_require_live_topics:=true
```

Function: also verifies that expected ROS publishers/subscribers are live.

### Step 5. Check YOLO Output

Inside a ROS terminal:

```bash
ros2 topic echo /yolo/detections
```

Function: checks whether YOLO is publishing detection JSON.

Expected single-detection format:

```json
{
  "label": "soft_bear",
  "confidence": 0.91,
  "center_x": 640,
  "center_y": 360,
  "bbox_width": 240,
  "bbox_height": 300,
  "image_width": 1280,
  "image_height": 720,
  "depth_m": 0.48
}
```

### Step 6. Run Dry-Run Debug Test

Inside the container:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p dry_run:=true \
  -p debug:=true
```

Function: checks the full decision flow without moving the car or arm.

### Step 7. Run Real Auto Pick And Place

Inside the container:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true
```

Function: runs the actual automatic detect, center, approach, pick, place flow.

### Step 8. Use A Different YOLO Topic If Needed

Dry-run first:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p detection_topic:=/bear_detector/result \
  -p dry_run:=true \
  -p debug:=true
```

Then real run:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p detection_topic:=/bear_detector/result \
  -p dry_run:=false \
  -p debug:=true
```

Function: uses a YOLO topic other than `/yolo/detections`.

### Suggested First Test Order

```text
self_check
-> ros2 topic echo /yolo/detections
-> dry_run + debug
-> dry_run + manual fake detection test
-> dry_run=false + debug
```

Before setting `dry_run=false`, make sure the area around the robot is clear and
the bear/place zone are visible to the camera.

## Command Overview

Run all commands in this section from `wildbot_workspace`, unless the note says
"inside the container".

`scripts/auto_pick.sh` is not the launcher for this node. It points to the older
`workspaces/src/auto_pick_and_place.py` file.

### 1. Start Existing Robot Services

Start the full robot stack:

```bash
./scripts/00_start_all.sh
```

Function: starts the car controller, camera, LiDAR, rosbridge, and related
services.

Start only the car controller:

```bash
./scripts/kros_car.sh
```

Function: starts `kros_car`, which provides:

- `/base_controller/cmd_vel`
- `/arm_controller/joint_trajectory`
- `/joint_states`

### 2. Enter The ROS 2 Container

```bash
./launch_shell.sh
```

Function: opens the ROS 2 container. Run the Python node commands below inside
this container.

### 3. Self-Check

Inside the container:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args -p self_check:=true
```

Function: checks sub-functions without moving the car or arm. It verifies:

- arm angle safety limits
- topic name configuration
- YOLO JSON parsing
- soft bear / hard bear / place-zone selection
- distance-control decision logic
- pick/place arm trajectory generation

Strict live-topic self-check:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p self_check:=true \
  -p self_check_require_live_topics:=true
```

Function: also checks whether the expected live ROS publishers/subscribers are
present. Use this after `kros_car` and YOLO are already running.

### 4. Dry-Run Debug Mode

Inside the container:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p dry_run:=true \
  -p debug:=true
```

Function: does not publish real base or arm commands. It prints YOLO parsing,
target selection, center error, distance decisions, planned `cmd_vel`, and arm
trajectory details.

### 5. Run Automatic Pick And Place

Inside the container:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p dry_run:=false
```

Function: runs the automatic flow:

```text
detect bear -> center -> approach -> pick -> detect place zone -> center -> approach -> place
```

Recommended first real run with debug logs:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true
```

Current default grip mode is adaptive:

```text
grip_mode:=adaptive_stall
```

Function: the node does not choose a fixed soft/hard close angle as the final
grip. It sends a probe close command, lets the `kros_car` gripper anti-stall
protection back off, reads the current `gripper_joint` angle from
`/joint_states`, then lifts while holding that measured angle.

Fallback to the older fixed-angle behavior:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true \
  -p grip_mode:=fixed
```

Optional slow search rotation when no target is visible:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true \
  -p enable_search_motion:=true
```

Function: allows the car to slowly rotate while searching. Use carefully.

### 6. Use A Different YOLO Topic

Inside the container:

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p detection_topic:=/your/yolo/topic \
  -p dry_run:=true \
  -p debug:=true
```

Function: changes the YOLO input topic without modifying any file.

### 7. Test The YOLO Interface Manually

In another ROS terminal, publish one fake centered soft bear:

```bash
ros2 topic pub --once /yolo/detections std_msgs/msg/String \
  "{data: '{\"label\":\"soft_bear\",\"confidence\":0.95,\"center_x\":640,\"center_y\":360,\"bbox_width\":260,\"bbox_height\":380,\"image_width\":1280,\"image_height\":720,\"depth_m\":0.43}'}"
```

Function: simulates a soft bear in the center of the image.

Then publish one fake place zone:

```bash
ros2 topic pub --once /yolo/detections std_msgs/msg/String \
  "{data: '{\"label\":\"place_zone\",\"confidence\":0.95,\"center_x\":640,\"center_y\":360,\"bbox_width\":420,\"bbox_height\":340,\"image_width\":1280,\"image_height\":720,\"depth_m\":0.50}'}"
```

Function: simulates a place zone in the center of the image.

### 8. Python Syntax Check

From the repository root:

```bash
python3 -m py_compile wildbot_workspace/workspaces/src/bear_auto_pick/bear_auto_pick_node.py
```

Or from `wildbot_workspace`:

```bash
python3 -m py_compile workspaces/src/bear_auto_pick/bear_auto_pick_node.py
```

Function: checks Python syntax only. It does not start ROS and does not move the
robot.

## YOLO Detection Interface

Your YOLO node should publish `std_msgs/msg/String` JSON to:

```text
/yolo/detections
```

Single detection example:

```json
{
  "label": "soft_bear",
  "confidence": 0.91,
  "center_x": 640,
  "center_y": 360,
  "bbox_width": 240,
  "bbox_height": 300,
  "image_width": 1280,
  "image_height": 720,
  "depth_m": 0.48
}
```

Multiple detections example:

```json
{
  "image_width": 1280,
  "image_height": 720,
  "detections": [
    {
      "label": "hard_bear",
      "confidence": 0.88,
      "bbox": [520, 220, 260, 310]
    },
    {
      "label": "place_zone",
      "confidence": 0.95,
      "bbox": [350, 180, 420, 280]
    }
  ]
}
```

Accepted labels by default:

- Soft bear: `soft_bear`, `soft`, `bear_soft`
- Hard bear: `hard_bear`, `hard`, `bear_hard`
- Generic bear: `bear`, `teddy_bear`
- Place zone: `place_zone`, `placement_zone`, `drop_zone`, `box`

If `depth_m` is provided, the node uses depth for distance control.
If `depth_m` is missing, it uses `bbox_height / image_height` as a fallback.

## Important Parameters

Use `--ros-args -p name:=value` to override these:

- `dry_run`: default `true`
- `debug`: default `false`
- `self_check`: default `false`
- `self_check_require_live_topics`: default `false`
- `detection_topic`: default `/yolo/detections`
- `enable_search_motion`: default `false`
- `target_distance_bear_m`: default `0.43`
- `target_distance_place_m`: default `0.50`
- `center_tolerance_px`: default `55`
- `max_linear_speed`: default `0.08`
- `max_angular_speed`: default `0.22`
- `grip_mode`: default `adaptive_stall`; use `fixed` to use fixed soft/hard angles
- `adaptive_probe_close_deg`: default `138.0`
- `adaptive_probe_min_deg`: default `138.0`
- `adaptive_close_wait_sec`: default `0.8`
- `adaptive_max_wait_sec`: default `4.0`
- `adaptive_gripper_stable_epsilon_deg`: default `1.0`
- `adaptive_gripper_stable_time_sec`: default `0.4`
- `adaptive_fallback_hold_deg`: default `138.0`
- `gripper_close_soft_deg`: default `144.5`
- `gripper_close_hard_deg`: default `138.0`

### Adaptive Grip Notes

This mode depends on the lower-level `kros_car` gripper anti-stall protection:

```text
gripper_stall_backoff_ticks: 10
```

The robot documentation says the servo mapping is:

```text
0-1000 ticks = 0-240 deg
```

So 10 ticks is about 2.4 degrees. In other words, when the gripper closes too
tightly and stalls, the lower layer should back off by about 2.4 degrees. This
Python node then reads the resulting `gripper_joint` from `/joint_states` and
uses that as the hold angle for lifting and placing.

Important:

- `adaptive_probe_close_deg` is not the final grip angle. It is only the probe
  target used to make the gripper close far enough to touch the bear.
- The node enforces `adaptive_probe_min_deg`. If you set
  `adaptive_probe_close_deg` below `138.0`, it will clamp the actual probe
  command back to `138.0` and print a warning.
- If `/joint_states` does not provide `gripper_joint`, the node falls back to
  `adaptive_fallback_hold_deg`.
- Test with `dry_run:=true` first, then real run with a hand near emergency
  stop.

## State Flow

```text
SEARCH_BEAR
  -> APPROACH_BEAR
  -> ADAPTIVE_GRIP_WAIT  # only when grip_mode=adaptive_stall
  -> PICK_WAIT
  -> SEARCH_PLACE
  -> APPROACH_PLACE
  -> PLACE_WAIT
  -> DONE
```

The node keeps the gripper closed after picking, then opens it only during the
place sequence.
