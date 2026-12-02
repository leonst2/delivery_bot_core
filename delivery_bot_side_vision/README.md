# delivery_bot_side_vision

Side-camera obstacle detection: moving objects (cyclists, pedestrians) beside the robot, which the LiDAR and the
forward stereo pair cover poorly, as ground points for the tracker.

| | |
| --- | --- |
| Card | [delivery_bot_core#33](https://github.com/leonst2/delivery_bot_core/issues/33) |
| Language | C++ (rclcpp), OpenCV 4.6, Eigen |
| Executables | `side_vision` (the node), `side_vision_eval` (check against the simulation's ground truth) |
| Libraries | `side_vision_core` (no ROS: `MotionDetector`, `GroundProjector`), `side_vision_ros` (the node) |

## Interface

| Topic | Type | | |
| --- | --- | --- | --- |
| `/mono/{left,right}/image_raw` | `sensor_msgs/Image` (rgb8, bgr8 or mono8) | in | Side cameras, `mono_*_camera_optical_frame` |
| `/mono/{left,right}/camera_info` | `sensor_msgs/CameraInfo` | in | K and D (plumb_bob) |
| `/tf_static`, `/tf` | `tf2_msgs/TFMessage` | in | `base_link → mono_*_camera_optical_frame` (#5) |
| `/grid_step/state` | `delivery_bot_interfaces/GridStepState` (transient-local) | in | Detection only while the robot is halted |
| `/perception/side_points` | `sensor_msgs/PointCloud2` (`base_link`, x/y/z float32) | out | One point per object: its **nearest ground contact** (see below), stamped with the middle image; empty clouds included |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` | out | OK (also "waiting for images / state"); WARN when detections can't be projected (no `camera_info`, no TF, bad encoding) |

A single camera can't see depth, so a point is where the object meets the ground nearest to the camera (its lowest
image point), not its centre. The tracker (#11) takes `/perception/side_points` as an optional input (a hit for a
track, never a miss) and puts the centre behind the point along the bearing: `surface_offset` while a track's
heading is unknown, the footprint's boundary distance once it is known (half the width side-on, half the length
end-on). The executive (#21) can wait for side points in PERCEIVE (`perceive_topics`).

## How it works

All image processing is OpenCV; the package only wires it together.

1. **Only while halted.** The grid-step loop stands still during HALT, PERCEIVE, UPDATE_MAP, PLAN and YIELD, so
   moving pixels are moving objects; no ego-motion compensation is needed. A frame counts if the last
   `/grid_step/state` isn't `MOVE_ONE_STEP` and the frame is newer than the halt. Entering `MOVE_ONE_STEP` clears
   the history.
2. **Three-frame differencing** (`MotionDetector`, per camera): `cv::absdiff` of frames t−1/t and t/t+1, per pixel
   the largest RGB channel difference (`cv::split`, `cv::max`), `cv::threshold`, then `cv::bitwise_or`.
   - **Colour, not grey:** a yellow cyclist on blue-grey shadowed ground can have the same grey level. With grey
     differences the wheels vanished in building shadows, and the ground point jumped 3–4 m.
   - **OR, not AND:** AND keeps only pixels that changed in both intervals, i.e. the object at its middle position.
     But a uniformly coloured object (the sim's cyclists) only changes at its moving edges, so the bottom of a wheel
     never shows. OR keeps the object at all three positions, which at constant speed are symmetric around the
     middle one. Moving towards or away from the camera, the nearest of the three wins: speed × 0.1 s (0.4 m at
     4 m/s). `combine_or:=false` gives AND.
3. **Clean-up and blobs:** `cv::morphologyEx` open (speckle) and close (a 25 px rectangle joins the parts of one
   object: uniform patches of clothing or frame don't change between frames and leave gaps), then
   `cv::connectedComponentsWithStats`. Blobs are gated by area, bounding-box height and aspect ratio, and sorted
   by (bottom edge, left edge).
4. **Ground point** (`GroundProjector`): the centre of the blob's lowest row → `cv::undistortPoints` with K/D →
   ray in the optical frame → `base_link` (TF) → intersection with the ground plane z = 0 (flat ground;
   `base_link`'s origin is on the ground). Kept if the ray points down and the point is `min_range`–`max_range`
   from the camera.
5. **Output:** one cloud per capture stamp with the points of both cameras, once both have it (cameras share the
   capture clock in the sim), or after `pair_timeout` if one is missing. The stamp is the middle frame's, so a
   detection is published one frame (0.1 s) after it was seen.

`cv::setNumThreads(1)` and a single-threaded executor: equal input gives equal output.

## Parameters

| Parameter | Default | |
| --- | --- | --- |
| `diff_threshold` | 25 | levels the largest channel (or grey) must change |
| `combine_or`, `use_color` | true, true | see above |
| `blur_kernel` | 1 (off) | Gaussian blur before differencing; it lowers the mask's bottom edge by ~1 px (0.33 m at 8 m) |
| `open_kernel`, `close_kernel` | 3, 25 px | |
| `min_area`, `max_area` | 150, 150000 px | a cyclist 2.5 m away covers ~90000 px of 640 × 360 |
| `min_height`, `max_aspect` | 20 px, 4.0 | |
| `min_range`, `max_range` | 2.0, 12.0 m | horizontal distance from the camera |
| `cameras` | `[left, right]` | `/mono/<name>/...` |
| `pair_timeout` | 0.15 s | |
| `require_halted` | true | false: every frame counts (standing tests, `side_vision_eval`) |
| `base_frame` | `base_link` | |

## Tests

`colcon test --packages-select delivery_bot_side_vision`. The frames are synthetic: a textured background with
sensor noise and moving boxes with a random-colour texture. They're drawn with `cv::projectPoints` through the left
camera's intrinsics (f = 470 px, 640 × 360) and its URDF extrinsics.

- `test_side_vision_core`: crossing objects 2.5–10 m away found once each, with ground errors of 0.003–0.08 m. Also
  two objects in a fixed order, static and parked scenes give nothing, the size gate, reset, determinism and speed
  (~3 ms per frame). The projector is checked for pixel → ground round trips, its range and horizon gates, and
  distortion.
- `test_side_vision_node`: the node in-process. Covers:
  - nothing while moving, one cloud per stamp after the halt
  - frames from before the halt don't count
  - empty clouds
  - a clock reset (simulation reset) restarts the history
  - a missing camera (`pair_timeout`), no `camera_info`, a single camera

## In the simulation

`description_publisher` (#5) is a stub, so publish the cameras' static TF yourself (values from the URDF). Run the
node with `require_halted:=false` and a cyclist scenario, then compare with the ground truth:

```bash
ros2 run delivery_bot_side_vision side_vision --ros-args -p use_sim_time:=true -p require_halted:=false
ros2 run delivery_bot_side_vision side_vision_eval --duration 60 --ros-args -p use_sim_time:=true
```

`side_vision_eval` prints recall (objects 2–10 m from a camera and in its field of view, detected in that cloud or
the next), the ground error up to 8 m, false detections per minute and the output rate. It reads
`/ground_truth/*`, so it's for evaluation only.

## Limitations

- Flat ground: kerbs (0.05 m) and slopes shift the ground point. One pixel is ~0.13 m at 5 m and ~0.33 m at 8 m.
- Radial motion (towards or away from a camera): the point is ~0.3–0.4 m too near (OR smear, see above), and an
  object's moving shadow can pull it nearer still.
- Only moving objects. Parked ones are the costmap's job (static map and LiDAR).
- Two objects closer than the close kernel (25 px) merge into one blob, whose ground point is the nearer one's.
- An object that stops while the robot is halted disappears after two frames.
