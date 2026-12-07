# delivery_bot_viz

Debug visualization: `/viz/*` marker topics, an RViz config, and an RViz viewer that runs in the browser.

| | |
| --- | --- |
| Card | [delivery_bot_core#6](https://github.com/leonst2/delivery_bot_core/issues/6) |
| Language | Python (rclpy) |
| Executable | `viz` (started by `stack.launch.py viz:=true`) |
| Config | `rviz/delivery_bot.rviz` (installed to `share/delivery_bot_viz/rviz/`) |
| Viewer | `docker/viz/` (RViz on a virtual display, noVNC on port 6080) |

![RViz with the shipped config](docs/rviz.png)

## Turning it on

```bash
ros2 launch delivery_bot_bringup stack.launch.py viz:=true   # sim:=true for the simulation
```

`viz:=true` starts the `viz` node and sets `viz: true` on the planner and the step controller, so they publish their
debug markers too. The default is `false`, so the robot doesn't spend bandwidth on markers. The node isn't part of
a stage and the health monitor doesn't expect it.

## Viewer (RViz in the browser)

There's no native ROS 2 on the Mac, so RViz runs in its own container and is shown through noVNC:

```bash
docker build -t delivery_bot_viz:jazzy -f docker/viz/Dockerfile docker/
docker run --rm --network host -e VIZ_SIM_TIME=true -v "$PWD":/host_src/delivery_bot_core:ro delivery_bot_viz:jazzy
# open http://localhost:6080
```

- The image is `ros:jazzy-ros-core` plus `rviz2`, Xvfb, x11vnc and noVNC. It is separate from the development image,
  because RViz is only an optional viewer. `check_forbidden_packages.sh` runs here too.
- At start the entrypoint builds only `delivery_bot` (the meshes behind `package://delivery_bot/...`) and
  `delivery_bot_viz` (the config) from the mounted source. The rest of the stack runs elsewhere.
- Rendering is software OpenGL. Camera images are off by default to keep the VNC stream light; tick them in the
  Displays panel.
- `VIZ_SIM_TIME=true` makes RViz follow `/clock` (the simulation). `VIZ_CONFIG` loads another `.rviz` file, and
  `VIZ_RESOLUTION` (default `1600x1000`) sets the virtual screen size. Closing RViz restarts it.
- delivery_bot_sim starts the viewer with `docker compose --profile viz up`.

## Topics

Every input is optional: the node subscribes to all of them and draws whatever arrives.

| In | Out (`visualization_msgs/MarkerArray`) | Drawn as |
| --- | --- | --- |
| `/tracked_obstacles` (#11) | `/viz/tracked_obstacles` | One cylinder per track (its radius), a velocity arrow, a line to a faint cylinder at the predicted position, the 2σ covariance ellipse, and a label `#id speed age` |
| `/ground_truth/dynamic_objects` (sim) | `/viz/ground_truth/dynamic_objects` | Grey rings at the true positions, to compare with the tracks. Display only: the stack never uses ground truth |
| `/grid_step/state` (#21) | `/viz/grid_step` (latched) | Text above the robot (state, step, replans, yields, detail) coloured by state, plus the goal arrow |
| parameters `footprint.*` | `/viz/footprint` (latched) | The planner's footprint and its padded outline in `base_link` |
| `/drive_cmd` | `/viz/drive_cmd` | The commanded arc for 1.5 m (bicycle model, `wheelbase`; behind the robot when reversing) and the speed and steering angle |
| `/imu` | `/viz/imu` | Specific force (0.1 m per m/s²) and angular velocity (0.5 m per rad/s) as arrows; 10 Hz. Off in the config |
| `/sim/collisions` (sim) | `/viz/collisions` | Red text above the robot for 3 s. The event has no contact point |

These come from the nodes themselves, only with `viz: true`:

| Topic | Node | Drawn as |
| --- | --- | --- |
| `/viz/planner/search_tree` (latched) | planner (#17) | Every expanded node's incoming motion as a line, blue forward and orange reverse, with the start and goal arrows. After every search. A reused previous path doesn't publish |
| `/viz/step` | step controller (#19) | While a step runs: the goal's path (thin), the part the step drives (thick), the closest point (yellow) and the preview point where the feed-forward curvature is taken (pink). Cleared when the step ends |

Marker ids follow the input (track id × 8 + part), and every array starts with `DELETEALL`. The same input therefore
gives the same markers, and a track that disappears doesn't linger.

## Parameters

| Name | Default | |
| --- | --- | --- |
| `base_frame` | `base_link` | frame of the status texts, the footprint and the arcs |
| `wheelbase` | 0.49 | m, as `delivery_bot_geometry::PrimitiveParams` |
| `footprint.x_min`, `x_max`, `y_min`, `y_max`, `padding` | −0.085, 0.575, −0.27, 0.27, 0.05 | m, as the planner's `delivery_bot_collision::FootprintParams` |
| `heartbeat_period` | 0.25 | s |

`test_markers.py` checks the footprint and wheelbase defaults against the installed C++ headers.

## RViz config

Fixed frame `map`, orbit view following `base_link`.

| Group | Displays |
| --- | --- |
| Maps | `/map`, `/costmap/global`, `/costmap/local` (transient-local) |
| Robot | RobotModel from `/robot_description`, TF |
| Sensors | `/scan`, `/scan/filtered`, `/perception/points`, `/stereo/points`, `/perception/side_points` (best effort) |
| State | `/odom`, `/ground_truth/odom`, `/pose` (with covariance), `/particles` |
| Plan | `/plan`, `/goal_pose`, `/safety/stop_zone` |
| Markers | every `/viz/*` topic above |
| Images (off by default) | `/stereo/left/image_raw`, `/stereo/disparity`, `/mono/left/image_raw`, `/mono/right/image_raw` |

Tools: **2D Pose Estimate** publishes `/initialpose` (restarts the particle filter). There's no goal tool on
purpose: `/goal_pose` belongs to the simulation's mission and goal publisher.

The fixed frame needs `map → odom` from localization. In the simulation, `localization:=ground_truth` provides it
without a map. With `mcl` it appears once a map is published.

## Tests

- `test_markers.py`: the marker conversions (ellipse axes and rotation, arc on the bicycle-model circle, colours per
  state, `DELETEALL` first, empty and degenerate input, stable ids), and the defaults against the C++ headers.
- `test_rviz_config.py`: the config parses, uses fixed frame `map`, shows the required topics, subscribes to
  latched topics transient-local, and has no goal tool.
