# delivery_bot_odometry

Wheel and IMU odometry with its own EKF: estimates how base_link moved since the start from the rear-wheel encoders,
the steering angles and the gyro, and publishes it as `/odom` and the TF `odom → base_link`. The step controller,
the executive and localization (#8) build on it.

| | |
| --- | --- |
| Card | [delivery_bot_core#7](https://github.com/leonst2/delivery_bot_core/issues/7) |
| Language | Rust (rclrs) |
| Executable | `odometry` |

The algorithms are a ROS-free library (`src/lib.rs`), so `cargo test` covers them without a running graph.
`src/main.rs` is the node around it. Keep `build.rs`: every Rust node needs it (see the top-level README).

## Topics

| Topic | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/joint_states` | `sensor_msgs/JointState` | in | `rear_{left,right}_wheel_joint` (position, velocity), `front_{left,right}_steering_joint` (position). Looked up by name. |
| `/imu` | `sensor_msgs/Imu` (`base_link`) | in | Only `angular_velocity.z` is used. Optional: without it the wheels alone drive the filter. |
| `/odom` | `nav_msgs/Odometry` (`odom` → `base_link`) | out | One per joint state (50 Hz in the simulation), stamped like it, with covariance. |
| `/tf` | `tf2_msgs/TFMessage` | out | `odom → base_link`, same stamp (`publish_tf`). |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` | out | 4 Hz on the steady clock. |

`/odom` is planar: z, roll and pitch are 0 with variance 1e6. The pose covariance holds x, y and yaw. The twist holds
the forward speed and the yaw rate in base_link; the lateral speed is 0 with a small variance (a car doesn't slide
sideways).

## Model

1. **Wheels** (`src/kinematics.rs`). The speed is the mean of the two rear wheels. It's computed from the encoder
   positions (difference / time). That's better than the reported velocity, because quantisation errors cancel
   between steps instead of adding up. The reported velocity is used for the first sample, when positions are
   missing, and after a jump (more than `max_encoder_mismatch` from the reported velocity, such as a reset). The
   wheels give two yaw rates: from the rear speed difference, and from the steering angles. For the steering, each
   front wheel gives the curvature (Ackermann: tan δ_left = L / (R − t/2), tan δ_right = L / (R + t/2)), and the two
   are averaged.
2. **EKF** (`src/ekf.rs`), state `[x, y, yaw, v, ω, b, s]`.
   - Position and heading follow an arc of constant v and ω.
   - v and ω are random walks (`accel_noise`, `yaw_accel_noise`).
   - b is the gyro bias (`gyro_bias_random_walk`).
   - s is the wheels' scale error: the wheels read (1 + s) times the true motion.

   Order within a step: rates first, then pose. The encoders and Unity's gyro both measure the mean rate over the
   interval that just ended. So each stamp first updates the rates, and only then integrates that interval into
   position and heading. Integrating with the previous rates would lag one step, which costs about 1° per turn.
3. **Measurements per stamp.**
   - **Gyro:** ω + b.
   - **Wheel speed:** (1 + s) v.
   - **Wheel yaw rates:** (1 + s) ω, from the rear differential and from the steering. They count only on straights
     (curvature below `wheel_yaw_max_curvature`), or always when there's no IMU.
   - **Standstill:** both rear wheels slower than `standstill_speed` by every source → a tight zero-velocity update
     (v = 0, ω = 0). That also calibrates the gyro bias at every halt. The grid-step loop halts every 0.5 m.
4. **Covariance.** Position and heading are never measured, so their covariance only grows, and only while the robot
   moves. It grows through three paths:
   - the uncertainty of v and ω
   - `position_noise` and `yaw_noise` per √m travelled
   - the scale error s, which is systematic, so it makes the uncertainty grow linearly with the distance

   s is a *consider* state (Schmidt-Kalman). It's never updated: its estimate stays 0, and only its uncertainty
   (`wheel_scale_std`) feeds the other states.
5. **Input order** (`src/fusion.rs`).
   - Both topics go through a merge by stamp. A sample is processed once the other stream has reached its stamp. On
     equal stamps the IMU goes first, so `/odom` at a joint-state stamp contains everything up to that stamp. The
     output doesn't depend on the order in which the callbacks run.
   - If the IMU's newest stamp is more than `imu_timeout` behind the newest joint state, the IMU counts as absent.
   - A stamp going backwards (`/sim/reset` restarting the clock) restarts the filter at the odom origin.

### Why the gyro alone measures yaw in turns

In Unity, in tight turns (R ≈ 2.5 m), compared with ground truth over a figure eight:

| Source | Value / ground truth |
| --- | --- |
| Gyro yaw rate | 1.000 |
| Rear-wheel speed difference yaw rate | 0.959 |
| Steering yaw rate (bicycle model) | 0.958 |
| Rear-wheel speed | 0.971 (1.002 on straights) |

The rear wheels slip, and the bicycle model understeers a little. Fused as white noise, those systematic errors pulled
the gyro bias and gave up to 16° of yaw error. On straights the wheels don't slip, so they still keep the bias in
check while the robot drives without halts.

## Parameters

All are ROS parameters with these defaults (`src/params.rs`). The geometry comes from the URDF, and the noise levels
fit the simulated sensors (`ProprioceptionPublisher`, `ImuPublisher`). None differ between simulation and robot yet.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `wheelbase`, `track`, `wheel_radius` | 0.49, 0.485, 0.085 | m |
| `wheel_speed_std` | 0.02 | m/s, noise of one wheel's speed |
| `wheel_slip_std` | 0.02 | relative, extra wheel speed noise per speed |
| `wheel_scale_std` | 0.015 | std of the wheels' systematic scale error (consider state) |
| `steering_std` | 0.005 | rad, noise of a steering angle |
| `steering_model_std` | 0.05 | relative error of the steering yaw rate |
| `wheel_yaw_max_curvature` | 0.05 | 1/m, with an IMU the wheel yaw rates count only below this curvature |
| `gyro_noise_std` | 0.005 | rad/s, gyro white noise |
| `gyro_bias_random_walk` | 0.0005 | rad/s/√s |
| `gyro_bias_initial_std` | 0.01 | rad/s |
| `accel_noise`, `yaw_accel_noise` | 2.0, 3.0 | m/s²/√Hz and rad/s²/√Hz, random walk of v and ω |
| `position_noise` | 0.03 | m/√m, position uncertainty per travelled distance |
| `yaw_noise` | 0.01 | rad/√m, yaw uncertainty per travelled distance |
| `standstill_speed` | 0.02 | m/s |
| `max_encoder_mismatch` | 3.0 | rad/s, encoder speed further than this from the reported velocity is a jump |
| `imu_timeout` | 0.2 | s (stamps), IMU absent after this |
| `odom_frame`, `base_frame` | `odom`, `base_link` | |
| `publish_tf` | true | also publish `odom → base_link` on `/tf` |
| `heartbeat_period` | 0.25 | s |

## Heartbeat

- **OK** while running, with the number of estimates. Also OK with "waiting for /joint_states" before the first
  sample and "no /joint_states for N s" when the simulation is paused. No input is not a fault, since CI starts the
  stack without the simulation.
- **WARN** while the IMU is absent ("no /imu: wheels only").
- **WARN** for 2 s after a dropped sample (missing joints, a repeated stamp) or a clock reset, with the reason.

## Tests

`cargo test` runs the unit tests of every module plus `src/scenarios.rs`, one test per acceptance criterion.
`src/synth.rs` (the card's mock) drives a bicycle-model robot along legs and samples `/joint_states` and `/imu` at
50 Hz. Optionally it adds the simulation's noise: 1024 encoder ticks per revolution, wheel velocity σ 0.05 rad/s,
steering σ 0.002 rad, gyro σ 0.005 rad/s with bias random walk, and wheel slip of 0.075 × |curvature| as measured in
Unity.

| Criterion | Limit | Synthetic result |
| --- | --- | --- |
| Final position error, noiseless (straight 10 m, R = 2 m circle, stop-and-go) | < 1 % | ≤ 0.04 % |
| Drift with the sim's noise over about 65 m of tight turns, reversing and stops | < 2 %, < 3° | ≤ 1.9 %, ≤ 1.8° |
| Standstill reported after the stop | ≤ 0.2 s | passes |
| Position covariance grows while driving forward, flat at standstill | | passes |
| True error within 3σ (x, y and yaw), 10 seeds | ≥ 99 % | 99.96 % |
| Same output for any callback order of the two topics | identical | passes |

## In the simulation

`scripts/odom_eval.py` compares `/odom` with `/ground_truth/odom` until the metrics recorder (#23) exists. It
reports drift, yaw error, the share of samples within 3σ, and the standstill latency. Start it right after
`/sim/reset`:

```bash
python3 delivery_bot_odometry/scripts/odom_eval.py --duration 120 --ros-args -p use_sim_time:=true
```

Results in CitySim, with the default sensor noise, on the plaza at the map origin, driving figure eights with R = 2.5 m
(close to the minimum turning radius):

| Drive | Distance | Drift | Yaw error (final / max) | Within 3σ | Standstill latency |
| --- | --- | --- | --- | --- | --- |
| Continuous, 1.0–1.2 m/s, with stops and a reverse leg | 64.7 m | 0.37 % | 2.7° / 7.4° | 100 % | 0.00 s |
| Grid steps: 0.5 m at 0.6 m/s, then a halt (128 steps) | 62.1 m | 1.03 % | 0.5° / 1.8° | 100 % | ≤ 0.04 s |

## Limitations

- **Slip in turns isn't corrected.** In tight turns the speed reads about 3 % low. The covariance accounts for it,
  but the estimate doesn't.
- **Gyro bias in long turns without a halt.** Without a halt or a straight, nothing observes the gyro bias, and the
  simulated IMU's bias random walk is large (placeholder MEMS values). That's why the yaw error peaks at 7.4° on the
  continuous drive. The grid-step loop halts every 0.5 m, and then the bias stays calibrated.
- **Clock jumps restart the filter.** A clock jump back restarts it at the origin. A teleport without a clock reset
  (`/sim/reset` keeps the clock) isn't detected: odometry just continues from its last pose, which is correct for
  `odom`. Localization (#8) re-anchors `map → odom`.
