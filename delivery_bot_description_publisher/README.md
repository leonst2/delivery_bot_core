# delivery_bot_description_publisher

Own URDF parser that publishes the robot description and its TF tree: `/robot_description`, the fixed joints on
`/tf_static` and the moving joints, driven by `/joint_states`, on `/tf`. It replaces `robot_state_publisher`, which
the stack must not use (neither `urdf` nor `kdl_parser`).

| | |
| --- | --- |
| Card | [delivery_bot_core#5](https://github.com/leonst2/delivery_bot_core/issues/5) |
| Language | C++ (rclcpp), tinyxml2, Eigen |
| Executable | `description_publisher` |
| Libraries | `description_core` (no ROS: `parse_urdf`, `joint_transform`), `description_ros` (the node) |

## Interface

| Topic | Type | | |
| --- | --- | --- | --- |
| `/joint_states` | `sensor_msgs/JointState` | in | Positions of the moving joints by URDF name (rad, m) |
| `/robot_description` | `std_msgs/String` (reliable, transient-local) | out | The URDF file, verbatim, once at start |
| `/tf_static` | `tf2_msgs/TFMessage` (reliable, transient-local) | out | Every fixed joint, parent → child, once at start: sensor frames (`lidar_link`, `stereo_*_camera`, …) and their `*_optical_frame`s |
| `/tf` | `tf2_msgs/TFMessage` | out | One message per `/joint_states` message: every moving joint it has a position for, stamped with its header stamp |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` | out | See below |

`odom → base_link` on `/tf` comes from the odometry (#7) and `map → odom` from the localization (#8), not from this
node.

| Parameter | Default | |
| --- | --- | --- |
| `urdf_path` | `""` | Empty: `share/delivery_bot/urdf/delivery_bot.urdf` (package `delivery_bot`) |
| `heartbeat_period` | 0.25 s | From `common.yaml` |

**Heartbeat:**
- **ERROR** when the URDF can't be read or parsed. The detail holds the first error. The node keeps running without TF, so the health monitor shows the problem instead of a respawn loop.
- **WARN** when `/joint_states` names a joint the URDF doesn't move, or a revolute or prismatic position is outside its URDF limits (named in the detail).
- **OK** otherwise: "waiting for /joint_states" until the first message, then the joint and message counts, the age of the last `/joint_states`, and the moving joints without a position yet.

## URDF subset

- **Joints:**
  - `fixed`, `revolute`, `continuous` and `prismatic`, each with `<origin xyz rpy>`, `<axis xyz>` (default `1 0 0`, normalised with a warning) and `<limit lower upper effort velocity>`.
  - revolute and prismatic joints need `<limit>`; continuous joints may have one.
  - rpy is the URDF fixed-axis convention: R = Rz(yaw) · Ry(pitch) · Rx(roll).
  - a moving joint's transform is origin · motion(q): a rotation by q about the axis, or a translation by q along it.
  - Positions are not clamped to the limits; a measured state outside them is reported, not hidden.
- **Errors**, which stop TF:
  - `floating` and `planar` joints
  - malformed or non-finite numbers
  - unknown or duplicate links or joints
  - a missing `<limit>`, lower > upper, or a zero axis
  - any link structure other than one tree with one root
- **Ignored** without warnings: `<inertial>`, `<visual>`, `<collision>`, `<material>`, `<transmission>` and `<gazebo>`. The TF tree doesn't depend on them, so there's no warning about the root link's inertia, unlike KDL.
- **`<mimic>`:** a warning only. The joint's position comes from `/joint_states` like any other.
- **Determinism:** transforms are in URDF file order, and quaternions have a fixed sign (the first of w, x, y, z that isn't zero up to 1e-12 is positive). The same URDF and the same `/joint_states` give the same messages.

## Tests

- `test_urdf_model.cpp`:
  - The robot's URDF parses with no errors or warnings.
  - Each joint type, the defaults, and every validation error.
- `test_kinematics.cpp`: hand-computed transforms within 1e-6 for five joints:
  - suspension (about y)
  - steering (about z)
  - wheel (continuous, beyond a full turn)
  - `stereo_left_camera_optical_joint` (rpy −1.5708 0 −1.5708)
  - a prismatic joint on a tilted axis

  Plus the rpy convention, the limit check and the quaternion sign.
- `test_description_publisher_node.cpp`, in-process:
  - latched description and `/tf_static`
  - one `/tf` per `/joint_states`, carrying its stamp
  - partial messages
  - WARN for unknown and out-of-limit joints
  - ERROR for an unreadable file
