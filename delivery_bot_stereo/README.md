# delivery_bot_stereo

Stereo depth from scratch ([delivery_bot_core#10](https://github.com/leonst2/delivery_bot_core/issues/10)). The
`stereo` executable rectifies rgb8 images, matches the rectified pair and projects reliable matches to `base_link`.
It does not use OpenCV.

| Topic | Type | Direction |
| --- | --- | --- |
| `/stereo/{left,right}/image_raw` | `sensor_msgs/Image`, rgb8 | input |
| `/stereo/{left,right}/camera_info` | `sensor_msgs/CameraInfo` | input |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | input |
| `/stereo/disparity` | `sensor_msgs/Image`, 32FC1 | output, left optical frame |
| `/stereo/points` | `sensor_msgs/PointCloud2`, x/y/z float32 | output, `base_link` |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` | output |

The images must have identical timestamps and their optical frame IDs must agree with their camera infos. The
camera infos must contain calibrated intrinsics, rectification rotations and horizontal projection matrices with
a positive baseline. `plumb_bob` distortion (five coefficients, or none) is supported; binning and cropped ROIs are
rejected. The transforms from `base_link` to both optical frames must be available and agree with the baseline and
rectification. Invalid calibration, unsupported images and missing transforms are reported; no cloud is published
using a guessed pose.
The heartbeat is OK while waiting for initial inputs, and WARN on processing errors or if processed stereo images
become stale.

Rectification uses inverse mapping and bilinear interpolation; the simulator's zero-distortion parallel cameras have
an identity map. A census-window cost, uniqueness test, left-right consistency check and subpixel refinement remove
ambiguous matches. Disparity is in pixels, and invalid pixels are NaN. Points use the rectified pinhole model and
the optical TF; points at or below `ground_max_z` are discarded, then one point is retained per 5 cm voxel.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `max_disparity` | 32 | Maximum searched positive disparity in pixels (minimum 4, to allow a non-adjacent uniqueness candidate). With the sim calibration this corresponds to approximately 1 m minimum depth. Increase for nearer objects at additional CPU cost. |
| `window_radius` | 3 | Census-cost aggregation radius in pixels |
| `uniqueness_percent` | 15 | Minimum cost separation from a non-adjacent disparity |
| `consistency_pixels` | 1.0 | Maximum left/right disparity disagreement |
| `max_census_cost` | 7.0 | Maximum average census Hamming cost per pixel |
| `voxel_size` | 0.05 | Voxel side in metres (minimum 0.05) |
| `ground_max_z` | 0.08 | Remove points at or below this `base_link` height in metres |
| `max_depth` | 20.0 | Maximum optical-axis depth in metres |
| `base_frame` | `base_link` | Output cloud frame |
| `heartbeat_period` | 0.25 | Wall-clock heartbeat period in seconds, at most 0.5 |

## Test

```bash
colcon build --packages-up-to delivery_bot_stereo
colcon test --packages-select delivery_bot_stereo
colcon test-result --verbose
```

Tests generate synthetic synchronized images with known integer and subpixel shifts, occlusions and textureless
regions; they exercise the ROS node with mock camera infos and TF. They measure median depth error, gross outliers
(relative error over 20%), voxel uniqueness and 640×480 processing time. Synthetic results do not replace a live
evaluation against Unity's optional `/stereo/left/depth_gt`. The 200 ms timing limit is asserted locally, but only
reported in CI, where shared runners and concurrent tests make wall-clock timings unreliable.
