# mola_input_rosbag1

| Distro | Build dev | Builds | Stable release |
| --- | --- | --- | --- |
| ROS 2 Humble (u22.04) | [![Build Status](https://build.ros2.org/job/Hdev__mola_input_rosbag1__ubuntu_jammy_amd64/badge/icon)](https://build.ros2.org/job/Hdev__mola_input_rosbag1__ubuntu_jammy_amd64/) | [![Build Status](https://build.ros2.org/job/Hbin_uJ64__mola_input_rosbag1__ubuntu_jammy_amd64__binary/badge/icon)](https://build.ros2.org/job/Hbin_uJ64__mola_input_rosbag1__ubuntu_jammy_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Hbin_ujv8_uJv8__mola_input_rosbag1__ubuntu_jammy_arm64__binary/badge/icon)](https://build.ros2.org/job/Hbin_ujv8_uJv8__mola_input_rosbag1__ubuntu_jammy_arm64__binary/) | [![Version](https://img.shields.io/ros/v/humble/mola_input_rosbag1)](https://index.ros.org/?search_packages=true&pkgs=mola_input_rosbag1) |
| ROS 2 Jazzy (u24.04) | [![Build Status](https://build.ros2.org/job/Jdev__mola_input_rosbag1__ubuntu_noble_amd64/badge/icon)](https://build.ros2.org/job/Jdev__mola_input_rosbag1__ubuntu_noble_amd64/) | [![Build Status](https://build.ros2.org/job/Jbin_uN64__mola_input_rosbag1__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__mola_input_rosbag1__ubuntu_noble_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Jbin_unv8_uNv8__mola_input_rosbag1__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Jbin_unv8_uNv8__mola_input_rosbag1__ubuntu_noble_arm64__binary/) | [![Version](https://img.shields.io/ros/v/jazzy/mola_input_rosbag1)](https://index.ros.org/?search_packages=true&pkgs=mola_input_rosbag1) |
| ROS 2 Kilted (u24.04) | [![Build Status](https://build.ros2.org/job/Kdev__mola_input_rosbag1__ubuntu_noble_amd64/badge/icon)](https://build.ros2.org/job/Kdev__mola_input_rosbag1__ubuntu_noble_amd64/) | [![Build Status](https://build.ros2.org/job/Kbin_uN64__mola_input_rosbag1__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Kbin_uN64__mola_input_rosbag1__ubuntu_noble_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Kbin_unv8_uNv8__mola_input_rosbag1__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Kbin_unv8_uNv8__mola_input_rosbag1__ubuntu_noble_arm64__binary/) | [![Version](https://img.shields.io/ros/v/kilted/mola_input_rosbag1)](https://index.ros.org/?search_packages=true&pkgs=mola_input_rosbag1) |
| ROS 2 Lyrical (u26.04) | [![Build Status](https://build.ros2.org/job/Ldev__mola_input_rosbag1__ubuntu_resolute_amd64/badge/icon)](https://build.ros2.org/job/Ldev__mola_input_rosbag1__ubuntu_resolute_amd64/) | [![Build Status](https://build.ros2.org/job/Lbin_uR64__mola_input_rosbag1__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Lbin_uR64__mola_input_rosbag1__ubuntu_resolute_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Lbin_armv8_uRv8__mola_input_rosbag1__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Lbin_armv8_uRv8__mola_input_rosbag1__ubuntu_resolute_arm64__binary/) | [![Version](https://img.shields.io/ros/v/lyrical/mola_input_rosbag1)](https://index.ros.org/?search_packages=true&pkgs=mola_input_rosbag1) |
| ROS 2 Rolling (u26.04) | [![Build Status](https://build.ros2.org/job/Rdev__mola_input_rosbag1__ubuntu_resolute_amd64/badge/icon)](https://build.ros2.org/job/Rdev__mola_input_rosbag1__ubuntu_resolute_amd64/) | [![Build Status](https://build.ros2.org/job/Rbin_uR64__mola_input_rosbag1__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Rbin_uR64__mola_input_rosbag1__ubuntu_resolute_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Rbin_unv8_uRv8__mola_input_rosbag1__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Rbin_unv8_uRv8__mola_input_rosbag1__ubuntu_resolute_arm64__binary/) | [![Version](https://img.shields.io/ros/v/rolling/mola_input_rosbag1)](https://index.ros.org/?search_packages=true&pkgs=mola_input_rosbag1) |

In the "Builds" column, the top badge is for `amd64` and the bottom one for `arm64`.

A MOLA `RawDataSource` module that reads **ROS 1 `.bag` files** and exposes their
contents as MOLA observations, **without requiring a ROS 1 installation**.

The ROS 1 bag (de)serialization, message definitions, and `rosbag_storage`
reader are *vendored* inside this package (see the `ros1/` and
`mrpt_ros_bridge/` subdirectories), so the module builds and runs in a pure
ROS 2 (or even non-ROS) colcon workspace.

Typical uses:

- Feed a legacy ROS 1 dataset into **MOLA LiDAR Odometry** or any other MOLA
  consumer.
- Turn MOLA into a **ROS 1 -> ROS 2 bridge**: read a `.bag` and re-publish its
  streams as ROS 2 topics + `/tf`, in real time (see demo below).
- Inspect raw sensor streams in the MOLA visualizer.

## Supported message types

| ROS 1 message type        | MOLA / MRPT observation        |
|---------------------------|--------------------------------|
| `sensor_msgs/Imu`         | `CObservationIMU`              |
| `sensor_msgs/Image`       | `CObservationImage` (mono8, mono16, rgb8, bgr8, rgba8, bgra8, bayer_rggb8, bayer_bggr8, bayer_gbrg8, bayer_grbg8) |
| `sensor_msgs/CompressedImage` | `CObservationImage` (JPEG, PNG, BMP, TGA, GIF, PSD, HDR, PNM) |
| `sensor_msgs/PointCloud2` | `CObservationPointCloud` (XYZ / XYZI / XYZIRT) or `CObservationRotatingScan` |
| `livox_ros_driver/CustomMsg`, `livox_ros_driver2/CustomMsg` | `CObservationPointCloud` (XYZIRT: intensity=reflectivity, ring=line, time=offset_time) |
| `sensor_msgs/LaserScan`   | `CObservation2DRangeScan`      |
| `sensor_msgs/NavSatFix`   | `CObservationGPS`              |
| `nav_msgs/Odometry`       | `CObservationOdometry` (planar; see note below) |
| `geometry_msgs/PoseStamped`, `geometry_msgs/PoseWithCovarianceStamped` | `CObservationRobotPose` (full SE(3) + 6x6 covariance) |
| `sensor_msgs/Image` or `CompressedImage` (depth, intensity) + `CameraInfo` | `CObservation3DRangeScan` (RGB-D cameras, see below) |
| `tf2_msgs/TFMessage` (`/tf`, `/tf_static`) | transform tree (sensor pose lookup) |

`CObservationOdometry` is a planar type: it holds only `(x, y, yaw)` and a 2D
twist `(vx, vy, wz)`. For a 3D odometry source -- a legged robot, a VIO, an
aerial platform -- that discards `z`, roll, pitch and the covariance the source
publishes. To keep them, ask for the SE(3) type explicitly:

```yaml
sensors:
  - topic: /state_estimator/odometry
    sensorLabel: odom
    type: CObservationRobotPose   # instead of the automatic CObservationOdometry
```

The automatic mapping is unchanged, so existing configurations keep the planar
behavior. A source that publishes an all-zero covariance is given a default of
10 cm / 2 deg rather than being read as an exact measurement.

Topics with no known mapping are ignored (a one-time warning is logged).

### RGB-D cameras

A `sensors` entry of `type: CObservation3DRangeScan` combines the topics of an
RGB-D (or depth-only) camera into `CObservation3DRangeScan` observations, with
the same keys as in `mola_input_rosbag2`. For example, a TUM RGB-D bag:

```yaml
base_link_frame_id: openni_camera       # TUM bags have no base_link in /tf
sensors:
  - topic: /camera/depth/image          # 16UC1 (mm), 32FC1 (m) or compressedDepth
    type: CObservation3DRangeScan
    sensorLabel: rgbd
    intensity_topic: /camera/rgb/image_color   # optional; raw or compressed
    max_time_offset: 0.020             # [s] to pair depth and intensity frames (default: 0.010)
    #camera_info_topic: ...            # default: sibling "camera_info" topic
    #intensity_camera_info_topic: ...  # default: sibling "camera_info" topic
    #max_range: 10.0                   # [m]
```

Depth and intensity frames are paired by header stamp. Cameras that do not
synchronize both streams need a larger `max_time_offset`: in the TUM bags they
are up to ~18 ms apart, and the default drops a quarter (freiburg1_xyz) to two
thirds (freiburg1_desk) of the frames.

The observations are built by `mrpt::ros2bridge::RgbdAssembler`, so this needs
`mrpt_libros_bridge` >= 4.3.0: built against an older version, such a sensor
entry throws an exception.

## Sensor poses and `/tf`

The pose of each sensor in the robot body frame is looked up from the bag's
`/tf` and `/tf_static` tree, as the transform
`base_link_frame_id` -> `<message frame_id>`.

- Set `base_link_frame_id` to the name of your robot body frame. Note that many
  ROS 1 bags use *namespaced* frames (e.g. `r1/base_link` instead of
  `base_link`).
- If the relevant transform is not yet available when a message is read (e.g.
  the first few messages before any `/tf`), that single observation is dropped
  and a throttled warning lists the currently known tf frames, which is handy
  for discovering the correct `base_link_frame_id`.
- If your bag has no `/tf`, override the pose per sensor with
  `fixed_sensor_pose` (see the example in `rosbag1_lidar.yaml`).

## Parameters

| Param | Required | Default | Description |
|-------|----------|---------|-------------|
| `rosbag_filename`    | yes | -          | Path to the input `.bag` file, **or a YAML sequence of paths** to merge and replay jointly in time order (e.g. a sensors bag plus a separate ground-truth-only bag). |
| `base_link_frame_id` | no  | `base_link`| Robot body frame for tf pose lookup. |
| `time_warp_scale`    | no  | `1.0`      | Playback speed multiplier. |
| `read_ahead_length`  | no  | `15`       | Number of messages pre-read ahead. |
| `start_paused`       | no  | `false`    | Start playback paused. |
| `sensors`            | no  | auto       | Explicit list of topics, types, and pose overrides. If omitted, all topics with a known mapping are exposed automatically using the topic name as `sensorLabel`. |
| `ground_truth_topic` | no  | -          | Topic (`geometry_msgs/PoseStamped` or `nav_msgs/Odometry`) pre-scanned at start-up into a full trajectory, exposed via the `mola::OfflineDatasetSource` ground-truth API (`hasGroundTruthTrajectory()` / `getGroundTruthTrajectory()`), e.g. for `evo`-style evaluation. This is independent from (and can be combined with) listing the same topic under `sensors` for normal per-timestep publishing as a `CObservationRobotPose`/`CObservationOdometry`. |
| `ground_truth_tum_file` | no | - | Ground-truth trajectory as a TUM text file (`t x y z qx qy qz qw`, `#` comments allowed), exposed through the same ground-truth API, e.g. to draw it in the GUI. Takes precedence over `ground_truth_topic`. |

The parameters common to all MOLA data sources also apply, e.g. the opt-in
LiDAR beam elevation correction (`lidar_beam_correction`,
`lidar_beam_correction_file` or the environment variable
`MOLA_BEAM_CORRECTION_YAML`), whose entries can be named after the topic of
the point clouds or their `sensorLabel`. It needs a `mola_kernel` with that
feature; see the
[MOLA docs](https://docs.mola-slam.org/latest/supported-sensors.html).

See `mola-cli-launchs/rosbag1_lidar.yaml` for a fully documented `sensors`
example, and `mola-cli-launchs/rosbag1_botanicgarden.yaml` for an example
combining multiple input bags with `ground_truth_topic`.

## Demos

Two ready-to-use `mola-cli` launch files are provided under
`mola-cli-launchs/`.

### 1. Visualize raw LiDAR streams

```bash
ROSBAG1_FILE=/path/to/dataset.bag \
  mola-cli src/mola_input_rosbag1/mola-cli-launchs/rosbag1_lidar.yaml
```

### 2. ROS 1 -> ROS 2 bridge

Example for the NTU Viral dataset:

```bash
ROSBAG1_FILE=/mnt/storage/ntu-viral/eee_01/eee_01.bag \
mola-cli \
  src/mola_input_rosbag1/mola-cli-launchs/rosbag1_ntu_viral.yaml \
  src/mola_input_rosbag1/mola-cli-launchs/publish_to_ros2.yam
```

Then, in another terminal with ROS 2 sourced:

```bash
ros2 topic list
ros2 topic echo /your_topic
rviz2
```

If your bag uses namespaced frames, point the body frame at the right one, e.g.:

```bash
MOLA_BASE_LINK_FRAME=r1/base_link \
ROSBAG1_FILE=/path/to/dataset.bag \
  mola-cli src/mola_input_rosbag1/mola-cli-launchs/rosbag1_to_ros2.yaml
```

## CLI tools

### `rosbag1-info`

An equivalent to ROS 1's `rosbag info`, but built on the vendored ROS 1 bag
reader so it runs in a pure ROS 2 (or non-ROS) environment. Once this package
is built and the workspace sourced, the tool is on the `PATH`:

```bash
rosbag1-info /path/to/dataset.bag
```

It prints the bag path and version, recording duration, start/end wall-clock
times, file size, total message count, compression, the message types (with
their md5sums), and, per topic, the message count, average frequency and type:

```
path:        /path/to/dataset.bag
version:     2.0
duration:    208.8s (3min 28s)
start:       Oct 18 2022 06:12:24.58 (1666066344.58)
end:         Oct 18 2022 06:15:53.36 (1666066553.36)
size:        1.9 GB
messages:    150843
compression: none
types:       nav_msgs/Odometry [cd5e73d190d741a2f92e81eda573aca7]
             sensor_msgs/Imu [6a62c6daae103f4ff57a132d6f95cec2]
             sensor_msgs/PointCloud2 [1158d486dd51d683ce2f1be655c3c181]
topics:      /imu/data          73279 msgs @   399.6 Hz : sensor_msgs/Imu
             /odom              37195 msgs @   200.0 Hz : nav_msgs/Odometry
             /velodyne_points    2071 msgs @     9.9 Hz : sensor_msgs/PointCloud2
```

### `mola-sm-attach-from-rosbag1`

Adds observations from a bag (e.g. camera images, for visual place recognition)
to the keyframes of an existing `.simplemap`. Each observation goes to the
keyframe closest in time (`--max-age`, default 0.5 s), and each keyframe keeps
the closest one per topic, so none is stored twice. Images are written as
jpg/png files to `<output>_Images/` (the external files of the input map are
hard-linked there too); observations already in the map are not added again.

```bash
mola-sm-attach-from-rosbag1 -i map.simplemap -o map_cam.simplemap \
  --rosbag1 dataset.bag --topic /camera/image_raw:camera_left
```

`--topic` is repeatable (`TOPIC` or `TOPIC:LABEL`), one label per topic: each
keyframe gets one observation per label. Use `--fixed-sensor-pose
"x y z yaw pitch roll"` for bags without `/tf`, and `--image-format png` or
`inline` to change how images are stored.

The ROS 2 version is `mola-sm-attach-from-rosbag2` (package `mola_input_rosbag2`).

## Building

```bash
cd ~/ros2_ws
colcon build --packages-select mola_input_rosbag1
```

The vendored ROS 1 reader needs Boost, BZip2 and lz4 development packages
(already present in a standard ROS 2 desktop install).

## Credits

- The vendored ROS 1 `rosbag_storage` / `roscpp_core` sources under `ros1/` are
  taken from [Traj-LO](https://github.com/kevin2431/Traj-LO)
  (originally Willow Garage, BSD license).
- ROS <-> MRPT message conversions come from the
  [mrpt_ros_bridge](https://github.com/MRPT/mrpt_ros_bridge) `ros1` branch,
  vendored as a git submodule.
- Bag iteration logic is adapted from MRPT's `rosbag2rawlog`.
