^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mola_input_rosbag1
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^


0.8.0 (2026-12-29)
------------------
* Merge pull request `#28 <https://github.com/MOLAorg/mola_input_rosbag1/issues/28>`_ from MOLAorg/fix/ros1-bridge-integer-fields
  Update mrpt_ros_bridge: read intensities of integer types
* Merge pull request `#27 <https://github.com/MOLAorg/mola_input_rosbag1/issues/27>`_ from MOLAorg/fix/update-ros1-bridge
  Update mrpt_ros_bridge: append several PointCloud2 messages to a map
* Merge pull request `#26 <https://github.com/MOLAorg/mola_input_rosbag1/issues/26>`_ from MOLAorg/perf/update-ros1-bridge
  Update mrpt_ros_bridge: faster conversion of PointCloud2
* Merge pull request `#25 <https://github.com/MOLAorg/mola_input_rosbag1/issues/25>`_ from MOLAorg/fix/exact-stamps
  Exact conversion of ROS 1 time stamps
* Merge pull request `#24 <https://github.com/MOLAorg/mola_input_rosbag1/issues/24>`_ from MOLAorg/fix/exported-dependencies
  Link the libraries the public header uses PUBLIC
* Merge pull request `#23 <https://github.com/MOLAorg/mola_input_rosbag1/issues/23>`_ from MOLAorg/feat/data-source-lidar-beam-correction
  Apply the LiDAR beam correction of mola_kernel to all observations read
* Contributors: Jose Luis Blanco-Claraco

0.7.0 (2026-12-04)
------------------
* RGB-D cameras: a ``sensors`` entry of type ``CObservation3DRangeScan`` combines depth, optional intensity and camera_info topics into ``CObservation3DRangeScan`` observations (same keys as mola_input_rosbag2). Requires mrpt_libros_bridge >= 4.3.0; older versions still build, but such a sensor entry throws.
* RGB-D cameras accept ROS 1 frame ids with a leading slash, and keep camera_info while fast-forwarding, so playback can start after the first camera_info of a bag.
* New dependencies: mrpt_libros_bridge and sensor_msgs. The mrpt_libros_bridge CMake dependency is exported, so consumers can link without the workspace environment.
* CI: drop the end-of-life Kilted leg.
* Contributors: Jose Luis Blanco-Claraco

0.6.1 (2026-12-02)
------------------
* Read LZ4 chunks written by other bag writers (e.g. Python rosbags), which previously failed to decompress.
* Faster random access: entries far behind a requested one are skipped without converting them.
* Remove the TransformTreeSource and DATASET_UI_HAS_TIME compatibility gates, now always enabled.
* Contributors: Jose Luis Blanco-Claraco

0.6.0 (2026-11-15)
------------------
* New CLI mola-sm-attach-from-rosbag1: attach observations (e.g. camera images) from ROS 1 bags to simplemap keyframes.
* Optional ground_truth_tum_file parameter (non-finite poses are dropped).
* NTU-VIRAL launch: correct the horizontal LiDAR translation.
* Requires mola_kernel >= 3.4.1.
* Contributors: Jose Luis Blanco-Claraco

0.5.1 (2026-11-01)
------------------
* Drop the OpenCV dependency: CompressedImage decoding and Bayer demosaicing with MRPT CImage (`#11 <https://github.com/MOLAorg/mola_input_rosbag1/issues/11>`_)
* Fix swapped red/blue and alpha channel handling of CompressedImage messages
* Require MRPT >= 3.3.0
* Contributors: Jose Luis Blanco-Claraco

0.5.0 (2026-09-25)
------------------
* ci: add GitHub release workflow on version tags
* Bump mrpt_ros_bridge: fix FLOAT64 per-point timestamps
* Merge pull request `#10 <https://github.com/MOLAorg/mola_input_rosbag1/issues/10>`_ from MOLAorg/feat/mrpt3
* Vendor mrpt_ros_bridge's ros1-mola-vendored branch instead of ros1
* Merge pull request `#9 <https://github.com/MOLAorg/mola_input_rosbag1/issues/9>`_ from MOLAorg/feat/mrpt3
* fix: review observations
* Use the bridge's ros1 branch, now that it builds against MRPT 3.x; fix RGB/BGR channel swap in image conversion
* Merge remote-tracking branch 'origin/develop' into feat/mrpt3
* Merge remote-tracking branch 'origin/feat/per-sensor-time-offset' into feat/mrpt3
* Merge pull request `#8 <https://github.com/MOLAorg/mola_input_rosbag1/issues/8>`_ from MOLAorg/fix/float64-per-point-timestamps
* Vendor the bridge's ros1 branch instead of ros1-mola-vendored, fixing FLOAT64 per-point timestamps
* Merge remote-tracking branch 'origin/develop' into feat/mrpt3
* Merge pull request `#6 <https://github.com/MOLAorg/mola_input_rosbag1/issues/6>`_ from MOLAorg/fix/camera-info-distortion-model
* Add an optional per-sensor time_offset to correct a constant per-sensor stamp bias
* Accept more camera_info distortion model names, and warn when one is unhandled
* Populate CObservationImage::cameraParams from sensor_msgs/CameraInfo
* Merge pull request `#5 <https://github.com/MOLAorg/mola_input_rosbag1/issues/5>`_ from MOLAorg/feat/rosbag1-comma-separated-bag-list
* Accept a comma-separated bag list in rosbag_filename
* Port to MRPT 3.x: cmake targets, TImageChannels, yaml associativity
* Merge pull request `#4 <https://github.com/MOLAorg/mola_input_rosbag1/issues/4>`_ from MOLAorg/feat/se3-odometry-as-robot-pose
* Allow reading a 3D odometry source as CObservationRobotPose
* Report the dataset playback time to the GUI (`#3 <https://github.com/MOLAorg/mola_input_rosbag1/issues/3>`_)
* Fix a segfault in findOutSensorPose, and resolve ROS1-era slashed frame ids
* Fix build warnings on newer ROS2 distro/g++
* Contributors: Jose Luis Blanco-Claraco

0.4.0 (2026-08-07)
------------------
* Expose the bag's /tf tree via mola::TransformTreeSource, so other MOLA
  modules can query the subtree of coordinate frames below a given root
  (e.g. a legged robot's joints) with poses resolved against it.
* fix: support missing timestamp channel
* Hide vendored roslz4/xxhash symbols to prevent collision with a system
  libxxhash, which could otherwise corrupt LZ4 checksum verification on
  some distros.
* update ros rolling to u26.04
* Contributors: Jose Luis Blanco-Claraco

0.3.0 (2026-07-31)
------------------
* fix clang-format
* Add use_bag_record_time option for drivers with unsynced header stamps
  Some drivers (observed on TIERS's Ouster and Livox streams) publish
  header.stamp from an internal/relative clock never synced to the
  recording PC's wall clock, which silently breaks ground-truth time
  lookup for every scan. When set on a sensor, the observation's
  timestamp is taken from the bag's own message storage time instead.
* Add support for livox_ros_driver2/CustomMsg too
* Update mrpt_ros_bridge submodule: drop deprecated point-map overloads
  Removes the CPointsMapXYZI/CPointsMapXYZIRT fromROS/toROS overloads,
  which were the source of -Wdeprecated-declarations warnings when
  building Rosbag1Dataset.cpp; CGenericPointsMap already covers the
  same conversions.
* launch: add per-app imgui_app_name for MolaVizImGui
  Sets a unique imgui_app_name in each launch file so Dear ImGui's
  layout persistence stores a separate UI configuration per app.
* Merge pull request `#1 <https://github.com/MOLAorg/mola_input_rosbag1/issues/1>`_ from MOLAorg/feature/multi-bag-gt-and-livox-custommsg
  Multi-bag input, ground-truth trajectory API, and Livox CustomMsg support
* fix: validate nav_msgs/Odometry GT quaternion; migrate toPointCloud2 off deprecated point map classes
  - Apply the same non-finite-quaternion guard already used for
  geometry_msgs/PoseStamped to the nav_msgs/Odometry ground-truth branch.
  - Update mrpt_ros_bridge submodule to a commit adding CGenericPointsMap
  fromROS/toROS overloads for sensor_msgs/PointCloud2, and switch
  toPointCloud2() to use them instead of the deprecated
  CPointsMapXYZI/CPointsMapXYZIRT classes.
* refactor: use CGenericPointsMap instead of deprecated CPointsMapXYZIRT in toLivoxCustomMsg
* feat: multi-bag input, ground-truth trajectory API, and Livox CustomMsg support
  - 'rosbag_filename' now accepts a YAML sequence of paths (merged and replayed
  jointly in time order), enabling datasets that ship sensors and ground
  truth in separate .bag files (e.g. BotanicGarden).
  - New 'ground_truth_topic' param pre-scans a geometry_msgs/PoseStamped or
  nav_msgs/Odometry topic into a full trajectory_t, exposed via the
  mola::OfflineDatasetSource ground-truth API (hasGroundTruthTrajectory() /
  getGroundTruthTrajectory()), in addition to normal per-step publishing.
  Malformed poses (e.g. non-finite quaternions) are skipped with a warning
  instead of aborting.
  - Added a livox_ros_driver/CustomMsg -> CObservationPointCloud converter
  (offset_time -> per-point time, reflectivity -> intensity, line -> ring),
  so Livox AVIA-style LiDARs publishing this message type are supported.
  - New mola-cli-launchs/rosbag1_botanicgarden.yaml example wiring all of the
  above for the BotanicGarden dataset's LIO + ground-truth bags.
* feat: support PoseStamped messages
* docs: add ros2 bridge example
* Contributors: Jose Luis Blanco-Claraco

0.2.0 (2026-06-10)
------------------
* Update mrpt_ros_bridge submodule
* fix: build of ros1 headers in gcc15
* fix: enforce c++17 so build doesn't fail with GCC-15+
* Add loader for NTU viral dataset
* Contributors: Jose Luis Blanco-Claraco

0.1.0 (2026-06-10)
------------------
* fix: don't crash for missing topic names
* feat: support compressed images and more image encoding formats
* feat: add rosbag1-info CLI app
* CI: make Kilted a required build (deps available; only Rolling still allowed to fail)
* CI: don't let unreleased-distro builds (kilted, rolling) block the matrix
* CI: build on all active ROS 2 distros (add Kilted and Rolling)
* Use distro-independent 'bzip2' rosdep key (not available as libbz2-dev on humble)
* Declare system deps for the vendored ROS1 rosbag reader (BZip2, lz4, Boost)
* Fix CI build: resolve rosdep keys and vendored bridge build
* Finish ROS1 bag input module: working reader, demos, docs and CI
* import ROS1 bag library
* Continue backporting to ROS1
* First skeleton based on ROS2 bag source
* Contributors: Jose Luis Blanco-Claraco

0.0.1 (2026-05-01)
------------------
