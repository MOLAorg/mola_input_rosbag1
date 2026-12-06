# mola_input_rosbag1: AI agent context

## What this package is

A MOLA `RawDataSourceBase` module (`mola::Rosbag1Dataset`) that replays ROS 1
`.bag` files as MRPT observations, without a ROS 1 installation. It is also an
`OfflineDatasetSource` (random access, ground truth) and exposes the bag's
`/tf` tree as a `mola::TransformTreeSource`. See `README.md` for the supported
message types and parameters. Docs: https://docs.mola-slam.org/latest/

## Layout

| path | what |
|---|---|
| `include/mola_input_rosbag1/`, `src/` | the module |
| `apps/` | `rosbag1-info` (bag summary) and `mola-sm-attach-from-rosbag1` (adds bag observations, e.g. images, to simplemap keyframes) |
| `ros1/` | vendored ROS 1 bag reader, message definitions and `console_bridge`: upstream code, do not reformat; one local change: `roslz4_buffToBuffDecompress()` falls back to liblz4's frame decoder for LZ4 frames of other bag writers |
| `mrpt_ros_bridge/` | git submodule (branch `ros1-mola-vendored`): ROS 1 message to MRPT conversions, built as a static library |
| `mola-cli-launchs/` | `mola-cli` launch files (viewer, ROS 1 to ROS 2 bridge, dataset examples) |

## Build and test

On the development server, in the shared colcon workspace:

```bash
cd ~/ros2_ws
colcon build --packages-select mola_input_rosbag1
```

Elsewhere, clone with `--recurse-submodules` into the `src/` of a ROS 2 colcon
workspace, then:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to mola_input_rosbag1
```

There are no unit tests yet: check a change by replaying a bag, e.g.
`ROSBAG1_FILE=<file.bag> mola-cli mola-cli-launchs/rosbag1_lidar.yaml`.
CI: `.github/workflows/build-ros.yml` (colcon build on ROS 2 Docker images) and
`check-clang-format.yml`.

## Code style

- clang-format-14 with the repo's `.clang-format`: `./formatter.sh` (`--check`
  for a dry run). It covers `src/`, `apps/` and `include/` only.
- Braces on every `if`/`for`/`while`, never one-line statements.
- One variable per declaration.
- Anonymous namespaces instead of `static` for file-local symbols.
- American spelling. No long dashes. Comments short and generic.

## Key dependencies

`mola_kernel`, MRPT 3 (`mrpt_obs`, `mrpt_maps`; released in rosdistro as
`mrpt3`, MRPT 2.x is not supported), `tf2`, `tf2_geometry_msgs`,
`geometry_msgs`, `mrpt_libros_bridge` and `sensor_msgs` (RGB-D cameras: ROS 1
images are copied into ROS 2 messages for `mrpt::ros2bridge::RgbdAssembler`),
CLI11, and the system libraries of the vendored bag reader (Boost, bzip2, lz4).

## ABI and versions

- Shared libraries get the SOVERSION `MAJOR.MINOR` of `package.xml`, so a patch
  release must keep the ABI. Changing the layout of a public type (data members
  added, removed or reordered, virtual functions) or an exported signature
  needs a minor bump (`catkin_prepare_release --bump minor`).
- A `version_gte` in `package.xml` must never exceed the version in the
  dependency's own `package.xml`: the release pipeline cannot satisfy it.
- **Compatibility gates:** when code is gated by a header check, feature macro or version test (`__has_include`, `*_HAS_*`, `MRPT_VERSION >= ...`) only so it builds against dependency versions already released in the active ROS 2 distros, add it to "Compatibility gates" below (gate, dependency, first version with it, date). About once a month, check whether every active (non-EOL) ROS 2 distro ships that version (`ros/rosdistro` `<distro>/distribution.yaml`, then the binary sync); once all do, delete the fallback code and the entry.

## Compatibility gates

Last checked 2026-11-30, against the binary sync of humble, jazzy, kilted (active until its EOL is
announced) and lyrical, and rosdistro for rolling (no synced binaries for its platform yet).

| Gate | Used in | Provided by | First version | Added | In all active distros |
|---|---|---|---|---|---|
| `__has_include(<mola_kernel/utils/simplemap_attach_observations.h>)` | `apps/mola-sm-attach-from-rosbag1.cpp` | mola_kernel | 3.5.0 | 2026-11-06 | no: jazzy (3.4.0), lyrical (3.3.0) |
| `__has_include(<mrpt/ros2bridge/rgbd.h>)` (`MOLA_ROS2BRIDGE_HAS_RGBD`) | `src/Rosbag1Dataset.cpp` | mrpt_libros_bridge | 4.3.0 | 2026-12-03 | no: humble (4.2.0), jazzy (4.1.0), lyrical (4.0.0) |
| `MOLA_KERNEL_RDS_HAS_LIDAR_BEAM_CORRECTION` | `src/Rosbag1Dataset.cpp` | mola_kernel | first release after 3.7.0 | 2026-12-06 | no: not released yet |
