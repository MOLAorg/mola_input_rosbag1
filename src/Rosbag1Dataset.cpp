/* -------------------------------------------------------------------------
 *   A Modular Optimization framework for Localization and mApping  (MOLA)
 * Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria
 * See LICENSE for license information.
 * ------------------------------------------------------------------------- */
/**
 * @file   Rosbag1Dataset.cpp
 * @brief  RawDataSource for datasets in ROS1 bag format, without a ROS1 install
 * @author Jose Luis Blanco Claraco
 * @date   May 20, 2025
 */

/** \defgroup mola_input_rosbag1_grp mola_input_rosbag1_grp
 * RawDataSource for datasets in ROS1 rosbag (.bag) format.
 *
 * Portions of this program source code are based on
 * rosbag2rawlog (MRPT project), Hunter Laux, 2018, JLBC, 2018-2024.
 */

#include <mola_input_rosbag1/Rosbag1Dataset.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/initializer.h>
#include <mrpt/img/CImage.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CObservationRobotPose.h>
#include <mrpt/obs/CObservationRotatingScan.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/string_utils.h>

// MRPT <-> ROS1 message conversions (vendored mrpt_ros1bridge sub-library):
#include <mrpt/ros1bridge/gps.h>
#include <mrpt/ros1bridge/image.h>
#include <mrpt/ros1bridge/imu.h>
#include <mrpt/ros1bridge/laser_scan.h>
#include <mrpt/ros1bridge/point_cloud2.h>
#include <mrpt/ros1bridge/pose.h>
#include <mrpt/ros1bridge/time.h>
#if __has_include(<mrpt/ros2bridge/rgbd.h>)
#include <mrpt/ros2bridge/rgbd.h>
#define MOLA_ROS2BRIDGE_HAS_RGBD 1
#else
#define MOLA_ROS2BRIDGE_HAS_RGBD 0
#endif

// Vendored ROS1 message definitions and rosbag reader:
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <livox_ros_driver/CustomMsg.h>
#include <nav_msgs/Odometry.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/CompressedImage.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/image_encodings.h>
#include <tf2_msgs/TFMessage.h>

// ROS2 tf2 for the transform tree (geometry2 package, available in the build env):
#include <algorithm>
#include <cmath>
#include <cstring>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <set>
#include <tf2/buffer_core.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>

using namespace mola;

// arguments: class_name, parent_class, class namespace
IMPLEMENTS_MRPT_OBJECT(Rosbag1Dataset, RawDataSourceBase, mola)

MRPT_INITIALIZER(do_register_Rosbag1Dataset)  // NOLINT(misc-use-anonymous-namespace)
{
  MOLA_REGISTER_MODULE(Rosbag1Dataset);
}

namespace
{
/** Converts a vendored ROS1 geometry_msgs::TransformStamped into the ROS2
 *  message type expected by tf2::BufferCore. */
geometry_msgs::msg::TransformStamped toRos2Transform(const geometry_msgs::TransformStamped& in)
{
  geometry_msgs::msg::TransformStamped out;
  out.header.stamp.sec        = static_cast<int32_t>(in.header.stamp.sec);
  out.header.stamp.nanosec    = in.header.stamp.nsec;
  out.header.frame_id         = in.header.frame_id;
  out.child_frame_id          = in.child_frame_id;
  out.transform.translation.x = in.transform.translation.x;
  out.transform.translation.y = in.transform.translation.y;
  out.transform.translation.z = in.transform.translation.z;
  out.transform.rotation.x    = in.transform.rotation.x;
  out.transform.rotation.y    = in.transform.rotation.y;
  out.transform.rotation.z    = in.transform.rotation.z;
  out.transform.rotation.w    = in.transform.rotation.w;
  return out;
}

/** sensor_msgs/Image -> mrpt::img::CImage.
 *
 *  The plain encodings are handled by the bridge; only the Bayer patterns are
 *  handled here.
 */
mrpt::img::CImage imageFromROS(const sensor_msgs::Image& image)
{
  namespace enc = sensor_msgs::image_encodings;
  using mrpt::img::BayerPattern;

  const std::string& encoding = image.encoding;

  std::optional<BayerPattern> pattern;
  if (encoding == enc::BAYER_RGGB8)
  {
    pattern = BayerPattern::RGGB;
  }
  else if (encoding == enc::BAYER_BGGR8)
  {
    pattern = BayerPattern::BGGR;
  }
  else if (encoding == enc::BAYER_GBRG8)
  {
    pattern = BayerPattern::GBRG;
  }
  else if (encoding == enc::BAYER_GRBG8)
  {
    pattern = BayerPattern::GRBG;
  }

  if (!pattern)
  {
    return mrpt::ros1bridge::fromROS(image);
  }

  ASSERT_GE_(image.data.size(), static_cast<size_t>(image.step) * image.height);

  mrpt::img::CImage out;
  out.loadFromBayerBuffer(
      static_cast<int32_t>(image.width), static_cast<int32_t>(image.height), image.data.data(),
      image.step, *pattern);
  return out;
}

/** Manual conversion sensor_msgs/CameraInfo -> mrpt::img::TCamera. Unknown
 *  distortion models are left as DistortionModel::none rather than guessing a
 *  wrong one, and set `recognized` to false so the caller can warn: silently
 *  dropping a real distortion is far more damaging than an unhandled model,
 *  since every feature is then mislocated by a fixed, purely radial amount that
 *  no amount of outlier rejection can catch.
 *
 *  Model names are not standardized across calibration toolchains, so the
 *  common aliases are accepted for each of the two supported families.
 *
 *  `isRectified`: the images of this topic are already rectified, so the ROS
 *  convention applies: the valid intrinsics are those of the projection matrix
 *  P (which differ from K after rectification) and there is no distortion left
 *  to model. Using K and D there would distort an already-undistorted image.
 */
mrpt::img::TCamera cameraInfoFromROS(
    const sensor_msgs::CameraInfo& info, bool isRectified, bool& recognized)
{
  mrpt::img::TCamera cam;
  cam.ncols  = info.width;
  cam.nrows  = info.height;
  recognized = true;

  if (isRectified)
  {
    cam.setIntrinsicParamsFromValues(info.P[0], info.P[5], info.P[2], info.P[6]);
    cam.distortion = mrpt::img::DistortionModel::none;
    return cam;
  }

  cam.setIntrinsicParamsFromValues(info.K[0], info.K[4], info.K[2], info.K[5]);

  const std::vector<double>& d   = info.D;
  const auto                 dAt = [&d](size_t i) { return i < d.size() ? d[i] : 0.0; };

  if (info.distortion_model == "plumb_bob" || info.distortion_model == "radtan")
  {
    cam.setDistortionPlumbBob(dAt(0), dAt(1), dAt(2), dAt(3), dAt(4));
  }
  else if (info.distortion_model == "rational_polynomial")
  {
    // ROS orders D as [k1 k2 p1 p2 k3 k4 k5 k6], which is exactly MRPT's
    // 8-coefficient plumb_bob layout, so no coefficient is dropped.
    cam.setDistortionPlumbBob(dAt(0), dAt(1), dAt(2), dAt(3), dAt(4));
    cam.k4(dAt(5));
    cam.k5(dAt(6));
    cam.k6(dAt(7));
  }
  else if (
      info.distortion_model == "equidistant" || info.distortion_model == "fisheye" ||
      info.distortion_model == "kannala_brandt")
  {
    cam.setDistortionKannalaBrandt(dAt(0), dAt(1), dAt(2), dAt(3));
  }
  else
  {
    // An empty model with no coefficients is a legitimate way to say "already
    // undistorted"; anything else means real distortion is being discarded.
    const bool hasCoefficients = std::any_of(d.begin(), d.end(), [](double v) { return v != 0.0; });
    recognized                 = !hasCoefficients;
  }
  return cam;
}

/** True if the image topic follows the ROS `image_proc` naming convention for
 *  already-rectified images. */
bool isRectifiedImageTopic(const std::string& imageTopic)
{
  std::vector<std::string> parts;
  mrpt::system::tokenize(imageTopic, "/", parts);
  return std::any_of(
      parts.begin(), parts.end(),
      [](const std::string& s) { return s == "image_rect" || s == "image_rect_color"; });
}

/** Finds the `sensor_msgs/CameraInfo` topic paired with an image topic,
 *  following the standard ROS `image_transport` convention: the info topic
 *  lives at the parent namespace of the (possibly transport-suffixed) image
 *  topic, e.g. ".../cam/image_raw/compressed" pairs with
 *  ".../cam/camera_info". Walks up the topic path one segment at a time so it
 *  also matches ".../cam/image_raw" directly, without hardcoding "image_raw"
 *  or any particular transport suffix. */
std::optional<std::string> findCameraInfoTopic(
    const std::string& imageTopic, const std::map<std::string, std::string>& topic2type)
{
  std::string prefix = imageTopic;
  for (;;)
  {
    const auto slashPos = prefix.find_last_of('/');
    if (slashPos == std::string::npos || slashPos == 0)
    {
      break;
    }
    prefix               = prefix.substr(0, slashPos);
    const auto candidate = prefix + "/camera_info";
    const auto it        = topic2type.find(candidate);
    if (it != topic2type.end() && it->second == "sensor_msgs/CameraInfo")
    {
      return candidate;
    }
  }
  return std::nullopt;
}

/** How many recently read entries stay loaded (autoUnloadOldEntries()). */
size_t keptEntries(size_t readAheadLength) { return std::max<size_t>(10, 2 * readAheadLength); }
}  // namespace

struct Rosbag1Dataset::BagInfo
{
  BagInfo() = default;

  std::vector<std::shared_ptr<rosbag::Bag>> bags;
  rosbag::View                              full_view;

  // Sequential read cursor over all messages in the bag(s), in time order:
  rosbag::View::iterator iter;
  rosbag::View::iterator end;
  bool                   iter_initialized = false;
};

Rosbag1Dataset::Rosbag1Dataset() : bag_reader_(std::make_shared<BagInfo>())
{
  this->setLoggerName("Rosbag1Dataset");
  tfBuffer_ = std::make_shared<tf2::BufferCore>();
}

void Rosbag1Dataset::initialize_rds(const Yaml& c)
{
  using namespace std::string_literals;

  // ROS1 datatypes (note: no "/msg/" infix, unlike ROS2) -> MOLA classes:
  const std::map<std::string, std::string> mapTopic2Class = {
      {"sensor_msgs/Imu", "CObservationIMU"},
      {"sensor_msgs/Image", "CObservationImage"},
      {"sensor_msgs/CompressedImage", "CObservationImage"},
      {"sensor_msgs/PointCloud2", "CObservationPointCloud"},
      {"livox_ros_driver/CustomMsg", "CObservationPointCloud"},
      {"livox_ros_driver2/CustomMsg", "CObservationPointCloud"},
      {"sensor_msgs/LaserScan", "CObservation2DRangeScan"},
      {"sensor_msgs/NavSatFix", "CObservationGPS"},
      {"nav_msgs/Odometry", "CObservationOdometry"},
      {"geometry_msgs/PoseStamped", "CObservationRobotPose"},
      {"geometry_msgs/PoseWithCovarianceStamped", "CObservationRobotPose"},
  };

  MRPT_START
  ProfilerEntry tle(profiler_, "initialize");

  // Mandatory parameters:
  ENSURE_YAML_ENTRY_EXISTS(c, "params");
  const auto cfg = c["params"];
  MRPT_LOG_DEBUG_STREAM("Initializing with these params:\n" << cfg);

  // 'rosbag_filename' may be either a single scalar path, or a YAML sequence
  // of paths, so that several .bag files (e.g. a sensors bag plus a separate
  // ground-truth-only bag) can be merged and replayed jointly, in time order.
  //
  // Each entry may itself be a comma-separated list of paths, which is how a
  // recording split into many parts is passed through a single string: it is
  // already the convention of the offline CLI's "--input-rosbag1 a.bag,b.bag",
  // and a launch file can only offer a fixed number of sequence slots, so
  // without this a dataset with more parts than slots cannot be replayed
  // online at all.
  ENSURE_YAML_ENTRY_EXISTS(cfg, "rosbag_filename");
  const auto rosbagFilenameNode = cfg["rosbag_filename"];

  const auto appendBagsFrom = [this](const std::string& entry)
  {
    std::vector<std::string> parts;
    mrpt::system::tokenize(entry, ",", parts);
    for (const auto& p : parts)
    {
      // Skip empty entries, e.g. coming from an unset "${OPTIONAL_BAG|}"
      // mola-cli environment-variable placeholder, so that a second
      // (ground-truth) bag can be made optional in a launch file.
      if (const auto s = mrpt::system::trim(p); !s.empty()) rosbag_filenames_.push_back(s);
    }
  };

  if (rosbagFilenameNode.isSequence())
  {
    const auto seq = rosbagFilenameNode.asSequence();
    for (const auto& f : seq)
    {
      appendBagsFrom(f.as<std::string>());
    }
  }
  else
  {
    appendBagsFrom(rosbagFilenameNode.as<std::string>());
  }
  ASSERT_(!rosbag_filenames_.empty());
  rosbag_filename_ = rosbag_filenames_.front();

  YAML_LOAD_MEMBER_OPT(time_warp_scale, double);
  YAML_LOAD_MEMBER_OPT(base_link_frame_id, std::string);
  YAML_LOAD_MEMBER_OPT(read_ahead_length, size_t);
  YAML_LOAD_MEMBER_OPT(ground_truth_topic, std::string);
  YAML_LOAD_MEMBER_OPT(ground_truth_tum_file, std::string);
  paused_ = cfg.getOrDefault<bool>("start_paused", paused_);

  // Open input ros bag(s), merging them into one single chronological View:
  for (const auto& file : rosbag_filenames_)
  {
    ASSERT_FILE_EXISTS_(file);
    MRPT_LOG_INFO_STREAM("Opening: " << file);
    auto bag = std::make_shared<rosbag::Bag>();
    bag->open(file, rosbag::bagmode::Read);
    bag_reader_->bags.push_back(bag);
    bag_reader_->full_view.addQuery(*bag);
  }

  // Message count:
  bagMessageCount_ = bag_reader_->full_view.size();

  // Total time span of the input bag(s), for the GUI:
  if (bagMessageCount_ > 0)
  {
    dataset_total_time_ =
        (bag_reader_->full_view.getEndTime() - bag_reader_->full_view.getBeginTime()).toSec();
  }

  MRPT_LOG_INFO_STREAM("List of topics found in the bag (" << bagMessageCount_ << " msgs)");

  // Build map: topic name -> type
  std::map<std::string, std::string> topic2type;

  const std::vector<const rosbag::ConnectionInfo*>& connections =
      bag_reader_->full_view.getConnections();

  for (const auto& connection : connections)
  {
    topic2type[connection->topic] = connection->datatype;
    MRPT_LOG_INFO_STREAM(" " << connection->topic << " (" << connection->datatype << ")");
  }

  read_ahead_.clear();
  read_ahead_.resize(bagMessageCount_);
  rosbag_next_idx_ = 0;

  // Pre-scan all /tf_static messages and populate the tf buffer now, before
  // sequential playback starts. Static transforms are time-independent, so
  // pre-loading them ensures sensor poses are available even when /tf_static
  // appears after the first sensor messages in bag recording order.
  {
    rosbag::View tfStaticView;
    for (const auto& bag : bag_reader_->bags)
      tfStaticView.addQuery(*bag, rosbag::TopicQuery(std::vector<std::string>({"/tf_static"})));

    int nTfStatic = 0;
    for (const auto& rosmsg : tfStaticView)
    {
      const auto tfs = rosmsg.instantiate<tf2_msgs::TFMessage>();
      if (!tfs) continue;
      for (const auto& tf : tfs->transforms)
      {
        try
        {
          tfBuffer_->setTransform(toRos2Transform(tf), "bagfile", true /*isStatic*/);
          nTfStatic++;
        }
        catch (const tf2::TransformException& ex)
        {
          MRPT_LOG_ERROR_STREAM("Pre-scan /tf_static: " << ex.what());
        }
      }
    }
    if (nTfStatic > 0)
      MRPT_LOG_INFO_STREAM(
          "Pre-scanned " << nTfStatic << " static transform(s) from /tf_static. "
                         << "Known frames: " << tfBuffer_->allFramesAsString());
    else
      MRPT_LOG_WARN("No /tf_static messages found in the bag. Sensor poses will rely on /tf only.");
  }

  // Pre-scan the ground-truth topic (if any), e.g. messages coming from a
  // separate, GT-only bag file merged above, to build a full trajectory_t
  // exposed via the mola::OfflineDatasetSource ground-truth API
  // (hasGroundTruthTrajectory() / getGroundTruthTrajectory()), in addition to
  // the normal per-timestep publishing as a regular observation (if the same
  // topic is also listed under "sensors").
  trajectory_t gt;
  if (!ground_truth_tum_file_.empty())
  {
    bool loaded = false;
    try
    {
      loaded = gt.loadFromTextFile_TUM(ground_truth_tum_file_);
    }
    catch (const std::exception& e)
    {
      MRPT_LOG_WARN_STREAM("Error parsing TUM file: " << e.what());
    }
    // Drop rows with non-finite values ("nan" parses as a number):
    trajectory_t finiteGt;
    size_t       nBad = 0;
    for (const auto& [t, p] : gt)
    {
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && std::isfinite(p.yaw) &&
          std::isfinite(p.pitch) && std::isfinite(p.roll))
      {
        finiteGt.insert(t, p);
      }
      else
      {
        nBad++;
      }
    }
    if (nBad > 0)
    {
      MRPT_LOG_WARN_STREAM("Skipped " << nBad << " non-finite ground-truth pose(s).");
    }
    gt = std::move(finiteGt);

    if (loaded && !gt.empty())
    {
      MRPT_LOG_INFO_STREAM(
          "Loaded " << gt.size() << " ground-truth pose(s) from '" << ground_truth_tum_file_
                    << "'.");
    }
    else
    {
      gt.clear();
      MRPT_LOG_WARN_STREAM(
          "Could not load any ground-truth pose from TUM file '" << ground_truth_tum_file_ << "'.");
    }
  }
  else if (!ground_truth_topic_.empty())
  {
    if (topic2type.count(ground_truth_topic_) == 0)
    {
      MRPT_LOG_WARN_STREAM(
          "ground_truth_topic '" << ground_truth_topic_
                                 << "' was given but does not exist in the input bag(s).");
    }
    else
    {
      const std::string& gtType = topic2type.at(ground_truth_topic_);

      rosbag::View gtView;
      for (const auto& bag : bag_reader_->bags)
      {
        gtView.addQuery(*bag, rosbag::TopicQuery(std::vector<std::string>({ground_truth_topic_})));
      }

      size_t nGtPoses = 0;
      for (const auto& rosmsg : gtView)
      {
        mrpt::poses::CPose3D    pose;
        mrpt::Clock::time_point tim;

        if (gtType == "geometry_msgs/PoseStamped")
        {
          const auto m = rosmsg.instantiate<geometry_msgs::PoseStamped>();
          if (!m) continue;
          const auto& q = m->pose.orientation;
          if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
              !std::isfinite(q.w))
          {
            // Some datasets contain a few malformed GT entries (e.g. NaN
            // quaternion from a degenerate pose-graph node): skip them
            // rather than aborting the whole pre-scan.
            MRPT_LOG_THROTTLE_WARN_FMT(
                5.0, "Skipping ground-truth pose with non-finite quaternion on topic '%s'.",
                ground_truth_topic_.c_str());
            continue;
          }
          pose = mrpt::ros1bridge::fromROS(m->pose);
          tim  = mrpt::ros1bridge::fromROS(m->header.stamp);
        }
        else if (gtType == "nav_msgs/Odometry")
        {
          const auto m = rosmsg.instantiate<nav_msgs::Odometry>();
          if (!m) continue;
          const auto& q = m->pose.pose.orientation;
          if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
              !std::isfinite(q.w))
          {
            MRPT_LOG_THROTTLE_WARN_FMT(
                5.0, "Skipping ground-truth pose with non-finite quaternion on topic '%s'.",
                ground_truth_topic_.c_str());
            continue;
          }
          pose = mrpt::ros1bridge::fromROS(m->pose).mean;
          tim  = mrpt::ros1bridge::fromROS(m->header.stamp);
        }
        else
        {
          MRPT_LOG_THROTTLE_WARN_FMT(
              5.0,
              "ground_truth_topic '%s' has unsupported message type '%s' "
              "(supported: geometry_msgs/PoseStamped, nav_msgs/Odometry).",
              ground_truth_topic_.c_str(), gtType.c_str());
          break;
        }

        gt.insert(tim, pose);
        nGtPoses++;
      }

      if (nGtPoses > 0)
        MRPT_LOG_INFO_STREAM(
            "Pre-scanned " << nGtPoses << " ground-truth pose(s) from '" << ground_truth_topic_
                           << "' into the GT trajectory.");
      else
        MRPT_LOG_WARN_STREAM(
            "ground_truth_topic '" << ground_truth_topic_ << "' yielded no usable GT poses.");
    }
  }

  {
    std::lock_guard lk(groundTruthTrajectoryMtx_);
    groundTruthTrajectory_ = std::move(gt);
  }

  // Begin of code adapted from "Transcriber" class from rosbag2rawlog:

  // Either follow the user-provided "sensors" YAML list, or build it
  // automatically from the list of sensors:
  mrpt::containers::yaml sensorsYaml;

  if (cfg.has("sensors"))
  {
    // Get from the user config:
    ASSERT_(cfg["sensors"].isSequence());

    std::stringstream ss;
    cfg["sensors"].printAsYAML(ss);
    sensorsYaml = mrpt::containers::yaml::FromStream(ss);
  }
  else
  {
    MRPT_LOG_INFO("Automatically building list of mapped topics:");

    // create list automatically:
    sensorsYaml = mrpt::containers::yaml::Sequence();

    for (const auto& [topic, topicType] : topic2type)
    {
      auto itType = mapTopic2Class.find(topicType);
      if (itType == mapTopic2Class.end())
      {
        MRPT_LOG_INFO_FMT(
            "- Skipped %25s (%30s): no known mapping to MOLA", topic.c_str(), topicType.c_str());
        continue;
      }

      mrpt::containers::yaml s = mrpt::containers::yaml::Map();

      s["topic"] = topic;
      s["type"]  = itType->second;

      sensorsYaml.push_back(s);

      MRPT_LOG_INFO_FMT(
          "- ADDED   %25s (%30s): as %s", topic.c_str(), topicType.c_str(), itType->second.c_str());
    }
  }

  // Start creating topic observers for /tf and /tf_static:
  lookup_["/tf"].emplace_back([this](const rosbag::MessageInstance& rosmsg)
                              { return toTf<false>(rosmsg); });
  lookup_["/tf_static"].emplace_back([this](const rosbag::MessageInstance& rosmsg)
                                     { return toTf<true>(rosmsg); });

  for (auto& sensorNode : sensorsYaml.asSequence())
  {
    const mrpt::containers::yaml sensor(sensorNode);
    const std::string            topic = sensor["topic"].as<std::string>();

    std::string sensorLabel = topic;
    if (sensor.has("sensorLabel"))
    {
      sensorLabel = sensor["sensorLabel"].as<std::string>();
    }

    // Map to MOLA class: auto or manual:
    std::string sensorType;

    if (sensor.has("type"))
    {
      sensorType = sensor["type"].as<std::string>();
    }
    else
    {
      if (topic2type.count(topic) == 0)
      {
        MRPT_LOG_INFO_FMT(
            "'sensors' contains topic '%s' with no explicit 'type' field, but there are no such "
            "messages in the rosbag: it will be ignored.",
            topic.c_str());
      }
      else
      {
        auto itType = mapTopic2Class.find(topic2type.at(topic));
        if (itType == mapTopic2Class.end())
        {
          THROW_EXCEPTION_FMT(
              "'sensors' contains topic '%s' without a 'type' entry, but could not automatically "
              "determine its mapping to mrpt::obs classes.",
              topic.c_str());
        }
        sensorType = itType->second;
      }
    }

    // Optional: fixed sensorPose (then ignores/don't need "tf" data):
    std::optional<mrpt::poses::CPose3D> fixedSensorPose;
    if (sensor.has("fixed_sensor_pose") &&
        (!sensor.has("use_fixed_sensor_pose") || sensor["use_fixed_sensor_pose"].as<bool>()))
    {
      fixedSensorPose = mrpt::poses::CPose3D::FromString(
          "["s + sensor["fixed_sensor_pose"].as<std::string>() + "]"s);
    }

    // Optional: some drivers stamp messages with an internal clock never
    // synced to the recording PC's wall clock, which breaks GT time lookups.
    // See the doc comment on toPointCloud2() for details.
    bool useBagRecordTime = false;
    if (sensor.has("use_bag_record_time"))
    {
      useBagRecordTime = sensor["use_bag_record_time"].as<bool>();
    }

    // Optional: a constant correction, in seconds, added to this sensor's
    // timestamps. Unlike use_bag_record_time it does not change WHICH clock is
    // used, only shifts it, for a sensor whose stamps are consistently early or
    // late with respect to the rest of the rig (an unmodeled exposure or
    // transport latency, typically).
    double timeOffset = 0;
    if (sensor.has("time_offset"))
    {
      timeOffset = sensor["time_offset"].as<double>();
      if (timeOffset != 0.0)
      {
        MRPT_LOG_INFO_FMT(
            "- '%s' (topic '%s'): applying a constant time_offset of %+.6f s.", sensorLabel.c_str(),
            topic.c_str(), timeOffset);
      }
    }

    // Number of handlers already installed for this topic, so the offset above
    // is attached only to the one(s) added right below for this sensor entry:
    const size_t handlersBefore = lookup_.count(topic) ? lookup_.at(topic).size() : 0;

    if (sensorType == "CObservationPointCloud")
    {
      // Both sensor_msgs/PointCloud2 and livox_ros_driver(2)/CustomMsg map here;
      // pick the right converter by checking the actual ROS type in the bag.
      const std::string rosType = topic2type.count(topic) ? topic2type.at(topic) : "";
      if (rosType == "livox_ros_driver/CustomMsg" || rosType == "livox_ros_driver2/CustomMsg")
      {
        auto callback =
            [this, sensorLabel, fixedSensorPose, useBagRecordTime](const rosbag::MessageInstance& m)
        {
          return catchExceptions(
              [this, sensorLabel, m, fixedSensorPose, useBagRecordTime]()
              { return toLivoxCustomMsg(sensorLabel, m, fixedSensorPose, useBagRecordTime); });
        };
        lookup_[topic].emplace_back(callback);
      }
      else
      {
        auto callback =
            [this, sensorLabel, fixedSensorPose, useBagRecordTime](const rosbag::MessageInstance& m)
        {
          return catchExceptions(
              [this, sensorLabel, m, fixedSensorPose, useBagRecordTime]()
              { return toPointCloud2(sensorLabel, m, fixedSensorPose, useBagRecordTime); });
        };
        lookup_[topic].emplace_back(callback);
      }
    }
    else if (sensorType == "CObservationImage")
    {
      // Auto-discover this image topic's paired sensor_msgs/CameraInfo topic
      // (if any) and pre-scan its first message, so CObservationImage::
      // cameraParams is populated without requiring a launch-file override.
      std::optional<mrpt::img::TCamera> fixedCameraParams;
      const bool                        rectifiedTopic = isRectifiedImageTopic(topic);
      if (const auto infoTopic = findCameraInfoTopic(topic, topic2type); infoTopic)
      {
        rosbag::View infoView;
        for (const auto& bag : bag_reader_->bags)
        {
          infoView.addQuery(*bag, rosbag::TopicQuery(std::vector<std::string>({*infoTopic})));
        }
        auto it = infoView.begin();
        if (it != infoView.end())
        {
          if (const auto info = it->instantiate<sensor_msgs::CameraInfo>(); info)
          {
            bool modelRecognized = true;
            fixedCameraParams    = cameraInfoFromROS(*info, rectifiedTopic, modelRecognized);
            MRPT_LOG_INFO_FMT(
                "- '%s': camera intrinsics from '%s' (%ux%u, fx=%.2f, fy=%.2f, %s)",
                sensorLabel.c_str(), infoTopic->c_str(), fixedCameraParams->ncols,
                fixedCameraParams->nrows, fixedCameraParams->fx(), fixedCameraParams->fy(),
                rectifiedTopic ? "rectified topic: using P, no distortion" : "using K and D");
            if (!modelRecognized)
            {
              MRPT_LOG_WARN_FMT(
                  "- '%s': unsupported distortion_model '%s' with non-zero coefficients; the "
                  "images will be treated as undistorted, which silently biases every feature "
                  "position.",
                  sensorLabel.c_str(), info->distortion_model.c_str());
            }
          }
        }
      }
      else
      {
        MRPT_LOG_WARN_FMT(
            "- '%s' (topic '%s'): no matching sensor_msgs/CameraInfo topic found; "
            "CObservationImage::cameraParams will be left at its default (zero) value.",
            sensorLabel.c_str(), topic.c_str());
      }

      // Both sensor_msgs/Image and sensor_msgs/CompressedImage map here;
      // pick the right converter by checking the actual ROS type in the bag.
      const std::string rosType = topic2type.count(topic) ? topic2type.at(topic) : "";
      if (rosType == "sensor_msgs/CompressedImage")
      {
        auto callback = [this, sensorLabel, fixedSensorPose,
                         fixedCameraParams](const rosbag::MessageInstance& m)
        {
          return catchExceptions(
              [this, sensorLabel, m, fixedSensorPose, fixedCameraParams]()
              { return toCompressedImage(sensorLabel, m, fixedSensorPose, fixedCameraParams); });
        };
        lookup_[topic].emplace_back(callback);
      }
      else
      {
        auto callback = [this, sensorLabel, fixedSensorPose,
                         fixedCameraParams](const rosbag::MessageInstance& m)
        {
          return catchExceptions(
              [this, sensorLabel, m, fixedSensorPose, fixedCameraParams]()
              { return toImage(sensorLabel, m, fixedSensorPose, fixedCameraParams); });
        };
        lookup_[topic].emplace_back(callback);
      }
    }

    else if (sensorType == "CObservation2DRangeScan")
    {
      auto callback = [this, sensorLabel, fixedSensorPose](const rosbag::MessageInstance& m)
      {
        return catchExceptions([this, sensorLabel, m, fixedSensorPose]()
                               { return toLidar2D(sensorLabel, m, fixedSensorPose); });
      };
      lookup_[topic].emplace_back(callback);
    }
    else if (sensorType == "CObservationRotatingScan")
    {
      auto callback = [this, sensorLabel, fixedSensorPose](const rosbag::MessageInstance& m)
      {
        return catchExceptions([this, sensorLabel, m, fixedSensorPose]()
                               { return toRotatingScan(sensorLabel, m, fixedSensorPose); });
      };
      lookup_[topic].emplace_back(callback);
    }
    else if (sensorType == "CObservationIMU")
    {
      auto callback = [this, sensorLabel, fixedSensorPose](const rosbag::MessageInstance& m)
      {
        return catchExceptions([this, sensorLabel, m, fixedSensorPose]()
                               { return toIMU(sensorLabel, m, fixedSensorPose); });
      };
      lookup_[topic].emplace_back(callback);
    }
    else if (sensorType == "CObservationGPS")
    {
      auto callback = [this, sensorLabel, fixedSensorPose](const rosbag::MessageInstance& m)
      {
        return catchExceptions([this, sensorLabel, m, fixedSensorPose]()
                               { return toGPS(sensorLabel, m, fixedSensorPose); });
      };
      lookup_[topic].emplace_back(callback);
    }
    else if (sensorType == "CObservationOdometry")
    {
      auto callback = [this, sensorLabel](const rosbag::MessageInstance& m)
      { return catchExceptions([this, sensorLabel, m]() { return toOdometry(sensorLabel, m); }); };
      lookup_[topic].emplace_back(callback);
    }
    else if (sensorType == "CObservation3DRangeScan")
    {
      ASSERTMSG_(
          !useBagRecordTime,
          "Sensor '" + sensorLabel + "': use_bag_record_time is not supported for RGB-D cameras.");
      installRgbdCallbacks(sensor, sensorLabel, fixedSensorPose, timeOffset, topic2type);
    }
    else if (sensorType == "CObservationRobotPose")
    {
      auto callback = [this, sensorLabel, fixedSensorPose](const rosbag::MessageInstance& m)
      {
        return catchExceptions([this, sensorLabel, m, fixedSensorPose]()
                               { return toRobotPose(sensorLabel, m, fixedSensorPose); });
      };
      lookup_[topic].emplace_back(callback);
    }
    else if (!sensorType.empty())
    {
      THROW_EXCEPTION_FMT(
          "Unsupported sensor type '%s' for topic '%s'", sensorType.c_str(), topic.c_str());
    }

    if (timeOffset != 0.0)
    {
      auto& handlers = lookup_[topic];
      for (size_t i = handlersBefore; i < handlers.size(); i++)
      {
        handlers[i].timeOffset = timeOffset;
      }
    }

    MRPT_LOG_INFO_FMT(
        "Installing handler for topic '%s' as '%s'", topic.c_str(), sensorType.c_str());

  }  // end for each "sensor"

  // Initialize the sequential read cursor:
  bag_reader_->iter             = bag_reader_->full_view.begin();
  bag_reader_->end              = bag_reader_->full_view.end();
  bag_reader_->iter_initialized = true;

  initialized_ = true;
  MRPT_END
}  // end initialize()

void Rosbag1Dataset::spinOnce()
{
  using mrpt::system::timeDifference;

  ASSERTMSG_(initialized_, "You must call initialize() first");

  MRPT_START
  ProfilerEntry tleg(profiler_, "spinOnce");

  const auto tNow = mrpt::Clock::now();

  // Starting time:
  if (!last_play_wallclock_time_)
  {
    last_play_wallclock_time_ = tNow;
  }

  // get current replay time:
  auto         lckUIVars       = mrpt::lockHelper(dataset_ui_mtx_);
  const double time_warp_scale = time_warp_scale_;
  const bool   paused          = paused_;
  const auto   teleport_here   = teleport_here_;
  teleport_here_.reset();
  lckUIVars.unlock();

  double dt = mrpt::system::timeDifference(*last_play_wallclock_time_, tNow) * time_warp_scale;
  last_play_wallclock_time_ = tNow;

  if (!rosbag_begin_time_ && bagMessageCount_ > 0)
  {
    doReadAhead(0, true /* skip read ahead buffer */);
    rosbag_begin_time_ = read_ahead_.at(0)->timestamp;
  }

  // override by an special teleport order?
  if (teleport_here.has_value() && *teleport_here < bagMessageCount_)
  {
    if (*teleport_here > rosbag_next_idx_write_)
    {
      MRPT_LOG_INFO_STREAM("Request to fast-forward ('teleport') to timestep: " << *teleport_here);

      rosbag_next_idx_ = *teleport_here;
      doReadAhead(rosbag_next_idx_, true /* skip read ahead buffer */);

      // this will force a reset with the first valid timestamp.
      last_dataset_time_ = 0;
    }
    else
    {
      MRPT_LOG_WARN_STREAM(
          "IGNORING order to go backwards in time to index="
          << *teleport_here << " due to limitation of the sequential rosbag reader.");
    }
  }
  else
  {
    if (paused)
    {
      return;
    }
    // move forward replayed dataset time:
    last_dataset_time_ += dt;
  }

  if (rosbag_next_idx_ >= read_ahead_.size())
  {
    onDatasetPlaybackEnds();  // notify base class

    MRPT_LOG_THROTTLE_INFO(
        10.0,
        "End of dataset reached! Nothing else to publish (CTRL+C to "
        "quit)");
    return;
  }

  MRPT_LOG_THROTTLE_INFO_FMT(
      5.0, "Dataset replay progress: %lu / %lu  (%4.02f%%)",
      static_cast<unsigned long>(rosbag_next_idx_), static_cast<unsigned long>(bagMessageCount_),
      (100.0 * rosbag_next_idx_) / bagMessageCount_);

  // Publish observations up to current time:
  for (;;)
  {
    if (rosbag_next_idx_ >= rosbag_next_idx_write_)
    {
      doReadAhead(rosbag_next_idx_);
    }

    // EOF?
    if (rosbag_next_idx_ >= read_ahead_.size())
    {
      break;
    }

    // current dataset entry:
    auto& de = read_ahead_.at(rosbag_next_idx_);
    ASSERT_(de.has_value());

    // Already past the time?
    // First rawlog timestamp?
    if (auto& de_tim = de->timestamp; de_tim)
    {
      if (!rosbag_begin_time_)
      {
        rosbag_begin_time_ = de_tim.value();
      }

      double thisTim = timeDifference(*rosbag_begin_time_, de_tim.value());

      // mechanism to detect mis-timestamped datasets:
      // e.g. good sensors mixed with LiDARs with timestamps starting
      //      in UNIX epoch.
      if (std::abs(thisTim - last_dataset_time_) > 1e9)
      {
        rosbag_begin_time_ = de_tim.value();
        thisTim            = .0;
        last_dataset_time_ = thisTim;

        MRPT_LOG_THROTTLE_WARN(
            2.0,
            "Apparently mis-timestamped sensors: resetting time "
            "reference. Please, fix your sensor timestamps.");
      }

      // Reset time after a "teleport"?
      if (last_dataset_time_ == 0)
      {
        last_dataset_time_ = thisTim;
      }

      // end of playback for now?
      if (last_dataset_time_ < thisTim)
      {
        break;
      }
    }

    // Send observations out:
    if (SF::Ptr sf = de->obs; sf)
    {
      for (const auto& obs : *sf)
      {
        this->sendObservationsToFrontEnds(obs);

        if (already_pub_sensor_labels_.count(obs->sensorLabel) == 0)
        {
          already_pub_sensor_labels_.insert(obs->sensorLabel);
          MRPT_LOG_INFO_STREAM(
              "Starting streaming of '" << obs->sensorLabel << "' ("
                                        << obs->GetRuntimeClass()->className
                                        << ") from the rosbag");
        }

        MRPT_LOG_DEBUG_STREAM(
            "Publishing " << obs->GetRuntimeClass()->className
                          << " sensorLabel: " << obs->sensorLabel << " for t=" << last_dataset_time_
                          << " observation timestamp="
                          << mrpt::system::dateTimeLocalToString(obs->timestamp));
      }
    }

    // Move on:
    rosbag_next_idx_++;
  }

  {
    auto lck = mrpt::lockHelper(dataset_ui_mtx_);

    last_used_tim_index_ = rosbag_next_idx_;
    ui_dataset_time_     = last_dataset_time_;
  }

  MRPT_END
}

void Rosbag1Dataset::doReadAhead(const std::optional<size_t>& requestedIndex, bool skipBufferAhead)
{
  MRPT_START

  ASSERT_(initialized_);

  // ensure we have observation data at the desired read point, plus a few
  // more:
  const auto startIdx = rosbag_next_idx_write_;

  ASSERT_GT_(read_ahead_length_, 0);

  // End of read segment:
  size_t endIdx = 0;
  if (requestedIndex)
  {
    if (skipBufferAhead)
    {
      endIdx = *requestedIndex;
    }
    else
    {
      endIdx = *requestedIndex + read_ahead_length_;
    }
  }
  else
  {
    endIdx = rosbag_next_idx_ + read_ahead_length_;
  }

  mrpt::saturate<size_t>(endIdx, 0, read_ahead_.size() - 1);

  for (size_t idx = startIdx; idx <= endIdx; idx++)
  {
    // Entries that autoUnloadOldEntries() would drop at the end of this call
    // (all but the last keptEntries() read) cannot be asked for anymore (the
    // reader cannot go back): fast-forward over them instead of converting
    // and keeping them all, which made a jump (e.g. a skip of the first N
    // entries) cost time and memory in proportion to its length.
    const bool behind = requestedIndex.has_value() && !skipBufferAhead &&
                        idx + keptEntries(read_ahead_length_) <= endIdx;

    if (!behind)
    {
      unload_queue_.push_back(idx);  // mark as recently accessed
    }

    if (read_ahead_.at(idx).has_value())
    {
      continue;  // already read:
    }

    // The sequential reader can only move forward; idx must be the next one:
    ASSERT_EQUAL_(rosbag_next_idx_write_, idx);
    rosbag_next_idx_write_++;

    ASSERT_(bag_reader_->iter_initialized);
    ASSERT_(bag_reader_->iter != bag_reader_->end);

    const rosbag::MessageInstance rosmsg = *bag_reader_->iter;
    ++bag_reader_->iter;

    if ((skipBufferAhead && idx != endIdx) || behind)
    {
      // Still process tf (and camera_info) messages even when fast-forwarding,
      // so the transform buffer and camera models stay populated regardless of
      // skip distance:
      const auto topic = rosmsg.getTopic();
      bool       keep  = topic == "/tf" || topic == "/tf_static";
      if (const auto it = lookup_.find(topic); !keep && it != lookup_.end())
      {
        keep = std::any_of(
            it->second.begin(), it->second.end(),
            [](const TopicHandler& h) { return h.alsoWhenSkipping; });
      }
      if (keep)
      {
        to_mrpt(rosmsg);
      }
      continue;
    }

    SF::Ptr sf = to_mrpt(rosmsg);
    ASSERT_(sf);

    DatasetEntry& de = read_ahead_.at(idx).emplace();

    de.obs = sf;

    if (!sf->empty())
    {
      de.timestamp = sf->getObservationByIndex(0)->timestamp;
    }
  }

  // and also, unload() very old observations.
  autoUnloadOldEntries();

  MRPT_END
}

// See docs in base class:
size_t Rosbag1Dataset::datasetSize() const
{
  ASSERTMSG_(initialized_, "You must call initialize() first");

  return bagMessageCount_;
}

mrpt::obs::CSensoryFrame::Ptr Rosbag1Dataset::datasetGetObservations(size_t timestep) const
{
  ASSERTMSG_(initialized_, "You must call initialize() first");

  {
    auto lck             = mrpt::lockHelper(dataset_ui_mtx_);
    last_used_tim_index_ = timestep;
  }

  auto& me = const_cast<Rosbag1Dataset&>(*this);

  me.doReadAhead(timestep);

  ASSERT_(read_ahead_.at(timestep).has_value());

  return read_ahead_.at(timestep)->obs;
}

std::optional<mola::TransformTree> Rosbag1Dataset::transform_tree(
    const std::string& root, const std::optional<mrpt::Clock::time_point>& timestamp) const
{
  // No external locking is needed here: tf2::BufferCore guards its own
  // internals, so this walk may run concurrently with the thread feeding /tf.
  if (!tfBuffer_ || !tfBuffer_->_frameExists(root))
  {
    return {};
  }

  // Build the parent -> children adjacency of the whole buffer first, so the
  // subtree below 'root' can then be walked depth-first. Each node is emitted
  // before its own children are queued, which is what gives the "parents
  // before children" order the interface promises.
  std::vector<std::string> allFrames;
  tfBuffer_->_getFrameStrings(allFrames);

  const tf2::TimePoint queryTime =
      timestamp ? tf2::TimePoint(timestamp->time_since_epoch()) : tf2::TimePoint();

  std::map<std::string, std::vector<std::string>> children;
  for (const auto& f : allFrames)
  {
    std::string parent;
    if (tfBuffer_->_getParent(f, queryTime, parent) ||
        tfBuffer_->_getParent(f, tf2::TimePoint(), parent))
    {
      children[parent].push_back(f);
    }
  }

  mola::TransformTree tree;
  tree.root      = root;
  tree.timestamp = timestamp.value_or(mrpt::Clock::now());
  tree.nodes.push_back({root, {}, mrpt::poses::CPose3D::Identity()});

  // 'visited' guards against a cyclic parent chain: tf2 reassigns a frame's
  // parent on every setTransform(), so malformed input can produce one, and
  // the walk would otherwise never terminate.
  std::set<std::string>    visited = {root};
  std::vector<std::string> pending = {root};
  while (!pending.empty())
  {
    const std::string frame = pending.back();
    pending.pop_back();

    const auto itChildren = children.find(frame);
    if (itChildren == children.end())
    {
      continue;
    }

    for (const auto& child : itChildren->second)
    {
      mrpt::poses::CPose3D childInRoot;
      try
      {
        // Prefer the requested time, but fall back to the latest available
        // transform: /tf is streamed as the bag plays, so a consumer asking
        // about "now" can easily be slightly ahead of the buffered data.
        geometry_msgs::msg::TransformStamped tfMsg;
        try
        {
          tfMsg = tfBuffer_->lookupTransform(root, child, queryTime);
        }
        catch (const tf2::TransformException&)
        {
          tfMsg = tfBuffer_->lookupTransform(root, child, tf2::TimePoint());
        }

        tf2::Transform t;
        tf2::fromMsg(tfMsg.transform, t);
        childInRoot = mrpt::ros1bridge::fromROS(t);
      }
      catch (const tf2::TransformException&)
      {
        // A frame with no usable transform at this time is skipped, together
        // with its own subtree (it has no resolvable pose to draw it at).
        continue;
      }

      if (!visited.insert(child).second)
      {
        continue;
      }

      tree.nodes.push_back({child, frame, childInRoot});
      pending.push_back(child);
    }
  }

  return tree;
}

namespace
{
/** Drops one leading '/' from a TF frame name.
 *
 * ROS 1-era recordings routinely carry frame ids like "/os1_lidar", while
 * tf2 canonicalizes names when they are inserted (BufferCore::setTransform
 * strips the slash), so the tree ends up holding "os1_lidar". Looking it up
 * with the raw header value therefore never matches, and every observation
 * from such a bag gets dropped. Canonicalizing here too makes both sides
 * agree, which is what tf2 itself does.
 */
std::string stripLeadingSlash(const std::string& frame)
{
  if (frame.size() > 1 && frame.front() == '/') return frame.substr(1);
  return frame;
}
}  // namespace

bool Rosbag1Dataset::findOutSensorPose(
    mrpt::poses::CPose3D& des, const std::string& frameRaw, const std::string& referenceFrameRaw,
    const std::optional<mrpt::poses::CPose3D>& fixedSensorPose, const std::string_view label)
{
  if (fixedSensorPose)
  {
    des = fixedSensorPose.value();
    return true;
  }

  const std::string frame          = stripLeadingSlash(frameRaw);
  const std::string referenceFrame = stripLeadingSlash(referenceFrameRaw);

  try
  {
    geometry_msgs::msg::TransformStamped ref_to_trgFrame =
        tfBuffer_->lookupTransform(referenceFrame, frame, {} /*latest value*/);

    tf2::Transform tf;
    tf2::fromMsg(ref_to_trgFrame.transform, tf);
    des = mrpt::ros1bridge::fromROS(tf);

    MRPT_LOG_DEBUG_FMT(
        "[findOutSensorPose] Found pose %s -> %s: %s", referenceFrame.c_str(), frame.c_str(),
        des.asString().c_str());

    return true;
  }
  catch (const tf2::TransformException& ex)
  {
    // This is expected for messages that arrive before their /tf data, or when
    // the configured 'base_link_frame_id' does not match the bag's frames.
    // Avoid throwing here (it would be very slow due to backtrace generation
    // when it happens for many messages): just warn (throttled) and let the
    // caller drop this single observation.
    // Built as a stream, not with a printf-style variadic call. The former
    // FMT version of this line segfaulted: a mismatch between its format
    // string and its arguments had printf walk a non-pointer, so a path whose
    // whole purpose is to warn and continue took the process down instead.
    // A warning must never be able to do that, whatever provoked it.
    MRPT_LOG_THROTTLE_WARN_STREAM(
        5.0, "[findOutSensorPose] Could not look up transform '"
                 << referenceFrame << "' <- '" << frame << "' (label='" << std::string(label)
                 << "'): " << ex.what()
                 << "\nDropping affected observations until the transform becomes available. "
                    "Currently known tf frames:\n"
                 << tfBuffer_->allFramesAsString());
    return false;
  }
}

Rosbag1Dataset::Obs Rosbag1Dataset::toPointCloud2(
    std::string_view label, const rosbag::MessageInstance& rosmsg,
    const std::optional<mrpt::poses::CPose3D>& fixedSensorPose, bool useBagRecordTime)
{
  const auto pts = rosmsg.instantiate<sensor_msgs::PointCloud2>();
  ASSERT_(pts);

  auto ptsObs         = mrpt::obs::CObservationPointCloud::Create();
  ptsObs->sensorLabel = label;
  ptsObs->timestamp   = useBagRecordTime ? mrpt::ros1bridge::fromROS(rosmsg.getTime())
                                         : mrpt::ros1bridge::fromROS(pts->header.stamp);

  bool sensorPoseOK = findOutSensorPose(
      ptsObs->sensorPose, pts->header.frame_id, base_link_frame_id_, fixedSensorPose, label);
  if (!sensorPoseOK)
  {
    return {};  // tf not yet available: drop this observation (warning already logged)
  }

  // Convert points:
  std::set<std::string> fields = mrpt::ros1bridge::extractFields(*pts);

  // We need X Y Z:
  if (!fields.count("x") || !fields.count("y") || !fields.count("z"))
  {
    return {};
  }

  if (fields.count("ring") || fields.count("time") || fields.count("timestamp") ||
      fields.count("t"))
  {
    // XYZIRT
    auto mrptPts       = mrpt::maps::CGenericPointsMap::Create();
    ptsObs->pointcloud = mrptPts;

    if (!mrpt::ros1bridge::fromROS(*pts, *mrptPts))
    {
      THROW_EXCEPTION("Could not convert pointcloud from ROS to CGenericPointsMap");
    }

    // Fix timestamps for Livox driver:
    // It uses doubles for timestamps, but they are actually nanoseconds!
    // Note: a "ring" field alone (no "time"/"timestamp"/"t" field) leaves no
    // timestamp buffer registered, so this fix-up is skipped in that case.
    auto ts =
        mrptPts->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
    if (ts && !ts->empty())
    {
      const auto [minIt, maxIt] = std::minmax_element(ts->begin(), ts->end());
      const float time_span     = *maxIt - *minIt;
      if (time_span > 1e5F)
      {
        // they must be nanoseconds, convert to seconds:
        for (auto& t : *ts)
        {
          t *= 1e-9F;
        }
      }
    }

    // converted ok:
    return {ptsObs};
  }

  if (fields.count("intensity"))
  {
    // XYZI
    auto mrptPts       = mrpt::maps::CGenericPointsMap::Create();
    ptsObs->pointcloud = mrptPts;

    if (!mrpt::ros1bridge::fromROS(*pts, *mrptPts))
    {
      MRPT_LOG_ONCE_WARN(
          "Could not convert pointcloud from ROS to "
          "CGenericPointsMap. Trying with XYZ");
    }
    else
    {  // converted ok:
      return {ptsObs};
    }
  }

  {
    // XYZ
    auto mrptPts       = mrpt::maps::CSimplePointsMap::Create();
    ptsObs->pointcloud = mrptPts;

    if (!mrpt::ros1bridge::fromROS(*pts, *mrptPts))
    {
      THROW_EXCEPTION("Could not convert pointcloud from ROS to CSimplePointsMap");
    }
  }

  return {ptsObs};
}

Rosbag1Dataset::Obs Rosbag1Dataset::toLivoxCustomMsg(
    std::string_view label, const rosbag::MessageInstance& rosmsg,
    const std::optional<mrpt::poses::CPose3D>& fixedSensorPose, bool useBagRecordTime)
{
  // instantiate<>() matches by MD5 sum, not by type name, and
  // livox_ros_driver2/CustomMsg shares the exact same field layout and MD5
  // sum as livox_ros_driver/CustomMsg, so this vendored struct deserializes
  // both message types.
  const auto msg = rosmsg.instantiate<livox_ros_driver::CustomMsg>();
  ASSERT_(msg);

  auto ptsObs         = mrpt::obs::CObservationPointCloud::Create();
  ptsObs->sensorLabel = label;
  ptsObs->timestamp   = useBagRecordTime ? mrpt::ros1bridge::fromROS(rosmsg.getTime())
                                         : mrpt::ros1bridge::fromROS(msg->header.stamp);

  bool sensorPoseOK = findOutSensorPose(
      ptsObs->sensorPose, msg->header.frame_id, base_link_frame_id_, fixedSensorPose, label);
  if (!sensorPoseOK)
  {
    return {};  // tf not yet available: drop this observation (warning already logged)
  }

  auto mrptPts       = mrpt::maps::CGenericPointsMap::Create();
  ptsObs->pointcloud = mrptPts;

  mrptPts->registerField_float(mrpt::maps::CPointsMap::POINT_FIELD_INTENSITY);
  mrptPts->registerField_uint16(mrpt::maps::CPointsMap::POINT_FIELD_RING_ID);
  mrptPts->registerField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);

  const size_t numPoints = msg->points.size();
  mrptPts->resize(numPoints);

  for (size_t i = 0; i < numPoints; i++)
  {
    const auto& pt = msg->points[i];

    mrptPts->setPointFast(i, pt.x, pt.y, pt.z);
    mrptPts->setPointField_float(i, mrpt::maps::CPointsMap::POINT_FIELD_INTENSITY, pt.reflectivity);
    mrptPts->setPointField_uint16(i, mrpt::maps::CPointsMap::POINT_FIELD_RING_ID, pt.line);
    // offset_time is in nanoseconds, relative to the scan's header.stamp:
    mrptPts->setPointField_float(
        i, mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP, pt.offset_time * 1e-9F);
  }

  return {ptsObs};
}

Rosbag1Dataset::Obs Rosbag1Dataset::toLidar2D(
    std::string_view label, const rosbag::MessageInstance& rosmsg,
    const std::optional<mrpt::poses::CPose3D>& fixedSensorPose)
{
  const auto scan = rosmsg.instantiate<sensor_msgs::LaserScan>();
  ASSERT_(scan);

  auto scanObs = mrpt::obs::CObservation2DRangeScan::Create();

  // Extract sensor pose from tf frames, if enabled:
  mrpt::poses::CPose3D sensorPose;
  mrpt::ros1bridge::fromROS(*scan, sensorPose, *scanObs);

  scanObs->sensorLabel = label;
  scanObs->timestamp   = mrpt::ros1bridge::fromROS(scan->header.stamp);

  bool sensorPoseOK = findOutSensorPose(
      scanObs->sensorPose, scan->header.frame_id, base_link_frame_id_, fixedSensorPose, label);
  if (!sensorPoseOK)
  {
    return {};  // tf not yet available: drop this observation (warning already logged)
  }

  return {scanObs};
}

Rosbag1Dataset::Obs Rosbag1Dataset::toRotatingScan(
    std::string_view label, const rosbag::MessageInstance& rosmsg,
    const std::optional<mrpt::poses::CPose3D>& fixedSensorPose)
{
  const auto pts = rosmsg.instantiate<sensor_msgs::PointCloud2>();
  ASSERT_(pts);

  // Convert points:
  std::set<std::string> fields = mrpt::ros1bridge::extractFields(*pts);

  // We need X Y Z and ring:
  if (!fields.count("x") || !fields.count("y") || !fields.count("z") || !fields.count("ring"))
  {
    return {};
  }

  // As a structured 2D range image, if we have ring numbers:
  auto                       obsRotScan = mrpt::obs::CObservationRotatingScan::Create();
  const mrpt::poses::CPose3D sensorPose;

  if (!mrpt::ros1bridge::fromROS(*pts, *obsRotScan, sensorPose))
  {
    THROW_EXCEPTION(
        "Could not convert pointcloud from ROS to "
        "CObservationRotatingScan. Trying another format.");
  }

  obsRotScan->sensorLabel = label;
  obsRotScan->timestamp   = mrpt::ros1bridge::fromROS(pts->header.stamp);

  bool sensorPoseOK = findOutSensorPose(
      obsRotScan->sensorPose, pts->header.frame_id, base_link_frame_id_, fixedSensorPose, label);
  if (!sensorPoseOK)
  {
    return {};  // tf not yet available: drop this observation (warning already logged)
  }

  return {obsRotScan};
}

Rosbag1Dataset::Obs Rosbag1Dataset::toIMU(
    std::string_view label, const rosbag::MessageInstance& rosmsg,
    const std::optional<mrpt::poses::CPose3D>& fixedSensorPose)
{
  const auto imu = rosmsg.instantiate<sensor_msgs::Imu>();
  ASSERT_(imu);

  auto imuObs = mrpt::obs::CObservationIMU::Create();

  imuObs->sensorLabel = label;
  imuObs->timestamp   = mrpt::ros1bridge::fromROS(imu->header.stamp);

  // Convert data:
  mrpt::ros1bridge::fromROS(*imu, *imuObs);

  bool sensorPoseOK = findOutSensorPose(
      imuObs->sensorPose, imu->header.frame_id, base_link_frame_id_, fixedSensorPose, label);
  if (!sensorPoseOK)
  {
    return {};  // tf not yet available: drop this observation (warning already logged)
  }

  return {imuObs};
}

Rosbag1Dataset::Obs Rosbag1Dataset::toGPS(
    std::string_view label, const rosbag::MessageInstance& rosmsg,
    const std::optional<mrpt::poses::CPose3D>& fixedSensorPose)
{
  const auto gps = rosmsg.instantiate<sensor_msgs::NavSatFix>();
  ASSERT_(gps);

  auto gpsObs = mrpt::obs::CObservationGPS::Create();

  gpsObs->sensorLabel = label;
  gpsObs->timestamp   = mrpt::ros1bridge::fromROS(gps->header.stamp);

  // Convert data:
  mrpt::ros1bridge::fromROS(*gps, *gpsObs);

  bool sensorPoseOK = findOutSensorPose(
      gpsObs->sensorPose, gps->header.frame_id, base_link_frame_id_, fixedSensorPose, label);
  if (!sensorPoseOK)
  {
    return {};  // tf not yet available: drop this observation (warning already logged)
  }

  return {gpsObs};
}

Rosbag1Dataset::Obs Rosbag1Dataset::toOdometry(
    std::string_view label, const rosbag::MessageInstance& rosmsg)
{
  const auto odo = rosmsg.instantiate<nav_msgs::Odometry>();
  ASSERT_(odo);

  auto mrptObs = mrpt::obs::CObservationOdometry::Create();

  mrptObs->sensorLabel = label;
  mrptObs->timestamp   = mrpt::ros1bridge::fromROS(odo->header.stamp);

  // Convert data:
  const auto pose   = mrpt::ros1bridge::fromROS(odo->pose);
  mrptObs->odometry = {pose.mean.x(), pose.mean.y(), pose.mean.yaw()};

  mrptObs->hasVelocities       = true;
  mrptObs->velocityLocal.vx    = odo->twist.twist.linear.x;
  mrptObs->velocityLocal.vy    = odo->twist.twist.linear.y;
  mrptObs->velocityLocal.omega = odo->twist.twist.angular.z;

  return {mrptObs};
}

namespace
{
/// A source that leaves `pose.covariance` all zeros is not claiming a perfect
/// measurement, it is not filling the field in. Substitute something usable so
/// downstream fusion does not read it as infinite confidence.
void fillInDefaultPoseCovariance(mrpt::poses::CPose3DPDFGaussian& p)
{
  if (p.cov != mrpt::math::CMatrixDouble66::Zero())
  {
    return;
  }
  const double sigmaXYZ = 0.10;  // [m]
  const double sigmaAng = mrpt::DEG2RAD(2.0);  // [rad]
  for (int k = 0; k < 3; k++)
  {
    p.cov(k, k) = mrpt::square(sigmaXYZ);
  }
  for (int k = 3; k < 6; k++)
  {
    p.cov(k, k) = mrpt::square(sigmaAng);
  }
}
}  // namespace

Rosbag1Dataset::Obs Rosbag1Dataset::toRobotPose(
    std::string_view label, const rosbag::MessageInstance& rosmsg,
    const std::optional<mrpt::poses::CPose3D>& fixedSensorPose)
{
  auto mrptObs         = mrpt::obs::CObservationRobotPose::Create();
  mrptObs->sensorLabel = label;
  // Unlike CObservationOdometry, this type can carry a sensor pose, so a
  // source reported for a frame other than base_link remains usable here:
  if (fixedSensorPose.has_value())
  {
    mrptObs->sensorPose = *fixedSensorPose;
  }

  if (const auto m = rosmsg.instantiate<geometry_msgs::PoseStamped>(); m)
  {
    mrptObs->timestamp = mrpt::ros1bridge::fromROS(m->header.stamp);
    mrptObs->pose.mean = mrpt::ros1bridge::fromROS(m->pose);
    // geometry_msgs/PoseStamped carries no covariance at all:
    fillInDefaultPoseCovariance(mrptObs->pose);
  }
  else if (const auto m2 = rosmsg.instantiate<geometry_msgs::PoseWithCovarianceStamped>(); m2)
  {
    mrptObs->timestamp = mrpt::ros1bridge::fromROS(m2->header.stamp);
    mrptObs->pose      = mrpt::ros1bridge::fromROS(m2->pose);
    fillInDefaultPoseCovariance(mrptObs->pose);
  }
  else if (const auto m3 = rosmsg.instantiate<nav_msgs::Odometry>(); m3)
  {
    mrptObs->timestamp = mrpt::ros1bridge::fromROS(m3->header.stamp);
    mrptObs->pose      = mrpt::ros1bridge::fromROS(m3->pose);
    fillInDefaultPoseCovariance(mrptObs->pose);
  }
  else
  {
    THROW_EXCEPTION_FMT(
        "Topic for sensorLabel '%s' was declared as 'CObservationRobotPose' but its messages are "
        "none of geometry_msgs/PoseStamped, geometry_msgs/PoseWithCovarianceStamped or "
        "nav_msgs/Odometry.",
        std::string(label).c_str());
  }

  return {mrptObs};
}

Rosbag1Dataset::Obs Rosbag1Dataset::toImage(
    std::string_view label, const rosbag::MessageInstance& rosmsg,
    const std::optional<mrpt::poses::CPose3D>& fixedSensorPose,
    const std::optional<mrpt::img::TCamera>&   fixedCameraParams)
{
  const auto image = rosmsg.instantiate<sensor_msgs::Image>();
  ASSERT_(image);

  auto imgObs = mrpt::obs::CObservationImage::Create();

  imgObs->sensorLabel = label;
  imgObs->timestamp   = mrpt::ros1bridge::fromROS(image->header.stamp);

  // Manual conversion sensor_msgs/Image -> mrpt::img::CImage, so we do not
  // depend on cv_bridge (which would require its ROS2 message types):
  imgObs->image = imageFromROS(*image);

  if (fixedCameraParams)
  {
    imgObs->cameraParams = *fixedCameraParams;
  }

  bool sensorPoseOK = findOutSensorPose(
      imgObs->cameraPose, image->header.frame_id, base_link_frame_id_, fixedSensorPose, label);
  if (!sensorPoseOK)
  {
    return {};  // tf not yet available: drop this observation (warning already logged)
  }

  return {imgObs};
}

Rosbag1Dataset::Obs Rosbag1Dataset::toCompressedImage(
    std::string_view label, const rosbag::MessageInstance& rosmsg,
    const std::optional<mrpt::poses::CPose3D>& fixedSensorPose,
    const std::optional<mrpt::img::TCamera>&   fixedCameraParams)
{
  const auto image = rosmsg.instantiate<sensor_msgs::CompressedImage>();
  ASSERT_(image);

  auto imgObs         = mrpt::obs::CObservationImage::Create();
  imgObs->sensorLabel = label;
  imgObs->timestamp   = mrpt::ros1bridge::fromROS(image->header.stamp);

  // Decoded as 8-bit gray or RGB, the same layouts produced for raw images:
  auto&      img    = imgObs->image;
  const auto decode = [&](mrpt::img::TImageChannels channels)
  {
    return img.loadFromEncodedBuffer(
        image->data.data(), image->data.size(), channels, mrpt::img::PixelDepth::D8U);
  };
  bool ok = decode(mrpt::img::CH_AS_IS);
  if (ok && img.channels() == mrpt::img::CH_RGBA)
  {
    ok = decode(mrpt::img::CH_RGB);  // drop the alpha channel
  }
  if (!ok)
  {
    THROW_EXCEPTION_FMT(
        "Cannot decode CompressedImage on topic '%s' (format='%s')", std::string(label).c_str(),
        image->format.c_str());
  }

  if (fixedCameraParams)
  {
    imgObs->cameraParams = *fixedCameraParams;
  }

  bool sensorPoseOK = findOutSensorPose(
      imgObs->cameraPose, image->header.frame_id, base_link_frame_id_, fixedSensorPose, label);
  if (!sensorPoseOK)
  {
    return {};
  }

  return {imgObs};
}

template <bool isStatic>
Rosbag1Dataset::Obs Rosbag1Dataset::toTf(const rosbag::MessageInstance& rosmsg)
{
  const auto tfs = rosmsg.instantiate<tf2_msgs::TFMessage>();
  if (!tfs)
  {
    return {};
  }

  for (const auto& tf : tfs->transforms)
  {
    try
    {
      tfBuffer_->setTransform(toRos2Transform(tf), "bagfile", isStatic);
    }
    catch (const tf2::TransformException& ex)
    {
      MRPT_LOG_ERROR_STREAM(ex.what());
    }
  }
  return {};
}

Rosbag1Dataset::SF::Ptr Rosbag1Dataset::to_mrpt(const rosbag::MessageInstance& rosmsg)
{
  auto rets = Rosbag1Dataset::SF::Create();

  const auto topic = rosmsg.getTopic();

  if (auto search = lookup_.find(topic); search != lookup_.end())
  {
    for (const auto& handler : search->second)
    {
      auto obs = handler.callback(rosmsg);

      // Apply this handler's constant clock correction, if any. Done here, in
      // the one place every converter's output passes through, rather than in
      // each converter. Downstream, the read-ahead entry timestamp is taken
      // from the observation, so playback pacing follows the corrected time.
      const auto shift = std::chrono::duration_cast<mrpt::Clock::duration>(
          std::chrono::duration<double>(handler.timeOffset));

      for (const auto& o : obs)
      {  // insert observation:
        if (handler.timeOffset != 0.0)
        {
          o->timestamp += shift;
        }
#if defined(MOLA_KERNEL_RDS_HAS_LIDAR_BEAM_CORRECTION)
        // Here, so every way of reading the dataset gets corrected clouds:
        applyLidarBeamCorrection(o, topic);
#endif
        rets->insert(o);
      }
    }
  }
  else
  {
    if (unhandledTopics_.count(topic) == 0)
    {
      unhandledTopics_.insert(topic);
      MRPT_LOG_WARN_STREAM("Warning: unhandled topic '" << topic << "'");
    }
  }
  return rets;
}  // end to_mrpt()

Rosbag1Dataset::Obs Rosbag1Dataset::catchExceptions(const std::function<Obs()>& f)
{
  try
  {
    return f();
  }
  catch (const std::exception& e)
  {
    MRPT_LOG_ERROR_STREAM(
        "Exception while processing topic message (ignore if the error "
        "stops later on, e.g. missing /tf):\n"
        << e.what());
    return {};
  }
}

#if MOLA_ROS2BRIDGE_HAS_RGBD
namespace
{
// ROS 1 messages into their ROS 2 counterparts (same fields), for the RGB-D
// assembler of mrpt_libros_bridge:
std_msgs::msg::Header toRos2(const std_msgs::Header& h)
{
  std_msgs::msg::Header o;
  o.stamp.sec     = static_cast<int32_t>(h.stamp.sec);
  o.stamp.nanosec = h.stamp.nsec;
  // tf2 stores frames without the leading '/' of ROS 1, and rejects it in lookups:
  o.frame_id = stripLeadingSlash(h.frame_id);
  return o;
}

sensor_msgs::msg::Image toRos2(const sensor_msgs::Image& i)
{
  sensor_msgs::msg::Image o;
  o.header       = toRos2(i.header);
  o.height       = i.height;
  o.width        = i.width;
  o.encoding     = i.encoding;
  o.is_bigendian = i.is_bigendian;
  o.step         = i.step;
  o.data         = i.data;
  return o;
}

sensor_msgs::msg::CompressedImage toRos2(const sensor_msgs::CompressedImage& i)
{
  sensor_msgs::msg::CompressedImage o;
  o.header = toRos2(i.header);
  o.format = i.format;
  o.data   = i.data;
  return o;
}

sensor_msgs::msg::CameraInfo toRos2(const sensor_msgs::CameraInfo& i)
{
  sensor_msgs::msg::CameraInfo o;
  o.header           = toRos2(i.header);
  o.height           = i.height;
  o.width            = i.width;
  o.distortion_model = i.distortion_model;
  o.d                = i.D;
  std::copy(i.K.begin(), i.K.end(), o.k.begin());
  std::copy(i.R.begin(), i.R.end(), o.r.begin());
  std::copy(i.P.begin(), i.P.end(), o.p.begin());
  o.binning_x      = i.binning_x;
  o.binning_y      = i.binning_y;
  o.roi.x_offset   = i.roi.x_offset;
  o.roi.y_offset   = i.roi.y_offset;
  o.roi.height     = i.roi.height;
  o.roi.width      = i.roi.width;
  o.roi.do_rectify = i.roi.do_rectify;
  return o;
}
}  // namespace
#endif

void Rosbag1Dataset::installRgbdCallbacks(
    [[maybe_unused]] const mrpt::containers::yaml&              sensor,
    [[maybe_unused]] const std::string&                         sensorLabel,
    [[maybe_unused]] const std::optional<mrpt::poses::CPose3D>& fixedSensorPose,
    [[maybe_unused]] double                                     timeOffset,
    [[maybe_unused]] const std::map<std::string, std::string>&  topic2type)
{
#if MOLA_ROS2BRIDGE_HAS_RGBD
  using mrpt::ros2bridge::RgbdAssembler;

  auto [topics, p]  = mrpt::ros2bridge::rgbdSensorFromYaml(sensor, sensorLabel);
  p.fixedSensorPose = fixedSensorPose;

  constexpr const char* kImage      = "sensor_msgs/Image";
  constexpr const char* kCompressed = "sensor_msgs/CompressedImage";
  constexpr const char* kInfo       = "sensor_msgs/CameraInfo";
  std::vector<std::pair<std::string, std::vector<std::string>>> expected = {
      {topics.depth, {kImage, kCompressed}}, {topics.depthCameraInfo, {kInfo}}};
  if (p.withIntensity)
  {
    expected.push_back({topics.intensity, {kImage, kCompressed}});
    expected.push_back({topics.intensityCameraInfo, {kInfo}});
  }
  for (const auto& [t, types] : expected)
  {
    ASSERTMSG_(
        topic2type.count(t) != 0,
        "RGB-D sensor '" + sensorLabel + "': topic '" + t + "' not found in the bag(s).");
    ASSERTMSG_(
        std::find(types.begin(), types.end(), topic2type.at(t)) != types.end(),
        "RGB-D sensor '" + sensorLabel + "': topic '" + t + "' has the unexpected type '" +
            topic2type.at(t) + "'.");
  }

  auto a = std::make_shared<RgbdAssembler>(p, tfBuffer_, stripLeadingSlash(base_link_frame_id_));

  // Feeds one message, and reports the frames dropped so far, if that changes:
  const auto feed = [this, a, sensorLabel](const std::function<RgbdAssembler::Obs()>& f) -> Obs
  {
    const size_t noInfo   = a->droppedWithoutCameraInfo();
    const size_t noTf     = a->droppedWithoutTf();
    const size_t unpaired = a->droppedUnpaired();
    const auto   v        = f();
    if (a->droppedWithoutCameraInfo() != noInfo)
    {
      MRPT_LOG_THROTTLE_INFO_FMT(
          5.0, "RGB-D sensor '%s': %zu frame(s) skipped while waiting for camera_info.",
          sensorLabel.c_str(), a->droppedWithoutCameraInfo());
    }
    if (a->droppedWithoutTf() != noTf)
    {
      MRPT_LOG_THROTTLE_WARN_FMT(
          5.0, "RGB-D sensor '%s': %zu frame(s) skipped without /tf: %s", sensorLabel.c_str(),
          a->droppedWithoutTf(), a->lastTfError().c_str());
    }
    if (a->droppedUnpaired() != unpaired)
    {
      MRPT_LOG_THROTTLE_WARN_FMT(
          5.0,
          "RGB-D sensor '%s': %zu image(s) dropped without a depth/intensity counterpart "
          "within max_time_offset (the last one's closest was %.1f ms away).",
          sensorLabel.c_str(), a->droppedUnpaired(), 1e3 * a->lastEvictedClosestDt());
    }
    return {v.begin(), v.end()};
  };

  const auto installImage = [&](const std::string& topic, bool isDepth)
  {
    const bool compressed = topic2type.at(topic) == kCompressed;
    auto       callback   = [this, a, feed, isDepth, compressed](const rosbag::MessageInstance& m)
    {
      return catchExceptions(
          [&]() -> Obs
          {
            return feed(
                [&]() -> RgbdAssembler::Obs
                {
                  if (compressed)
                  {
                    const auto img = m.instantiate<sensor_msgs::CompressedImage>();
                    ASSERT_(img);
                    return isDepth ? a->onDepthImage(toRos2(*img))
                                   : a->onIntensityImage(toRos2(*img));
                  }
                  const auto img = m.instantiate<sensor_msgs::Image>();
                  ASSERT_(img);
                  return isDepth ? a->onDepthImage(toRos2(*img))
                                 : a->onIntensityImage(toRos2(*img));
                });
          });
    };
    // The time offset of the depth topic is applied by the caller, like for
    // any other sensor; frames completed by an intensity image need it too:
    lookup_[topic].emplace_back(callback, isDepth ? 0.0 : timeOffset);
  };
  const auto installInfo = [&](const std::string& topic, bool isDepth)
  {
    auto callback = [this, a, isDepth](const rosbag::MessageInstance& m)
    {
      return catchExceptions(
          [&]() -> Obs
          {
            const auto info = m.instantiate<sensor_msgs::CameraInfo>();
            ASSERT_(info);
            if (isDepth)
            {
              a->onDepthCameraInfo(toRos2(*info));
            }
            else
            {
              a->onIntensityCameraInfo(toRos2(*info));
            }
            return {};
          });
    };
    lookup_[topic].emplace_back(callback).alsoWhenSkipping = true;
  };

  installImage(topics.depth, true);
  installInfo(topics.depthCameraInfo, true);
  if (p.withIntensity)
  {
    installImage(topics.intensity, false);
    installInfo(topics.intensityCameraInfo, false);
  }

  MRPT_LOG_INFO_STREAM(
      "- RGB-D sensor '" << sensorLabel << "': depth='" << topics.depth << "' ("
                         << topics.depthCameraInfo << ")"
                         << (p.withIntensity ? ", intensity='" + topics.intensity + "' (" +
                                                   topics.intensityCameraInfo + ")"
                                             : std::string(", no intensity")));
#else
  THROW_EXCEPTION_FMT(
      "Sensor '%s': CObservation3DRangeScan (RGB-D cameras) needs mrpt_libros_bridge >= 4.3.0, "
      "but this module was built against an older version or without it.",
      sensorLabel.c_str());
#endif
}

void Rosbag1Dataset::autoUnloadOldEntries() const
{
  const size_t MAX_UNLOAD_LEN = keptEntries(read_ahead_length_);

  // unload() very old observations.
  while (unload_queue_.size() > MAX_UNLOAD_LEN)
  {
    const auto idx = unload_queue_.front();
    unload_queue_.erase(unload_queue_.begin());

    // Free memory in read-ahead buffer:
    read_ahead_.at(idx).reset();
  }
}
