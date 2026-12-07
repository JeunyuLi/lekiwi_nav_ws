#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <unordered_map>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <cv_bridge/cv_bridge.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace {

int64_t stamp_ns(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec);
}

Eigen::Matrix4f pose_matrix(const geometry_msgs::msg::Pose& pose) {
  Eigen::Quaternionf rotation(
    static_cast<float>(pose.orientation.w), static_cast<float>(pose.orientation.x),
    static_cast<float>(pose.orientation.y), static_cast<float>(pose.orientation.z));
  rotation.normalize();
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  transform.block<3, 3>(0, 0) = rotation.toRotationMatrix();
  transform(0, 3) = static_cast<float>(pose.position.x);
  transform(1, 3) = static_cast<float>(pose.position.y);
  transform(2, 3) = static_cast<float>(pose.position.z);
  return transform;
}

Eigen::Matrix4f transform_matrix(const geometry_msgs::msg::Transform& transform) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation.x;
  pose.position.y = transform.translation.y;
  pose.position.z = transform.translation.z;
  pose.orientation = transform.rotation;
  return pose_matrix(pose);
}

float rotation_angle(const Eigen::Matrix4f& from, const Eigen::Matrix4f& to) {
  const Eigen::Quaternionf q_from(from.block<3, 3>(0, 0));
  const Eigen::Quaternionf q_to(to.block<3, 3>(0, 0));
  return q_from.angularDistance(q_to);
}

}  // namespace

class DenseMappingNode : public rclcpp::Node {
public:
  DenseMappingNode() : rclcpp::Node("dense_mapping") {
    declare_parameter<std::string>("keyframe_topic", "/visual_keyframe");
    declare_parameter<std::string>("path_topic", "/visual_slam_path");
    declare_parameter<std::string>("depth_topic", "/camera/laser_on/depth");
    declare_parameter<std::string>("color_topic", "/camera/laser_on/color");
    declare_parameter<std::string>("depth_info_topic", "/camera/depth/camera_info");
    declare_parameter<std::string>("cloud_topic", "/dense_mapping/cloud");
    declare_parameter<std::string>("map_frame", "map");
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("camera_frame", "camera_color_optical_frame");
    declare_parameter<int>("pixel_stride", 6);
    declare_parameter<double>("max_range_m", 5.0);
    declare_parameter<double>("min_range_m", 0.05);
    declare_parameter<double>("sync_slop_sec", 0.05);
    declare_parameter<double>("pose_translation_threshold_m", 0.01);
    declare_parameter<double>("pose_rotation_threshold_rad", 0.01);

    keyframe_topic_ = get_parameter("keyframe_topic").as_string();
    path_topic_ = get_parameter("path_topic").as_string();
    depth_topic_ = get_parameter("depth_topic").as_string();
    color_topic_ = get_parameter("color_topic").as_string();
    depth_info_topic_ = get_parameter("depth_info_topic").as_string();
    cloud_topic_ = get_parameter("cloud_topic").as_string();
    map_frame_ = get_parameter("map_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    camera_frame_ = get_parameter("camera_frame").as_string();
    pixel_stride_ = std::max(1, static_cast<int>(get_parameter("pixel_stride").as_int()));
    max_range_m_ = get_parameter("max_range_m").as_double();
    min_range_m_ = get_parameter("min_range_m").as_double();
    sync_slop_sec_ = get_parameter("sync_slop_sec").as_double();
    translation_threshold_m_ = get_parameter("pose_translation_threshold_m").as_double();
    rotation_threshold_rad_ = get_parameter("pose_rotation_threshold_rad").as_double();
    slop_ns_ = static_cast<int64_t>(std::llround(std::max(0.0, sync_slop_sec_) * 1e9));
    image_keep_ns_ = std::max<int64_t>(1000000000LL, slop_ns_ * 4);

    const auto reliable = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    keyframe_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      keyframe_topic_, rclcpp::QoS(rclcpp::KeepLast(100)).reliable(),
      std::bind(&DenseMappingNode::on_keyframe, this, std::placeholders::_1));
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      path_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
      std::bind(&DenseMappingNode::on_path, this, std::placeholders::_1));
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      depth_info_topic_, reliable, std::bind(&DenseMappingNode::on_camera_info, this, std::placeholders::_1));

    rmw_qos_profile_t image_qos = rmw_qos_profile_default;
    image_qos.depth = 10;
    depth_sub_.subscribe(this, depth_topic_, image_qos);
    color_sub_.subscribe(this, color_topic_, image_qos);
    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(30), depth_sub_, color_sub_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(std::max(0.0, sync_slop_sec_)));
    sync_->registerCallback(std::bind(&DenseMappingNode::on_images, this, std::placeholders::_1, std::placeholders::_2));

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    RCLCPP_INFO(
      get_logger(),
      "Dense mapping: stride=%d range=[%.3f, %.3f] m slop=%.3f s translation=%.3f m rotation=%.4f rad",
      pixel_stride_, min_range_m_, max_range_m_, sync_slop_sec_, translation_threshold_m_, rotation_threshold_rad_);
  }

private:
  struct Frame {
    int64_t stamp_ns{0};
    sensor_msgs::msg::Image::ConstSharedPtr depth;
    sensor_msgs::msg::Image::ConstSharedPtr color;
  };

  struct Keyframe {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud;
    Eigen::Matrix4f map_from_camera{Eigen::Matrix4f::Identity()};
    bool posed{false};
  };

  using SyncPolicy = message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image>;

  void on_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& msg) {
    if (msg->k[0] == 0.0 || msg->k[4] == 0.0) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    fx_ = msg->k[0];
    fy_ = msg->k[4];
    cx_ = msg->k[2];
    cy_ = msg->k[5];
    camera_k_ = cv::Matx33d(fx_, 0.0, cx_, 0.0, fy_, cy_, 0.0, 0.0, 1.0);
    dist_ = cv::Mat(static_cast<int>(msg->d.size()), 1, CV_64F);
    for (size_t i = 0; i < msg->d.size(); ++i) {
      dist_.at<double>(static_cast<int>(i)) = msg->d[i];
    }
    if (!have_info_) {
      have_info_ = true;
      RCLCPP_INFO(get_logger(), "Depth camera info fx=%.3f fy=%.3f cx=%.3f cy=%.3f", fx_, fy_, cx_, cy_);
    }
    try_update_locked();
  }

  void on_keyframe(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg) {
    const int64_t stamp = stamp_ns(msg->header.stamp);
    std::lock_guard<std::mutex> lock(mutex_);
    if (pending_.count(stamp) != 0 || keyframes_.count(stamp) != 0) {
      return;
    }
    pending_.insert(stamp);
    try_update_locked();
  }

  void on_path(const nav_msgs::msg::Path::ConstSharedPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    path_poses_.clear();
    path_poses_.reserve(msg->poses.size());
    for (const auto& sample : msg->poses) {
      path_poses_[stamp_ns(sample.header.stamp)] = pose_matrix(sample.pose);
    }
    try_update_locked();
  }

  void on_images(
    const sensor_msgs::msg::Image::ConstSharedPtr& depth, const sensor_msgs::msg::Image::ConstSharedPtr& color) {
    std::lock_guard<std::mutex> lock(mutex_);
    frames_.push_back(Frame{stamp_ns(depth->header.stamp), depth, color});
    trim_frames_locked();
    try_update_locked();
  }

  void trim_frames_locked() {
    if (frames_.empty()) {
      return;
    }
    int64_t oldest_keep = frames_.back().stamp_ns - image_keep_ns_;
    if (!pending_.empty()) {
      oldest_keep = std::min(oldest_keep, *pending_.begin() - slop_ns_);
    }
    while (!frames_.empty() && frames_.front().stamp_ns < oldest_keep) {
      frames_.pop_front();
    }
  }

  bool ensure_extrinsic_locked() {
    if (have_extrinsic_) {
      return true;
    }
    try {
      const auto transform = tf_buffer_->lookupTransform(base_frame_, camera_frame_, tf2::TimePointZero);
      base_from_camera_ = transform_matrix(transform.transform);
      have_extrinsic_ = true;
      RCLCPP_INFO(get_logger(), "Using static TF %s -> %s", base_frame_.c_str(), camera_frame_.c_str());
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for TF %s -> %s: %s", base_frame_.c_str(),
        camera_frame_.c_str(), ex.what());
    }
    return have_extrinsic_;
  }

  const Frame* nearest_frame_locked(int64_t stamp, bool& saw_later) const {
    const Frame* best = nullptr;
    int64_t best_delta = std::numeric_limits<int64_t>::max();
    saw_later = false;
    for (const auto& frame : frames_) {
      if (frame.stamp_ns > stamp + slop_ns_) {
        saw_later = true;
      }
      const int64_t delta = std::llabs(frame.stamp_ns - stamp);
      if (delta < best_delta) {
        best_delta = delta;
        best = &frame;
      }
    }
    if (best != nullptr && best_delta <= slop_ns_) {
      return best;
    }
    return nullptr;
  }

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr backproject(const Frame& frame) const {
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
    cv_bridge::CvImageConstPtr depth_cv;
    cv_bridge::CvImageConstPtr color_cv;
    double depth_scale = 1.0;
    try {
      if (frame.depth->encoding == "16UC1") {
        depth_cv = cv_bridge::toCvShare(frame.depth, "16UC1");
        depth_scale = 0.001;
      } else if (frame.depth->encoding == "32FC1") {
        depth_cv = cv_bridge::toCvShare(frame.depth, "32FC1");
      } else {
        RCLCPP_WARN(get_logger(), "Unsupported depth encoding %s", frame.depth->encoding.c_str());
        return nullptr;
      }
      if (frame.color->encoding == "mono8") {
        color_cv = cv_bridge::toCvShare(frame.color, "mono8");
      } else {
        color_cv = cv_bridge::toCvShare(frame.color, "bgr8");
      }
    } catch (const cv_bridge::Exception& ex) {
      RCLCPP_WARN(get_logger(), "Image conversion failed: %s", ex.what());
      return nullptr;
    }

    const cv::Mat& depth = depth_cv->image;
    const cv::Mat& color = color_cv->image;
    const bool mono = color.channels() == 1;
    std::vector<cv::Point2f> pixels;
    std::vector<float> depths;
    std::vector<cv::Vec3b> colors;
    pixels.reserve(static_cast<size_t>(depth.rows / pixel_stride_) * static_cast<size_t>(depth.cols / pixel_stride_));
    for (int row = 0; row < depth.rows; row += pixel_stride_) {
      for (int col = 0; col < depth.cols; col += pixel_stride_) {
        const float z = depth_meters(depth, row, col, depth_scale);
        if (!std::isfinite(z) || z < min_range_m_ || z > max_range_m_) {
          continue;
        }
        pixels.emplace_back(static_cast<float>(col), static_cast<float>(row));
        depths.push_back(z);
        colors.push_back(sample_color(color, mono, row, col, depth.rows, depth.cols));
      }
    }
    if (pixels.empty()) {
      cloud->width = 0;
      cloud->height = 1;
      cloud->is_dense = false;
      return cloud;
    }

    std::vector<cv::Point2f> undistorted = pixels;
    if (has_distortion()) {
      cv::undistortPoints(pixels, undistorted, camera_k_, dist_, cv::noArray(), camera_k_);
    }
    cloud->reserve(undistorted.size());
    for (size_t i = 0; i < undistorted.size(); ++i) {
      const float z = depths[i];
      pcl::PointXYZRGB point;
      point.x = static_cast<float>((undistorted[i].x - cx_) * z / fx_);
      point.y = static_cast<float>((undistorted[i].y - cy_) * z / fy_);
      point.z = z;
      point.r = colors[i][2];
      point.g = colors[i][1];
      point.b = colors[i][0];
      cloud->push_back(point);
    }
    cloud->width = static_cast<uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = false;
    return cloud;
  }

  float depth_meters(const cv::Mat& depth, int row, int col, double scale) const {
    if (depth.type() == CV_16UC1) {
      return static_cast<float>(depth.at<uint16_t>(row, col)) * static_cast<float>(scale);
    }
    return depth.at<float>(row, col) * static_cast<float>(scale);
  }

  cv::Vec3b sample_color(const cv::Mat& color, bool mono, int row, int col, int depth_rows, int depth_cols) const {
    const int color_row = color.rows == depth_rows ? row : row * color.rows / std::max(1, depth_rows);
    const int color_col = color.cols == depth_cols ? col : col * color.cols / std::max(1, depth_cols);
    const int v = std::clamp(color_row, 0, color.rows - 1);
    const int u = std::clamp(color_col, 0, color.cols - 1);
    if (mono) {
      const uint8_t gray = color.at<uint8_t>(v, u);
      return cv::Vec3b(gray, gray, gray);
    }
    return color.at<cv::Vec3b>(v, u);
  }

  bool has_distortion() const {
    if (dist_.empty()) {
      return false;
    }
    for (int i = 0; i < dist_.rows; ++i) {
      if (std::abs(dist_.at<double>(i)) > 1e-8) {
        return true;
      }
    }
    return false;
  }

  bool pose_moved(const Eigen::Matrix4f& from, const Eigen::Matrix4f& to) const {
    const Eigen::Vector3f delta = to.block<3, 1>(0, 3) - from.block<3, 1>(0, 3);
    return delta.norm() > translation_threshold_m_ || rotation_angle(from, to) > rotation_threshold_rad_;
  }

  void try_update_locked() {
    std::vector<int64_t> resolved;
    std::vector<int64_t> dropped;
    for (const int64_t stamp : pending_) {
      if (!have_info_) {
        break;
      }
      bool saw_later = false;
      const Frame* frame = nearest_frame_locked(stamp, saw_later);
      if (frame == nullptr) {
        if (saw_later) {
          dropped.push_back(stamp);
          RCLCPP_WARN(
            get_logger(), "No laser-on pair within %.3f s of keyframe t=%.3f", sync_slop_sec_,
            static_cast<double>(stamp) * 1e-9);
        }
        continue;
      }
      auto cloud = backproject(*frame);
      if (!cloud) {
        dropped.push_back(stamp);
        continue;
      }
      Keyframe keyframe;
      keyframe.cloud = cloud;
      keyframes_[stamp] = std::move(keyframe);
      resolved.push_back(stamp);
      RCLCPP_INFO(
        get_logger(), "Keyframe cloud t=%.3f points=%zu", static_cast<double>(stamp) * 1e-9, cloud->size());
    }
    for (const int64_t stamp : resolved) {
      pending_.erase(stamp);
    }
    for (const int64_t stamp : dropped) {
      pending_.erase(stamp);
    }

    if (!ensure_extrinsic_locked()) {
      return;
    }
    bool changed = false;
    for (auto& [stamp, keyframe] : keyframes_) {
      const auto pose = path_poses_.find(stamp);
      if (pose == path_poses_.end()) {
        continue;
      }
      const Eigen::Matrix4f map_from_camera = pose->second * base_from_camera_;
      if (!keyframe.posed) {
        keyframe.map_from_camera = map_from_camera;
        keyframe.posed = true;
        changed = changed || !keyframe.cloud->empty();
      } else if (pose_moved(keyframe.map_from_camera, map_from_camera)) {
        keyframe.map_from_camera = map_from_camera;
        changed = true;
      }
    }
    if (changed) {
      publish_locked();
    }
  }

  void publish_locked() {
    auto global = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
    size_t used = 0;
    for (const auto& [stamp, keyframe] : keyframes_) {
      (void)stamp;
      if (!keyframe.posed || keyframe.cloud->empty()) {
        continue;
      }
      pcl::PointCloud<pcl::PointXYZRGB> transformed;
      pcl::transformPointCloud(*keyframe.cloud, transformed, keyframe.map_from_camera);
      *global += transformed;
      ++used;
    }
    if (global->empty()) {
      return;
    }
    global->width = static_cast<uint32_t>(global->size());
    global->height = 1;
    global->is_dense = false;
    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(*global, message);
    message.header.stamp = now();
    message.header.frame_id = map_frame_;
    cloud_pub_->publish(message);
    RCLCPP_INFO(get_logger(), "Published %s with %zu points from %zu keyframes", cloud_topic_.c_str(), global->size(),
      used);
  }

  std::string keyframe_topic_;
  std::string path_topic_;
  std::string depth_topic_;
  std::string color_topic_;
  std::string depth_info_topic_;
  std::string cloud_topic_;
  std::string map_frame_;
  std::string base_frame_;
  std::string camera_frame_;
  int pixel_stride_{6};
  double max_range_m_{5.0};
  double min_range_m_{0.05};
  double sync_slop_sec_{0.05};
  double translation_threshold_m_{0.01};
  double rotation_threshold_rad_{0.01};
  int64_t slop_ns_{50000000};
  int64_t image_keep_ns_{1000000000};
  double fx_{0.0};
  double fy_{0.0};
  double cx_{0.0};
  double cy_{0.0};
  cv::Matx33d camera_k_{cv::Matx33d::eye()};
  cv::Mat dist_;
  bool have_info_{false};
  bool have_extrinsic_{false};
  Eigen::Matrix4f base_from_camera_{Eigen::Matrix4f::Identity()};

  std::mutex mutex_;
  std::deque<Frame> frames_;
  std::set<int64_t> pending_;
  std::map<int64_t, Keyframe> keyframes_;
  std::unordered_map<int64_t, Eigen::Matrix4f> path_poses_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr keyframe_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Image> depth_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Image> color_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DenseMappingNode>());
  rclcpp::shutdown();
  return 0;
}
