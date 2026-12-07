#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "cuvslam2.h"
#include "cuvslam2_internal.h"
#include "cv_bridge/cv_bridge.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "message_filters/subscriber.hpp"
#include "message_filters/sync_policies/approximate_time.hpp"
#include "message_filters/synchronizer.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace {

constexpr int64_t kImuPairNs = 50000000;

struct Mat4 {
  double m[16]{};
};

struct Quat {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

struct ImuSample {
  int64_t timestamp_ns{0};
  double ax{0.0};
  double ay{0.0};
  double az{0.0};
  double gx{0.0};
  double gy{0.0};
  double gz{0.0};
};

Mat4 identity() {
  Mat4 out;
  out.m[0] = out.m[5] = out.m[10] = out.m[15] = 1.0;
  return out;
}

Mat4 multiply(const Mat4& a, const Mat4& b) {
  Mat4 out;
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      double sum = 0.0;
      for (int k = 0; k < 4; ++k) {
        sum += a.m[row * 4 + k] * b.m[k * 4 + col];
      }
      out.m[row * 4 + col] = sum;
    }
  }
  return out;
}

Mat4 inverse_rigid(const Mat4& t) {
  Mat4 out = identity();
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      out.m[row * 4 + col] = t.m[col * 4 + row];
    }
  }
  const double x = t.m[3];
  const double y = t.m[7];
  const double z = t.m[11];
  out.m[3] = -(out.m[0] * x + out.m[1] * y + out.m[2] * z);
  out.m[7] = -(out.m[4] * x + out.m[5] * y + out.m[6] * z);
  out.m[11] = -(out.m[8] * x + out.m[9] * y + out.m[10] * z);
  return out;
}

Mat4 quat_to_matrix(const Quat& q, double x, double y, double z) {
  const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  const double qx = q.x / n;
  const double qy = q.y / n;
  const double qz = q.z / n;
  const double qw = q.w / n;
  Mat4 out = identity();
  out.m[0] = 1.0 - 2.0 * (qy * qy + qz * qz);
  out.m[1] = 2.0 * (qx * qy - qz * qw);
  out.m[2] = 2.0 * (qx * qz + qy * qw);
  out.m[3] = x;
  out.m[4] = 2.0 * (qx * qy + qz * qw);
  out.m[5] = 1.0 - 2.0 * (qx * qx + qz * qz);
  out.m[6] = 2.0 * (qy * qz - qx * qw);
  out.m[7] = y;
  out.m[8] = 2.0 * (qx * qz - qy * qw);
  out.m[9] = 2.0 * (qy * qz + qx * qw);
  out.m[10] = 1.0 - 2.0 * (qx * qx + qy * qy);
  out.m[11] = z;
  return out;
}

std::optional<Mat4> valid_imu_matrix(const std::vector<double>& values) {
  if (values.size() != 16) {
    return std::nullopt;
  }
  Mat4 transform;
  for (int index = 0; index < 16; ++index) {
    transform.m[index] = values[static_cast<size_t>(index)];
  }
  if (std::abs(transform.m[12]) > 1e-3 || std::abs(transform.m[13]) > 1e-3 ||
      std::abs(transform.m[14]) > 1e-3 || std::abs(transform.m[15] - 1.0) > 1e-3) {
    return std::nullopt;
  }
  for (int col = 0; col < 3; ++col) {
    const double x = transform.m[col];
    const double y = transform.m[4 + col];
    const double z = transform.m[8 + col];
    const double norm = std::sqrt(x * x + y * y + z * z);
    if (norm < 0.99 || norm > 1.01) {
      return std::nullopt;
    }
  }
  const double det =
      transform.m[0] * (transform.m[5] * transform.m[10] - transform.m[6] * transform.m[9]) -
      transform.m[1] * (transform.m[4] * transform.m[10] - transform.m[6] * transform.m[8]) +
      transform.m[2] * (transform.m[4] * transform.m[9] - transform.m[5] * transform.m[8]);
  if (!(det > 0.0)) {
    return std::nullopt;
  }
  return transform;
}

Quat matrix_to_quat(const Mat4& t) {
  const double trace = t.m[0] + t.m[5] + t.m[10];
  Quat q;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q.w = 0.25 * s;
    q.x = (t.m[9] - t.m[6]) / s;
    q.y = (t.m[2] - t.m[8]) / s;
    q.z = (t.m[4] - t.m[1]) / s;
  } else if (t.m[0] > t.m[5] && t.m[0] > t.m[10]) {
    const double s = std::sqrt(1.0 + t.m[0] - t.m[5] - t.m[10]) * 2.0;
    q.w = (t.m[9] - t.m[6]) / s;
    q.x = 0.25 * s;
    q.y = (t.m[1] + t.m[4]) / s;
    q.z = (t.m[2] + t.m[8]) / s;
  } else if (t.m[5] > t.m[10]) {
    const double s = std::sqrt(1.0 + t.m[5] - t.m[0] - t.m[10]) * 2.0;
    q.w = (t.m[2] - t.m[8]) / s;
    q.x = (t.m[1] + t.m[4]) / s;
    q.y = 0.25 * s;
    q.z = (t.m[6] + t.m[9]) / s;
  } else {
    const double s = std::sqrt(1.0 + t.m[10] - t.m[0] - t.m[5]) * 2.0;
    q.w = (t.m[4] - t.m[1]) / s;
    q.x = (t.m[2] + t.m[8]) / s;
    q.y = (t.m[6] + t.m[9]) / s;
    q.z = 0.25 * s;
  }
  return q;
}

Mat4 pose_to_matrix(const cuvslam::Pose& pose) {
  return quat_to_matrix(
    {pose.rotation[0], pose.rotation[1], pose.rotation[2], pose.rotation[3]},
    pose.translation[0], pose.translation[1], pose.translation[2]);
}

Mat4 tf_to_matrix(const geometry_msgs::msg::Transform& tf) {
  return quat_to_matrix(
    {tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w},
    tf.translation.x, tf.translation.y, tf.translation.z);
}

Mat4 planar_pose(double x, double y, double yaw) {
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  Mat4 out = identity();
  out.m[0] = c;
  out.m[1] = -s;
  out.m[3] = x;
  out.m[4] = s;
  out.m[5] = c;
  out.m[7] = y;
  return out;
}

int64_t stamp_ns(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec);
}

std::string expand_user(std::string path) {
  if (!path.empty() && path.front() == '~') {
    const char* home = std::getenv("HOME");
    if (home != nullptr) {
      path = std::string(home) + path.substr(1);
    }
  }
  return path;
}

bool load_matrix(const std::string& path, Mat4& out) {
  std::ifstream in(path);
  if (!in) {
    return false;
  }
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  const auto marker = text.find("initial_pose");
  if (marker == std::string::npos) {
    return false;
  }
  std::vector<double> values;
  std::string token;
  const auto push_token = [&]() {
    if (token.find_first_of("0123456789") == std::string::npos) {
      token.clear();
      return;
    }
    try {
      values.push_back(std::stod(token));
    } catch (const std::exception&) {
    }
    token.clear();
  };
  for (size_t i = marker; i < text.size() && values.size() < 16; ++i) {
    const char c = text[i];
    const bool numeric = (c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E';
    if (numeric) {
      token.push_back(c);
    } else if (!token.empty()) {
      push_token();
    }
  }
  if (!token.empty() && values.size() < 16) {
    push_token();
  }
  if (values.size() < 16) {
    return false;
  }
  for (int i = 0; i < 16; ++i) {
    out.m[i] = values[static_cast<size_t>(i)];
  }
  return true;
}

void save_matrix(const std::string& path, const Mat4& matrix) {
  std::ofstream out(path);
  out << "{\n  \"initial_pose\": [\n";
  for (int row = 0; row < 4; ++row) {
    out << "    [";
    for (int col = 0; col < 4; ++col) {
      out << matrix.m[row * 4 + col];
      if (col < 3) {
        out << ", ";
      }
    }
    out << (row < 3 ? "],\n" : "]\n");
  }
  out << "  ],\n"
      << "  \"description\": \"Transform from cuvslam world frame to robot base_link at startup\"\n"
      << "}\n";
}

bool directory_has_entries(const std::string& path) {
  std::error_code error;
  if (!std::filesystem::is_directory(path, error)) {
    return false;
  }
  return std::filesystem::directory_iterator(path, error) != std::filesystem::directory_iterator();
}

cuvslam::Image make_image(const cv::Mat& image, int64_t timestamp_ns, int32_t camera_index) {
  cuvslam::Image out;
  out.pixels = image.data;
  out.width = static_cast<int32_t>(image.cols);
  out.height = static_cast<int32_t>(image.rows);
  out.pitch = 0;
  out.is_gpu_mem = false;
  out.timestamp_ns = timestamp_ns;
  out.camera_index = camera_index;
  if (image.type() == CV_8UC1) {
    out.encoding = cuvslam::ImageData::Encoding::MONO;
    out.data_type = cuvslam::ImageData::DataType::UINT8;
  } else if (image.type() == CV_8UC3) {
    out.encoding = cuvslam::ImageData::Encoding::RGB;
    out.data_type = cuvslam::ImageData::DataType::UINT8;
  } else {
    throw std::runtime_error("unsupported image type");
  }
  return out;
}

cuvslam::Image make_depth(const cv::Mat& depth, int64_t timestamp_ns) {
  if (depth.type() != CV_16UC1) {
    throw std::runtime_error("depth must be 16UC1 millimeters");
  }
  cuvslam::Image out;
  out.pixels = depth.data;
  out.width = static_cast<int32_t>(depth.cols);
  out.height = static_cast<int32_t>(depth.rows);
  out.pitch = 0;
  out.encoding = cuvslam::ImageData::Encoding::MONO;
  out.data_type = cuvslam::ImageData::DataType::UINT16;
  out.is_gpu_mem = false;
  out.timestamp_ns = timestamp_ns;
  out.camera_index = 0;
  return out;
}

}  // namespace

class CuvslamNode : public rclcpp::Node {
public:
  CuvslamNode() : rclcpp::Node("cuvslam_node") {
    declare_parameters();
    odometry_mode_ = get_parameter("odometry_mode").as_string();
    if (odometry_mode_ != "rgbd" && odometry_mode_ != "stereo" && odometry_mode_ != "stereo_imu") {
      throw std::runtime_error("odometry_mode must be 'rgbd', 'stereo', or 'stereo_imu'");
    }
    stereo_mode_ = odometry_mode_ == "stereo";
    vio_mode_ = odometry_mode_ == "stereo_imu";
    stereo_images_ = stereo_mode_ || vio_mode_;
    publish_tf_ = get_parameter("publish_tf").as_bool();
    provide_odom_frame_ = get_parameter("provide_odom_frame").as_bool();
    warmup_frames_ = get_parameter("warmup_frames").as_int();
    enable_slam_ = get_parameter("enable_slam").as_bool();
    use_compressed_ = get_parameter("use_compressed").as_bool();
    reliable_qos_ = get_parameter("reliable_qos").as_bool();
    map_frame_ = get_parameter("map_frame").as_string();
    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    initial_pose_ = planar_pose(
      get_parameter("initial_x").as_double(), get_parameter("initial_y").as_double(),
      get_parameter("initial_yaw").as_double());

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/visual_odom", 10);
    slam_path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/visual_slam_path", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    keyframe_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/visual_keyframe", rclcpp::QoS(rclcpp::KeepLast(100)).reliable());
    tracker_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    imu_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    save_map_srv_ = create_service<std_srvs::srv::Trigger>(
      "/cuvslam/save_map",
      std::bind(&CuvslamNode::on_save_map, this, std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, tracker_group_);
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/cuvslam/reset",
      std::bind(&CuvslamNode::on_reset, this, std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, tracker_group_);
    localize_srv_ = create_service<std_srvs::srv::Trigger>(
      "/cuvslam/localize",
      std::bind(&CuvslamNode::on_localize, this, std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, tracker_group_);
    initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      std::bind(&CuvslamNode::on_initial_pose, this, std::placeholders::_1));
  }

  void start() {
    int32_t major = 0;
    int32_t minor = 0;
    int32_t patch = 0;
    const auto version = cuvslam::GetVersion(&major, &minor, &patch);
    RCLCPP_INFO(get_logger(), "cuVSLAM version: %.*s", static_cast<int>(version.size()), version.data());
    if (stereo_images_) {
      if (stereo_mode_) {
        RCLCPP_INFO(get_logger(), "cuVSLAM node started in stereo (IR only, Multicamera, no IMU) mode");
      } else {
        RCLCPP_INFO(get_logger(), "cuVSLAM node started in VIO (stereo IR + IMU) mode");
      }
      start_vio_info();
    } else {
      RCLCPP_INFO(get_logger(), "cuVSLAM node started in RGBD mode");
      start_rgbd_info();
    }
    if (publish_tf_ && provide_odom_frame_) {
      RCLCPP_INFO(
        get_logger(),
        "provide_odom_frame: frontend %s -> %s, backend %s -> %s",
        odom_frame_.c_str(), base_frame_.c_str(), map_frame_.c_str(), odom_frame_.c_str());
    }
  }

private:
  void declare_parameters() {
    declare_parameter<std::string>("odometry_mode", "rgbd");
    declare_parameter<std::string>("color_topic", "/camera/color/image_raw");
    declare_parameter<std::string>("depth_topic", "/camera/depth/image_raw");
    declare_parameter<std::string>("camera_info_topic", "/camera/color/camera_info");
    declare_parameter<std::string>("infra1_topic", "/camera/infra1/image_rect_raw");
    declare_parameter<std::string>("infra2_topic", "/camera/infra2/image_rect_raw");
    declare_parameter<std::string>("infra1_info_topic", "/camera/infra1/camera_info");
    declare_parameter<std::string>("infra2_info_topic", "/camera/infra2/camera_info");
    declare_parameter<std::string>("accel_topic", "/camera/accel/sample");
    declare_parameter<std::string>("gyro_topic", "/camera/gyro/sample");
    declare_parameter<std::string>("camera_optical_frame", "camera_color_optical_frame");
    declare_parameter<std::string>("infra1_optical_frame", "camera_infra1_optical_frame");
    declare_parameter<std::string>("infra2_optical_frame", "camera_infra2_optical_frame");
    declare_parameter<std::string>("imu_frame", "camera_gyro_optical_frame");
    declare_parameter<std::vector<double>>("imu_rig_matrix", std::vector<double>{});
    declare_parameter<std::string>("map_frame", "map");
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("base_footprint_frame", "base_footprint");
    // 接地点高度由 robot_sensor_bringup 的 base_link -> base_footprint 静态 TF 表达。
    // 本参数保留，节点不再用它发布里程计。
    declare_parameter<double>("base_link_height", 0.0);
    declare_parameter<bool>("publish_tf", true);
    declare_parameter<bool>("provide_odom_frame", true);
    declare_parameter<int>("warmup_frames", 30);
    declare_parameter<bool>("enable_slam", false);
    declare_parameter<bool>("sync_mode", false);
    declare_parameter<std::string>("map_folder", "");
    declare_parameter<bool>("auto_localize", false);
    declare_parameter<int>("localize_retry_frames", 90);
    declare_parameter<double>("localize_horizontal_radius", 1.5);
    declare_parameter<double>("localize_vertical_radius", 0.5);
    declare_parameter<double>("localize_horizontal_step", 0.5);
    declare_parameter<double>("localize_vertical_step", 0.25);
    declare_parameter<double>("localize_angular_step_deg", 30.0);
    declare_parameter<bool>("use_compressed", true);
    declare_parameter<bool>("reliable_qos", false);
    declare_parameter<double>("rgbd_sync_slop", 0.05);
    declare_parameter<double>("stereo_sync_slop", 0.01);
    declare_parameter<double>("imu_frequency", 200.0);
    declare_parameter<double>("gyroscope_noise_density", 0.00016968);
    declare_parameter<double>("gyroscope_random_walk", 0.000019393);
    declare_parameter<double>("accelerometer_noise_density", 0.002);
    declare_parameter<double>("accelerometer_random_walk", 0.003);
    declare_parameter<double>("initial_x", 0.0);
    declare_parameter<double>("initial_y", 0.0);
    declare_parameter<double>("initial_yaw", 0.0);
  }

  rclcpp::QoS sensor_qos(size_t depth) const {
    rclcpp::QoS qos{rclcpp::KeepLast(depth)};
    if (reliable_qos_) {
      qos.reliable();
    } else {
      qos.best_effort();
    }
    return qos;
  }

  void start_rgbd_info() {
    rclcpp::SubscriptionOptions options;
    options.callback_group = tracker_group_;
    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      get_parameter("camera_info_topic").as_string(), 10,
      std::bind(&CuvslamNode::on_rgbd_info, this, std::placeholders::_1), options);
  }

  void start_vio_info() {
    rclcpp::SubscriptionOptions options;
    options.callback_group = tracker_group_;
    infra1_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      get_parameter("infra1_info_topic").as_string(), sensor_qos(10),
      std::bind(&CuvslamNode::on_infra1_info, this, std::placeholders::_1), options);
    infra2_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      get_parameter("infra2_info_topic").as_string(), sensor_qos(10),
      std::bind(&CuvslamNode::on_infra2_info, this, std::placeholders::_1), options);
    vio_init_timer_ = create_wall_timer(
      std::chrono::milliseconds(200), std::bind(&CuvslamNode::try_init_vio, this), tracker_group_);
  }

  void on_rgbd_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (odom_) {
      return;
    }
    cuvslam::Camera camera;
    camera.size = {static_cast<int32_t>(msg->width), static_cast<int32_t>(msg->height)};
    camera.principal = {static_cast<float>(msg->k[2]), static_cast<float>(msg->k[5])};
    camera.focal = {static_cast<float>(msg->k[0]), static_cast<float>(msg->k[4])};
    camera.distortion.model = cuvslam::Distortion::Model::Pinhole;
    cuvslam::Rig rig;
    rig.cameras = {camera};
    cuvslam::Odometry::Config config;
    config.odometry_mode = cuvslam::Odometry::OdometryMode::RGBD;
    config.async_sba = true;
    config.enable_final_landmarks_export = true;
    config.rgbd_settings.depth_scale_factor = 1000.0f;
    config.rgbd_settings.depth_camera_id = 0;
    config.rgbd_settings.enable_depth_stereo_tracking = false;
    odom_ = std::make_unique<cuvslam::Odometry>(rig, config);
    apply_sba_limits();
    maybe_create_slam(rig);
    camera_info_sub_.reset();
    RCLCPP_INFO(get_logger(), "cuVSLAM RGBD tracker initialized (async SBA)");
    lookup_camera_tf();
  }

  void on_infra1_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    infra1_info_ = msg;
  }

  void on_infra2_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    infra2_info_ = msg;
  }

  void try_init_vio() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (odom_ || !infra1_info_ || !infra2_info_) {
      return;
    }
    const std::string left_frame = get_parameter("infra1_optical_frame").as_string();
    const std::string right_frame = get_parameter("infra2_optical_frame").as_string();
    ++vio_tf_attempts_;
    double baseline = 0.05;
    bool have_baseline = false;
    try {
      const auto tf = tf_buffer_->lookupTransform(
        left_frame, right_frame, tf2::TimePointZero, std::chrono::milliseconds(200));
      baseline = std::abs(tf.transform.translation.x);
      have_baseline = true;
      RCLCPP_INFO(get_logger(), "Stereo baseline from TF: %.4f m", baseline);
    } catch (const tf2::TransformException& ex) {
      if (vio_tf_attempts_ < 25) {
        RCLCPP_INFO(get_logger(), "Waiting for stereo TF (%d/25): %s", vio_tf_attempts_, ex.what());
        return;
      }
      const double fx = infra2_info_->k[0];
      const double p3 = infra2_info_->p[3];
      if (p3 != 0.0 && fx != 0.0) {
        baseline = std::abs(-p3 / fx);
        RCLCPP_WARN(get_logger(), "Stereo TF unavailable; baseline from projection %.4f m", baseline);
      } else {
        RCLCPP_WARN(get_logger(), "Stereo TF unavailable; using default baseline %.4f m", baseline);
      }
    }

    cuvslam::Camera left;
    left.size = {static_cast<int32_t>(infra1_info_->width), static_cast<int32_t>(infra1_info_->height)};
    left.principal = {static_cast<float>(infra1_info_->k[2]), static_cast<float>(infra1_info_->k[5])};
    left.focal = {static_cast<float>(infra1_info_->k[0]), static_cast<float>(infra1_info_->k[4])};
    left.distortion.model = cuvslam::Distortion::Model::Pinhole;
    cuvslam::Camera right = left;
    right.size = {static_cast<int32_t>(infra2_info_->width), static_cast<int32_t>(infra2_info_->height)};
    right.principal = {static_cast<float>(infra2_info_->k[2]), static_cast<float>(infra2_info_->k[5])};
    right.focal = {static_cast<float>(infra2_info_->k[0]), static_cast<float>(infra2_info_->k[4])};
    right.rig_from_camera.rotation = {0.0f, 0.0f, 0.0f, 1.0f};
    right.rig_from_camera.translation = {static_cast<float>(baseline), 0.0f, 0.0f};

    cuvslam::Rig rig;
    rig.cameras = {left, right};
    cuvslam::Odometry::Config config;
    config.async_sba = true;
    config.enable_final_landmarks_export = true;
    config.rectified_stereo_camera = true;
    if (stereo_mode_) {
      config.odometry_mode = cuvslam::Odometry::OdometryMode::Multicamera;
    } else {
      cuvslam::ImuCalibration imu;
      imu.rig_from_imu.rotation = {0.0f, 0.0f, 0.0f, 1.0f};
      const std::string imu_frame = get_parameter("imu_frame").as_string();
      bool have_imu = false;
      const auto imu_matrix = get_parameter("imu_rig_matrix").as_double_array();
      if (!imu_matrix.empty()) {
        if (const auto transform = valid_imu_matrix(imu_matrix)) {
          const Quat rotation = matrix_to_quat(*transform);
          imu.rig_from_imu.rotation = {
            static_cast<float>(rotation.x), static_cast<float>(rotation.y),
            static_cast<float>(rotation.z), static_cast<float>(rotation.w)};
          imu.rig_from_imu.translation = {
            static_cast<float>(transform->m[3]), static_cast<float>(transform->m[7]),
            static_cast<float>(transform->m[11])};
          have_imu = true;
          RCLCPP_INFO(
            get_logger(),
            "IMU extrinsic from parameters: t=[%.3f, %.3f, %.3f] q=[%.3f, %.3f, %.3f, %.3f]",
            transform->m[3], transform->m[7], transform->m[11], rotation.x, rotation.y, rotation.z,
            rotation.w);
        } else {
          RCLCPP_WARN(get_logger(), "IMU extrinsic parameters invalid, using TF");
        }
      }
      if (!have_imu) {
        try {
          const auto tf = tf_buffer_->lookupTransform(
            left_frame, imu_frame, tf2::TimePointZero, std::chrono::milliseconds(200));
          imu.rig_from_imu.rotation = {
            static_cast<float>(tf.transform.rotation.x), static_cast<float>(tf.transform.rotation.y),
            static_cast<float>(tf.transform.rotation.z), static_cast<float>(tf.transform.rotation.w)};
          imu.rig_from_imu.translation = {
            static_cast<float>(tf.transform.translation.x), static_cast<float>(tf.transform.translation.y),
            static_cast<float>(tf.transform.translation.z)};
          have_imu = true;
          RCLCPP_INFO(
            get_logger(),
            "IMU extrinsic from TF: t=[%.3f, %.3f, %.3f] q=[%.3f, %.3f, %.3f, %.3f]",
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z,
            tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z,
            tf.transform.rotation.w);
        } catch (const tf2::TransformException& ex) {
          if (have_baseline && vio_tf_attempts_ < 25) {
            RCLCPP_INFO(get_logger(), "Waiting for IMU TF (%d/25): %s", vio_tf_attempts_, ex.what());
            return;
          }
          RCLCPP_WARN(get_logger(), "IMU TF unavailable, using identity rig_from_imu: %s", ex.what());
        }
      }
      imu.frequency = static_cast<float>(get_parameter("imu_frequency").as_double());
      imu.gyroscope_noise_density = static_cast<float>(get_parameter("gyroscope_noise_density").as_double());
      imu.gyroscope_random_walk = static_cast<float>(get_parameter("gyroscope_random_walk").as_double());
      imu.accelerometer_noise_density = static_cast<float>(get_parameter("accelerometer_noise_density").as_double());
      imu.accelerometer_random_walk = static_cast<float>(get_parameter("accelerometer_random_walk").as_double());
      (void)have_imu;
      rig.imus = {imu};
      config.odometry_mode = cuvslam::Odometry::OdometryMode::Inertial;
      config.debug_imu_mode = false;
    }
    odom_ = std::make_unique<cuvslam::Odometry>(rig, config);
    apply_sba_limits();
    maybe_create_slam(rig);
    if (vio_init_timer_) {
      vio_init_timer_->cancel();
    }
    infra1_info_sub_.reset();
    infra2_info_sub_.reset();
    if (stereo_mode_) {
      RCLCPP_INFO(get_logger(), "cuVSLAM stereo tracker initialized (Multicamera, no IMU)");
    } else {
      start_imu_subscribers();
      RCLCPP_INFO(get_logger(), "cuVSLAM VIO tracker initialized (stereo + IMU)");
    }
    lookup_camera_tf();
  }

  void apply_sba_limits() {
    try {
      odom_->ApplyPersistentInternalParameters({
        cuvslam::internal::InternalParameter{"sba.num_sba_frames", "7"},
        cuvslam::internal::InternalParameter{"sba.num_inertial_sba_frames", "9"},
      });
    } catch (const std::exception& ex) {
      RCLCPP_WARN(get_logger(), "Could not apply SBA window limits: %s", ex.what());
    }
  }

  void maybe_create_slam(const cuvslam::Rig& rig) {
    if (!enable_slam_ || !odom_) {
      return;
    }
    cuvslam::Slam::Config config;
    config.sync_mode = get_parameter("sync_mode").as_bool();
    slam_ = std::make_unique<cuvslam::Slam>(rig, odom_->GetPrimaryCameras(), config);
    RCLCPP_INFO(
      get_logger(), "cuVSLAM SLAM initialized (sync_mode=%s)", config.sync_mode ? "true" : "false");
    if (get_parameter("auto_localize").as_bool() && directory_has_entries(current_map_folder())) {
      RCLCPP_INFO(get_logger(), "Saved map found, will localize once tracking starts");
    }
  }

  void lookup_camera_tf() {
    tf_attempts_ = 0;
    tf_timer_ = create_wall_timer(
      std::chrono::seconds(1), std::bind(&CuvslamNode::on_tf_lookup, this), tracker_group_);
  }

  void on_tf_lookup() {
    ++tf_attempts_;
    const std::string camera_frame = stereo_images_ ? get_parameter("infra1_optical_frame").as_string()
                                                    : get_parameter("camera_optical_frame").as_string();
    try {
      const auto tf = tf_buffer_->lookupTransform(
        base_frame_, camera_frame, tf2::TimePointZero, std::chrono::milliseconds(500));
      base_from_camera_ = tf_to_matrix(tf.transform);
      if (tf_timer_) {
        tf_timer_->cancel();
      }
      RCLCPP_INFO(
        get_logger(), "Got %s -> %s: t=[%.3f, %.3f, %.3f]", base_frame_.c_str(), camera_frame.c_str(),
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
      start_image_subscribers();
    } catch (const tf2::TransformException& ex) {
      if (tf_attempts_ >= 15) {
        base_from_camera_ = identity();
        if (tf_timer_) {
          tf_timer_->cancel();
        }
        RCLCPP_WARN(get_logger(), "TF lookup failed after 15 attempts, using identity: %s", ex.what());
        start_image_subscribers();
      } else {
        RCLCPP_INFO(get_logger(), "Waiting for TF %s -> %s (%d/15)", base_frame_.c_str(), camera_frame.c_str(), tf_attempts_);
      }
    }
  }

  void start_image_subscribers() {
    if (images_started_) {
      return;
    }
    images_started_ = true;
    rclcpp::SubscriptionOptions options;
    options.callback_group = tracker_group_;
    const size_t image_depth = get_parameter("sync_mode").as_bool() ? 30 : 5;
    const rmw_qos_profile_t image_qos = sensor_qos(image_depth).get_rmw_qos_profile();
    if (stereo_images_) {
      const double slop = get_parameter("stereo_sync_slop").as_double();
      const std::string left_topic = get_parameter("infra1_topic").as_string();
      const std::string right_topic = get_parameter("infra2_topic").as_string();
      if (use_compressed_) {
        left_compressed_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::CompressedImage>>(
          shared_from_this(), left_topic, image_qos, options);
        right_compressed_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::CompressedImage>>(
          shared_from_this(), right_topic, image_qos, options);
        stereo_compressed_sync_ = std::make_shared<message_filters::Synchronizer<CompressedPolicy>>(
          CompressedPolicy(10), *left_compressed_sub_, *right_compressed_sub_);
        stereo_compressed_sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(slop));
        stereo_compressed_sync_->registerCallback(std::bind(
          &CuvslamNode::on_stereo_compressed, this, std::placeholders::_1, std::placeholders::_2));
        RCLCPP_INFO(
          get_logger(), "%s subscribers started (compressed)", stereo_mode_ ? "Stereo" : "VIO");
      } else {
        left_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
          shared_from_this(), left_topic, image_qos, options);
        right_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
          shared_from_this(), right_topic, image_qos, options);
        stereo_sync_ = std::make_shared<message_filters::Synchronizer<StereoPolicy>>(
          StereoPolicy(10), *left_sub_, *right_sub_);
        stereo_sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(slop));
        stereo_sync_->registerCallback(std::bind(
          &CuvslamNode::on_stereo, this, std::placeholders::_1, std::placeholders::_2));
        RCLCPP_INFO(
          get_logger(), "%s subscribers started (raw)", stereo_mode_ ? "Stereo" : "VIO");
      }
      return;
    }
    const double slop = get_parameter("rgbd_sync_slop").as_double();
    if (use_compressed_) {
      color_compressed_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::CompressedImage>>(
        shared_from_this(), get_parameter("color_topic").as_string(), image_qos, options);
      depth_compressed_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::CompressedImage>>(
        shared_from_this(), get_parameter("depth_topic").as_string(), image_qos, options);
      rgbd_compressed_sync_ = std::make_shared<message_filters::Synchronizer<CompressedPolicy>>(
        CompressedPolicy(10), *color_compressed_sub_, *depth_compressed_sub_);
      rgbd_compressed_sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(slop));
      rgbd_compressed_sync_->registerCallback(std::bind(
        &CuvslamNode::on_rgbd_compressed, this, std::placeholders::_1, std::placeholders::_2));
    } else {
      color_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
        shared_from_this(), get_parameter("color_topic").as_string(), image_qos, options);
      depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
        shared_from_this(), get_parameter("depth_topic").as_string(), image_qos, options);
      rgbd_sync_ = std::make_shared<message_filters::Synchronizer<ImagePolicy>>(
        ImagePolicy(10), *color_sub_, *depth_sub_);
      rgbd_sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(slop));
      rgbd_sync_->registerCallback(std::bind(
        &CuvslamNode::on_rgbd, this, std::placeholders::_1, std::placeholders::_2));
    }
    RCLCPP_INFO(
      get_logger(), "RGBD subscribers started (%s)", use_compressed_ ? "compressed" : "raw");
  }

  void start_imu_subscribers() {
    rclcpp::QoS qos{rclcpp::KeepLast(2000)};
    qos.best_effort();
    rclcpp::SubscriptionOptions options;
    options.callback_group = imu_group_;
    accel_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      get_parameter("accel_topic").as_string(), qos,
      std::bind(&CuvslamNode::on_accel, this, std::placeholders::_1), options);
    gyro_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      get_parameter("gyro_topic").as_string(), qos,
      std::bind(&CuvslamNode::on_gyro, this, std::placeholders::_1), options);
  }

  void on_accel(const sensor_msgs::msg::Imu::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(accel_mutex_);
    if (pending_accels_.size() >= 500) {
      pending_accels_.pop_front();
    }
    pending_accels_.push_back(msg);
  }

  void on_gyro(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const int64_t gyro_ts = stamp_ns(msg->header.stamp);
    sensor_msgs::msg::Imu::SharedPtr accel;
    {
      std::lock_guard<std::mutex> lock(accel_mutex_);
      int64_t best_delta = kImuPairNs + 1;
      for (const auto& candidate : pending_accels_) {
        const int64_t accel_ts = stamp_ns(candidate->header.stamp);
        if (accel_ts > gyro_ts) {
          continue;
        }
        const int64_t delta = gyro_ts - accel_ts;
        if (delta <= kImuPairNs && delta < best_delta) {
          best_delta = delta;
          accel = candidate;
        }
      }
    }
    if (!accel) {
      return;
    }
    ImuSample sample;
    sample.timestamp_ns = gyro_ts;
    sample.ax = accel->linear_acceleration.x;
    sample.ay = accel->linear_acceleration.y;
    sample.az = accel->linear_acceleration.z;
    sample.gx = msg->angular_velocity.x;
    sample.gy = msg->angular_velocity.y;
    sample.gz = msg->angular_velocity.z;
    std::lock_guard<std::mutex> lock(imu_mutex_);
    if (imu_buffer_.size() >= 2000) {
      imu_buffer_.pop_front();
    }
    imu_buffer_.push_back(sample);
  }

  void on_rgbd(
    const sensor_msgs::msg::Image::ConstSharedPtr& color, const sensor_msgs::msg::Image::ConstSharedPtr& depth) {
    cv_bridge::CvImageConstPtr color_image;
    cv_bridge::CvImageConstPtr depth_image;
    try {
      color_image = cv_bridge::toCvCopy(color, "rgb8");
      depth_image = cv_bridge::toCvCopy(depth, depth->encoding);
    } catch (const std::exception& ex) {
      RCLCPP_WARN(get_logger(), "RGBD decode failed: %s", ex.what());
      return;
    }
    cv::Mat color_mat = color_image->image;
    cv::Mat depth_mat = depth_image->image;
    process_rgbd(color_mat, depth_mat, stamp_ns(color->header.stamp), color->header.stamp);
  }

  void on_rgbd_compressed(
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr& color,
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr& depth) {
    cv::Mat color_image;
    cv::Mat depth_image;
    try {
      color_image = decode_color(*color);
      depth_image = decode_depth(*depth);
    } catch (const std::exception& ex) {
      RCLCPP_WARN(get_logger(), "RGBD decode failed: %s", ex.what());
      return;
    }
    process_rgbd(color_image, depth_image, stamp_ns(color->header.stamp), color->header.stamp);
  }

  void on_stereo(
    const sensor_msgs::msg::Image::ConstSharedPtr& left, const sensor_msgs::msg::Image::ConstSharedPtr& right) {
    if (left->encoding != "mono8" || right->encoding != "mono8") {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Expected mono8 IR images, got %s / %s", left->encoding.c_str(),
        right->encoding.c_str());
      return;
    }
    cv_bridge::CvImageConstPtr left_cv;
    cv_bridge::CvImageConstPtr right_cv;
    try {
      left_cv = cv_bridge::toCvCopy(left, "mono8");
      right_cv = cv_bridge::toCvCopy(right, "mono8");
    } catch (const cv_bridge::Exception& ex) {
      RCLCPP_WARN(get_logger(), "Stereo decode failed: %s", ex.what());
      return;
    }
    cv::Mat left_image = left_cv->image;
    cv::Mat right_image = right_cv->image;
    track_stereo(left_image, right_image, stamp_ns(left->header.stamp), left->header.stamp);
  }

  void on_stereo_compressed(
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr& left,
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr& right) {
    cv::Mat left_image;
    cv::Mat right_image;
    try {
      left_image = decode_mono(*left);
      right_image = decode_mono(*right);
    } catch (const std::exception& ex) {
      RCLCPP_WARN(get_logger(), "Stereo decode failed: %s", ex.what());
      return;
    }
    track_stereo(left_image, right_image, stamp_ns(left->header.stamp), left->header.stamp);
  }

  void track_stereo(
    cv::Mat& left_image, cv::Mat& right_image, int64_t timestamp, const builtin_interfaces::msg::Time& stamp) {
    ++frame_count_;
    if (frame_count_ <= warmup_frames_) {
      if (frame_count_ == warmup_frames_) {
        if (stereo_mode_) {
          RCLCPP_INFO(
            get_logger(), "Stereo warmup complete (%ld frames). Tracking started.", static_cast<long>(warmup_frames_));
        } else {
          RCLCPP_INFO(
            get_logger(), "VIO warmup complete (%ld frames). Tracking started.", static_cast<long>(warmup_frames_));
        }
      }
      return;
    }
    if (!stereo_mode_) {
      register_imu(timestamp);
    }
    try {
      std::vector<cuvslam::Image> images{make_image(left_image, timestamp, 0), make_image(right_image, timestamp, 1)};
      cuvslam::PoseEstimate estimate;
      std::optional<cuvslam::Pose> slam_pose;
      std::vector<cuvslam::PoseStamped> slam_poses;
      bool keyframe = false;
      bool loop_closure = false;
      bool pose_graph_optimized = false;
      int64_t metrics_ns = 0;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!odom_) {
          return;
        }
        estimate = odom_->Track(images);
        if (vio_mode_ && odom_->GetLastGravity().has_value()) {
          if (const auto imu_state = odom_->GetImuState()) {
            acc_bias_[0] = imu_state->acc_bias[0];
            acc_bias_[1] = imu_state->acc_bias[1];
            acc_bias_[2] = imu_state->acc_bias[2];
            have_acc_bias_ = true;
            const double t_sec = static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
            // std::fprintf(
            //     stderr,
            //     "imu_bias t=%.6f bgx=%.8g bgy=%.8g bgz=%.8g bax=%.8g bay=%.8g baz=%.8g\n",
            //     t_sec, imu_state->gyro_bias[0], imu_state->gyro_bias[1], imu_state->gyro_bias[2],
            //     imu_state->acc_bias[0], imu_state->acc_bias[1], imu_state->acc_bias[2]);
          }
        }
        const SlamStep slam_step = advance_slam(estimate);
        slam_pose = slam_step.pose;
        keyframe = slam_step.keyframe;
        copy_slam_trajectory(estimate, slam_poses, loop_closure, pose_graph_optimized, metrics_ns);
      }
      last_tracked_image_ns_ = timestamp;
      remember_images({left_image, right_image}, timestamp);
      publish_pose(estimate, slam_pose, timestamp, stamp, keyframe);
      publish_slam_path(slam_poses, stamp, loop_closure, pose_graph_optimized, metrics_ns);
    } catch (const std::exception& ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "VIO track failed: %s", ex.what());
    }
  }

  void process_rgbd(
    cv::Mat& color, cv::Mat& depth, int64_t timestamp, const builtin_interfaces::msg::Time& stamp) {
    ++frame_count_;
    if (frame_count_ <= warmup_frames_) {
      if (frame_count_ == warmup_frames_) {
        RCLCPP_INFO(get_logger(), "Warmup complete (%ld frames). Tracking started.", static_cast<long>(warmup_frames_));
      }
      return;
    }
    try {
      std::vector<cuvslam::Image> images{make_image(color, timestamp, 0)};
      std::vector<cuvslam::Image> depths{make_depth(depth, timestamp)};
      cuvslam::PoseEstimate estimate;
      std::optional<cuvslam::Pose> slam_pose;
      std::vector<cuvslam::PoseStamped> slam_poses;
      bool keyframe = false;
      bool loop_closure = false;
      bool pose_graph_optimized = false;
      int64_t metrics_ns = 0;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!odom_) {
          return;
        }
        estimate = odom_->Track(images, {}, depths);
        const SlamStep slam_step = advance_slam(estimate);
        slam_pose = slam_step.pose;
        keyframe = slam_step.keyframe;
        copy_slam_trajectory(estimate, slam_poses, loop_closure, pose_graph_optimized, metrics_ns);
      }
      remember_images({color}, timestamp);
      publish_pose(estimate, slam_pose, timestamp, stamp, keyframe);
      publish_slam_path(slam_poses, stamp, loop_closure, pose_graph_optimized, metrics_ns);
    } catch (const std::exception& ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "RGBD track failed: %s", ex.what());
    }
  }

  struct SlamStep {
    std::optional<cuvslam::Pose> pose;
    bool keyframe{false};
  };

  SlamStep advance_slam(const cuvslam::PoseEstimate& estimate) {
    SlamStep step;
    if (!slam_ || !odom_ || !estimate.world_from_rig) {
      return step;
    }
    cuvslam::Odometry::State state;
    odom_->GetState(state);
    slam_->Track(state);
    step.pose = slam_->GetPose();
    step.keyframe = state.keyframe;
    return step;
  }

  void copy_slam_trajectory(
    const cuvslam::PoseEstimate& estimate, std::vector<cuvslam::PoseStamped>& poses, bool& loop_closure,
    bool& pose_graph_optimized, int64_t& metrics_ns) {
    poses.clear();
    loop_closure = false;
    pose_graph_optimized = false;
    metrics_ns = 0;
    if (!slam_ || !estimate.world_from_rig) {
      return;
    }
    try {
      slam_->GetAllSlamPoses(poses);
    } catch (const std::exception& ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "GetAllSlamPoses failed: %s", ex.what());
    }
    try {
      cuvslam::Slam::Metrics metrics;
      slam_->GetSlamMetrics(metrics);
      loop_closure = metrics.lc_status;
      pose_graph_optimized = metrics.pgo_status;
      metrics_ns = metrics.timestamp_ns;
    } catch (const std::exception&) {
    }
  }

  builtin_interfaces::msg::Time stamp_from_ns(int64_t timestamp_ns) const {
    builtin_interfaces::msg::Time stamp;
    if (timestamp_ns < 0) {
      return stamp;
    }
    stamp.sec = static_cast<int32_t>(timestamp_ns / 1000000000LL);
    stamp.nanosec = static_cast<uint32_t>(timestamp_ns % 1000000000LL);
    return stamp;
  }

  void publish_slam_path(
    const std::vector<cuvslam::PoseStamped>& poses, const builtin_interfaces::msg::Time& stamp, bool loop_closure,
    bool pose_graph_optimized, int64_t metrics_ns) {
    if (poses.empty()) {
      return;
    }
    Mat4 initial;
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      initial = initial_pose_;
    }
    const Mat4 camera_from_base = inverse_rigid(base_from_camera_);
    nav_msgs::msg::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = map_frame_;
    path.poses.reserve(poses.size());
    int moved = 0;
    double max_shift = 0.0;
    for (const auto& sample : poses) {
      const Mat4 world_from_rig = pose_to_matrix(sample.pose);
      const Mat4 world_from_base = multiply(multiply(base_from_camera_, world_from_rig), camera_from_base);
      const Mat4 map_from_base = multiply(initial, world_from_base);
      const Quat rotation = matrix_to_quat(map_from_base);
      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = stamp_from_ns(sample.timestamp_ns);
      pose.header.frame_id = map_frame_;
      pose.pose.position.x = map_from_base.m[3];
      pose.pose.position.y = map_from_base.m[7];
      pose.pose.position.z = map_from_base.m[11];
      pose.pose.orientation.x = rotation.x;
      pose.pose.orientation.y = rotation.y;
      pose.pose.orientation.z = rotation.z;
      pose.pose.orientation.w = rotation.w;
      path.poses.push_back(pose);

      const std::array<double, 3> position{map_from_base.m[3], map_from_base.m[7], map_from_base.m[11]};
      const auto previous = published_slam_positions_.find(sample.timestamp_ns);
      if (previous != published_slam_positions_.end()) {
        const double dx = position[0] - previous->second[0];
        const double dy = position[1] - previous->second[1];
        const double dz = position[2] - previous->second[2];
        const double shift = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (shift > 0.005) {
          ++moved;
          max_shift = std::max(max_shift, shift);
        }
      }
      published_slam_positions_[sample.timestamp_ns] = position;
    }
    slam_path_pub_->publish(path);
    const double pose_time_s = static_cast<double>(poses.back().timestamp_ns) * 1e-9;
    if (moved > 1) {
      RCLCPP_INFO(
        get_logger(), "SLAM map updated: moved %d/%zu poses, max shift %.3f m, t=%.3f", moved,
        poses.size(), max_shift, pose_time_s);
    }
    const bool new_event = metrics_ns != 0 && metrics_ns != last_logged_metrics_ns_;
    if (!new_event) {
      return;
    }
    last_logged_metrics_ns_ = metrics_ns;
    if (loop_closure) {
      RCLCPP_INFO(get_logger(), "Loop closure detected, t=%.3f", pose_time_s);
    }
    (void)pose_graph_optimized;
  }

  void publish_empty_slam_path() {
    published_slam_positions_.clear();
    last_logged_metrics_ns_ = 0;
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = map_frame_;
    slam_path_pub_->publish(path);
  }

  int register_imu(int64_t up_to_ns) {
    std::vector<ImuSample> samples;
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      std::sort(imu_buffer_.begin(), imu_buffer_.end(), [](const ImuSample& a, const ImuSample& b) {
        return a.timestamp_ns < b.timestamp_ns;
      });
      std::deque<ImuSample> remaining;
      for (const auto& sample : imu_buffer_) {
        if (sample.timestamp_ns <= up_to_ns) {
          samples.push_back(sample);
        } else {
          remaining.push_back(sample);
        }
      }
      imu_buffer_.swap(remaining);
    }
    const int64_t floor_ns = std::max(last_registered_imu_ns_, last_tracked_image_ns_);
    int registered = 0;
    int dropped = 0;
    for (const auto& sample : samples) {
      if (sample.timestamp_ns <= floor_ns) {
        ++dropped;
        continue;
      }
      cuvslam::ImuMeasurement measurement;
      measurement.timestamp_ns = sample.timestamp_ns;
      measurement.linear_accelerations = {
        static_cast<float>(sample.ax), static_cast<float>(sample.ay), static_cast<float>(sample.az)};
      measurement.angular_velocities = {
        static_cast<float>(sample.gx), static_cast<float>(sample.gy), static_cast<float>(sample.gz)};
      try {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!odom_) {
          break;
        }
        odom_->RegisterImuMeasurement(0, measurement);
        last_registered_imu_ns_ = sample.timestamp_ns;
        ++registered;
      } catch (const std::exception&) {
        ++dropped;
      }
    }
    if (dropped > 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropped %d late IMU samples", dropped);
    }
    return registered;
  }

  void remember_images(const std::vector<cv::Mat>& images, int64_t timestamp) {
    std::lock_guard<std::mutex> lock(image_mutex_);
    last_images_.clear();
    last_image_timestamp_ns_ = timestamp;
    for (const auto& image : images) {
      last_images_.push_back(image.clone());
    }
  }

  Mat4 base_pose_from_rig(const cuvslam::Pose& pose) const {
    const Mat4 world_from_rig = pose_to_matrix(pose);
    const Mat4 camera_from_base = inverse_rigid(base_from_camera_);
    return multiply(multiply(base_from_camera_, world_from_rig), camera_from_base);
  }

  cuvslam::Pose rig_pose_from_base(const Mat4& map_from_base) const {
    const Mat4 camera_from_base = inverse_rigid(base_from_camera_);
    const Mat4 world_from_rig = multiply(multiply(camera_from_base, map_from_base), base_from_camera_);
    const Quat rotation = matrix_to_quat(world_from_rig);
    cuvslam::Pose pose;
    pose.rotation = {
      static_cast<float>(rotation.x), static_cast<float>(rotation.y),
      static_cast<float>(rotation.z), static_cast<float>(rotation.w)};
    pose.translation = {
      static_cast<float>(world_from_rig.m[3]), static_cast<float>(world_from_rig.m[7]),
      static_cast<float>(world_from_rig.m[11])};
    return pose;
  }

  void fill_transform(geometry_msgs::msg::Transform& transform, const Mat4& pose) const {
    const Quat rotation = matrix_to_quat(pose);
    transform.translation.x = pose.m[3];
    transform.translation.y = pose.m[7];
    transform.translation.z = pose.m[11];
    transform.rotation.x = rotation.x;
    transform.rotation.y = rotation.y;
    transform.rotation.z = rotation.z;
    transform.rotation.w = rotation.w;
  }

  void publish_pose(
    const cuvslam::PoseEstimate& estimate, const std::optional<cuvslam::Pose>& slam_pose, int64_t timestamp,
    const builtin_interfaces::msg::Time& stamp, bool keyframe) {
    if (!estimate.world_from_rig) {
      if (!tracking_lost_) {
        RCLCPP_WARN(get_logger(), "Tracking lost!");
        tracking_lost_ = true;
      }
      return;
    }
    if (tracking_lost_) {
      RCLCPP_INFO(get_logger(), "Tracking recovered!");
      tracking_lost_ = false;
    }
    maybe_auto_localize();
    const Mat4 odom_from_base = base_pose_from_rig(estimate.world_from_rig->pose);
    const bool map_loaded = directory_has_entries(current_map_folder());
    const bool use_backend = enable_slam_ && slam_pose.has_value() && !(map_loaded && !relocalized_);
    Mat4 initial;
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      initial = initial_pose_;
    }
    const Mat4 map_from_base = multiply(
      initial, use_backend ? base_pose_from_rig(*slam_pose) : odom_from_base);
    const Mat4 map_from_odom = multiply(map_from_base, inverse_rigid(odom_from_base));
    const Quat rotation = matrix_to_quat(map_from_base);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = map_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = map_from_base.m[3];
    odom.pose.pose.position.y = map_from_base.m[7];
    odom.pose.pose.position.z = map_from_base.m[11];
    odom.pose.pose.orientation.x = rotation.x;
    odom.pose.pose.orientation.y = rotation.y;
    odom.pose.pose.orientation.z = rotation.z;
    odom.pose.pose.orientation.w = rotation.w;
    if (has_previous_pose_) {
      const double dt = static_cast<double>(timestamp - previous_pose_ns_) / 1e9;
      if (dt > 1e-4) {
        odom.twist.twist.linear.x = (odom_from_base.m[3] - previous_position_[0]) / dt;
        odom.twist.twist.linear.y = (odom_from_base.m[7] - previous_position_[1]) / dt;
        odom.twist.twist.linear.z = (odom_from_base.m[11] - previous_position_[2]) / dt;
      }
    }
    previous_position_[0] = odom_from_base.m[3];
    previous_position_[1] = odom_from_base.m[7];
    previous_position_[2] = odom_from_base.m[11];
    previous_pose_ns_ = timestamp;
    has_previous_pose_ = true;
    odom_pub_->publish(odom);
    if (keyframe) {
      geometry_msgs::msg::PoseStamped keyframe_pose;
      keyframe_pose.header = odom.header;
      keyframe_pose.pose = odom.pose.pose;
      keyframe_pub_->publish(keyframe_pose);
    }

    if (!publish_tf_) {
      return;
    }
    geometry_msgs::msg::TransformStamped map_to_odom;
    map_to_odom.header.stamp = stamp;
    map_to_odom.header.frame_id = map_frame_;
    map_to_odom.child_frame_id = odom_frame_;
    fill_transform(map_to_odom.transform, provide_odom_frame_ ? map_from_odom : map_from_base);
    tf_broadcaster_->sendTransform(map_to_odom);

    if (!provide_odom_frame_ && external_odom_available(stamp)) {
      return;
    }
    geometry_msgs::msg::TransformStamped odom_to_base;
    odom_to_base.header.stamp = stamp;
    odom_to_base.header.frame_id = odom_frame_;
    odom_to_base.child_frame_id = base_frame_;
    if (provide_odom_frame_) {
      fill_transform(odom_to_base.transform, odom_from_base);
    } else {
      odom_to_base.transform.rotation.w = 1.0;
    }
    tf_broadcaster_->sendTransform(odom_to_base);
    if (provide_odom_frame_) {
      return;
    }
    if (own_fallback_stamps_.size() >= 100) {
      own_fallback_stamps_.pop_front();
    }
    own_fallback_stamps_.push_back(stamp);
  }

  bool external_odom_available(const builtin_interfaces::msg::Time& stamp) {
    try {
      const auto tf = tf_buffer_->lookupTransform(
        odom_frame_, base_frame_, stamp, std::chrono::milliseconds(50));
      return !is_own_fallback(tf.header.stamp);
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  bool is_own_fallback(const builtin_interfaces::msg::Time& stamp) const {
    for (const auto& own : own_fallback_stamps_) {
      if (own.sec == stamp.sec && own.nanosec == stamp.nanosec) {
        return true;
      }
    }
    return false;
  }

  cv::Mat decode_mono(const sensor_msgs::msg::CompressedImage& msg) const {
    const cv::Mat encoded(1, static_cast<int>(msg.data.size()), CV_8UC1, const_cast<uint8_t*>(msg.data.data()));
    cv::Mat gray = cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);
    if (gray.empty() || gray.type() != CV_8UC1) {
      throw std::runtime_error("mono decode failed");
    }
    return gray;
  }

  cv::Mat decode_color(const sensor_msgs::msg::CompressedImage& msg) const {
    const cv::Mat encoded(1, static_cast<int>(msg.data.size()), CV_8UC1, const_cast<uint8_t*>(msg.data.data()));
    cv::Mat bgr = cv::imdecode(encoded, cv::IMREAD_COLOR);
    if (bgr.empty()) {
      throw std::runtime_error("color decode failed");
    }
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    return rgb;
  }

  cv::Mat decode_depth(const sensor_msgs::msg::CompressedImage& msg) const {
    if (msg.data.size() <= 12) {
      throw std::runtime_error("compressed depth header missing");
    }
    const cv::Mat encoded(
      1, static_cast<int>(msg.data.size() - 12), CV_8UC1, const_cast<uint8_t*>(msg.data.data() + 12));
    if (msg.format.rfind("16UC1", 0) == 0) {
      cv::Mat depth = cv::imdecode(encoded, cv::IMREAD_UNCHANGED);
      if (depth.empty() || depth.type() != CV_16UC1) {
        throw std::runtime_error("16UC1 depth decode failed");
      }
      return depth;
    }
    if (msg.format.rfind("32FC1", 0) == 0) {
      cv::Mat raw = cv::imdecode(encoded, cv::IMREAD_UNCHANGED);
      if (raw.empty()) {
        throw std::runtime_error("32FC1 depth decode failed");
      }
      cv::Mat depth(raw.size(), CV_16UC1);
      for (int row = 0; row < raw.rows; ++row) {
        for (int col = 0; col < raw.cols; ++col) {
          const uint16_t value = raw.at<uint16_t>(row, col);
          float meters = 0.0f;
          if (value != 0) {
            meters = static_cast<float>(value) / (1000.0f - static_cast<float>(value) * 0.001f);
          }
          depth.at<uint16_t>(row, col) = static_cast<uint16_t>(std::min(meters * 1000.0f, 65535.0f));
        }
      }
      return depth;
    }
    throw std::runtime_error("unsupported compressed depth format: " + msg.format);
  }

  std::string current_map_folder() const {
    return expand_user(get_parameter("map_folder").as_string());
  }

  void on_save_map(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (!slam_) {
      response->success = false;
      response->message = "SLAM is not enabled";
      return;
    }
    const std::string folder = current_map_folder();
    std::error_code error;
    std::filesystem::create_directories(folder, error);
    std::promise<std::pair<bool, std::string>> done;
    auto future = done.get_future();
    slam_->SaveMap(
      folder,
      [&done](bool success) {
        try {
          done.set_value({success, success ? "Map saved" : "SaveMap failed"});
        } catch (const std::future_error&) {
        }
      });
    if (future.wait_for(std::chrono::seconds(30)) != std::future_status::ready) {
      response->success = false;
      response->message = "SaveMap timed out";
      return;
    }
    const auto result = future.get();
    response->success = result.first;
    response->message = result.first ? "Map + initial_pose saved to " + folder : "Map save failed";
    if (result.first) {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      save_matrix(folder + "/initial_pose.json", initial_pose_);
      RCLCPP_INFO(get_logger(), "Initial pose saved to %s/initial_pose.json", folder.c_str());
    }
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }

  void on_reset(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (localization_in_progress_) {
      response->success = false;
      response->message = "Localization in progress";
      return;
    }
    stop_tracking();
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      slam_.reset();
      odom_.reset();
    }
    publish_empty_slam_path();
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      imu_buffer_.clear();
    }
    {
      std::lock_guard<std::mutex> lock(accel_mutex_);
      pending_accels_.clear();
    }
    last_registered_imu_ns_ = 0;
    last_tracked_image_ns_ = 0;
    frame_count_ = 0;
    has_previous_pose_ = false;
    relocalized_ = false;
    localization_attempted_ = false;
    tracking_lost_ = false;
    images_started_ = false;
    infra1_info_.reset();
    infra2_info_.reset();
    if (stereo_images_) {
      start_vio_info();
    } else {
      start_rgbd_info();
    }
    response->success = true;
    response->message = "Tracker reset";
  }

  void stop_tracking() {
    stereo_sync_.reset();
    stereo_compressed_sync_.reset();
    rgbd_sync_.reset();
    rgbd_compressed_sync_.reset();
    left_sub_.reset();
    right_sub_.reset();
    left_compressed_sub_.reset();
    right_compressed_sub_.reset();
    color_sub_.reset();
    depth_sub_.reset();
    color_compressed_sub_.reset();
    depth_compressed_sub_.reset();
    accel_sub_.reset();
    gyro_sub_.reset();
    camera_info_sub_.reset();
    infra1_info_sub_.reset();
    infra2_info_sub_.reset();
    if (vio_init_timer_) {
      vio_init_timer_->cancel();
    }
    if (tf_timer_) {
      tf_timer_->cancel();
    }
  }

  void on_initial_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    const auto& q = msg->pose.pose.orientation;
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    const double yaw = std::atan2(siny_cosp, cosy_cosp);
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      initial_pose_ = planar_pose(msg->pose.pose.position.x, msg->pose.pose.position.y, yaw);
      initial_pose_from_topic_ = true;
    }
    RCLCPP_INFO(
      get_logger(), "Initial pose set to x=%.2f y=%.2f yaw=%.2f", msg->pose.pose.position.x,
      msg->pose.pose.position.y, yaw);
    if (!slam_ || !directory_has_entries(current_map_folder())) {
      return;
    }
    relocalized_ = false;
    request_localization(false);
  }

  void on_localize(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    const auto result = request_localization(true);
    response->success = result.first;
    response->message = result.second;
  }

  std::pair<bool, std::string> request_localization(bool wait_for_result) {
    if (!slam_) {
      return {false, "SLAM is not enabled"};
    }
    if (localization_in_progress_.exchange(true)) {
      return {false, "Localization already in progress"};
    }
    const std::string folder = current_map_folder();
    if (!directory_has_entries(folder)) {
      localization_in_progress_ = false;
      return {false, "Map folder is empty"};
    }
    int64_t timestamp = 0;
    {
      std::lock_guard<std::mutex> lock(image_mutex_);
      localize_images_ = last_images_;
      timestamp = last_image_timestamp_ns_;
    }
    if (localize_images_.empty()) {
      localization_in_progress_ = false;
      return {false, "No image available yet"};
    }
    load_saved_initial_pose();
    std::vector<cuvslam::Image> cu_images;
    for (size_t i = 0; i < localize_images_.size(); ++i) {
      cu_images.push_back(make_image(localize_images_[i], timestamp, static_cast<int32_t>(i)));
    }
    Mat4 initial;
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      initial = initial_pose_;
    }
    const cuvslam::Pose guess = rig_pose_from_base(initial);
    const double ros_yaw = std::atan2(initial.m[4], initial.m[0]);
    cuvslam::Slam::LocalizationSettings settings;
    settings.horizontal_search_radius = static_cast<float>(get_parameter("localize_horizontal_radius").as_double());
    settings.vertical_search_radius = static_cast<float>(get_parameter("localize_vertical_radius").as_double());
    settings.horizontal_step = static_cast<float>(get_parameter("localize_horizontal_step").as_double());
    settings.vertical_step = static_cast<float>(get_parameter("localize_vertical_step").as_double());
    settings.angular_step_rads =
      static_cast<float>(get_parameter("localize_angular_step_deg").as_double() * M_PI / 180.0);

    auto done = std::make_shared<std::promise<std::pair<bool, std::string>>>();
    auto future = done->get_future();
    RCLCPP_INFO(
      get_logger(), "Attempting localization in saved map: %s, ROS guess x=%.2f y=%.2f yaw=%.2f",
      folder.c_str(), initial.m[3], initial.m[7], ros_yaw);
    RCLCPP_INFO(
      get_logger(), "Localization rig guess [%.2f, %.2f, %.2f]", guess.translation[0], guess.translation[1],
      guess.translation[2]);
    try {
      slam_->LocalizeInMap(
        folder, timestamp, guess, cu_images, settings, [] {},
        [this, done, folder](const cuvslam::Result<cuvslam::Pose>& result) {
          std::pair<bool, std::string> outcome{false, "Localization failed"};
          if (result.data) {
            const Mat4 map_from_base = base_pose_from_rig(*result.data);
            RCLCPP_INFO(
              get_logger(), "Relocalization SUCCESS! Position: [%.2f, %.2f, %.2f]", map_from_base.m[3],
              map_from_base.m[7], map_from_base.m[11]);
            Mat4 loaded;
            const bool loaded_ok = load_matrix(folder + "/initial_pose.json", loaded);
            {
              std::lock_guard<std::mutex> lock(pose_mutex_);
              if (initial_pose_from_topic_) {
                initial_pose_ = identity();
              } else if (loaded_ok) {
                initial_pose_ = loaded;
              }
            }
            relocalized_ = true;
            outcome = {true, "Relocalization successful!"};
          } else {
            const std::string message(result.error_message);
            outcome = {false, message.empty() ? "Localization failed" : message};
            RCLCPP_WARN(get_logger(), "Relocalization failed: %s", outcome.second.c_str());
          }
          localization_in_progress_ = false;
          try {
            done->set_value(outcome);
          } catch (const std::future_error&) {
          }
        });
    } catch (const std::exception& ex) {
      localization_in_progress_ = false;
      return {false, ex.what()};
    }
    if (!wait_for_result) {
      return {true, "Localization started"};
    }
    if (future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
      return {false, "Relocalization failed or timed out"};
    }
    return future.get();
  }

  void load_saved_initial_pose() {
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      if (initial_pose_from_topic_) {
        return;
      }
    }
    Mat4 loaded;
    if (!load_matrix(current_map_folder() + "/initial_pose.json", loaded)) {
      return;
    }
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!initial_pose_from_topic_) {
      initial_pose_ = loaded;
    }
  }

  void maybe_auto_localize() {
    if (!enable_slam_ || !get_parameter("auto_localize").as_bool() || relocalized_ || localization_in_progress_ ||
        !slam_) {
      return;
    }
    if (!directory_has_entries(current_map_folder())) {
      return;
    }
    const int64_t since_warmup = frame_count_ - warmup_frames_;
    const int64_t retry = get_parameter("localize_retry_frames").as_int();
    if (localization_attempted_ && (since_warmup <= 0 || retry <= 0 || since_warmup % retry != 0)) {
      return;
    }
    localization_attempted_ = true;
    request_localization(false);
  }

  using ImagePolicy = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::Image, sensor_msgs::msg::Image>;
  using CompressedPolicy = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::CompressedImage, sensor_msgs::msg::CompressedImage>;
  using StereoPolicy = ImagePolicy;

  bool stereo_mode_{false};
  bool vio_mode_{false};
  bool stereo_images_{false};
  bool publish_tf_{true};
  bool provide_odom_frame_{true};
  bool enable_slam_{false};
  bool use_compressed_{true};
  bool reliable_qos_{false};
  bool images_started_{false};
  bool has_previous_pose_{false};
  bool relocalized_{false};
  bool initial_pose_from_topic_{false};
  bool tracking_lost_{false};
  bool localization_attempted_{false};
  int64_t warmup_frames_{30};
  int64_t frame_count_{0};
  int tf_attempts_{0};
  int vio_tf_attempts_{0};
  bool have_acc_bias_{false};
  float acc_bias_[3]{0.f, 0.f, 0.f};
  int64_t last_registered_imu_ns_{0};
  int64_t last_tracked_image_ns_{0};
  int64_t last_image_timestamp_ns_{0};
  int64_t previous_pose_ns_{0};
  double previous_position_[3]{0.0, 0.0, 0.0};
  std::atomic<bool> localization_in_progress_{false};

  std::string odometry_mode_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  Mat4 initial_pose_{identity()};
  Mat4 base_from_camera_{identity()};

  std::mutex state_mutex_;
  std::mutex imu_mutex_;
  std::mutex accel_mutex_;
  std::mutex pose_mutex_;
  std::mutex image_mutex_;
  std::deque<ImuSample> imu_buffer_;
  std::deque<sensor_msgs::msg::Imu::SharedPtr> pending_accels_;
  std::deque<builtin_interfaces::msg::Time> own_fallback_stamps_;
  std::vector<cv::Mat> last_images_;
  std::vector<cv::Mat> localize_images_;

  std::unique_ptr<cuvslam::Odometry> odom_;
  std::unique_ptr<cuvslam::Slam> slam_;
  sensor_msgs::msg::CameraInfo::SharedPtr infra1_info_;
  sensor_msgs::msg::CameraInfo::SharedPtr infra2_info_;

  rclcpp::CallbackGroup::SharedPtr tracker_group_;
  rclcpp::CallbackGroup::SharedPtr imu_group_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr slam_path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr keyframe_pub_;
  std::unordered_map<int64_t, std::array<double, 3>> published_slam_positions_;
  int64_t last_logged_metrics_ns_{0};
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr infra1_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr infra2_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr accel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gyro_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_map_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr localize_srv_;
  rclcpp::TimerBase::SharedPtr vio_init_timer_;
  rclcpp::TimerBase::SharedPtr tf_timer_;

  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> left_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> right_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::CompressedImage>> left_compressed_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::CompressedImage>> right_compressed_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> color_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> depth_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::CompressedImage>> color_compressed_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::CompressedImage>> depth_compressed_sub_;
  std::shared_ptr<message_filters::Synchronizer<StereoPolicy>> stereo_sync_;
  std::shared_ptr<message_filters::Synchronizer<CompressedPolicy>> stereo_compressed_sync_;
  std::shared_ptr<message_filters::Synchronizer<ImagePolicy>> rgbd_sync_;
  std::shared_ptr<message_filters::Synchronizer<CompressedPolicy>> rgbd_compressed_sync_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CuvslamNode>();
  node->start();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
