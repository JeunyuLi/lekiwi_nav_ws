#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <nvblox/core/color.h>
#include <nvblox/core/indexing.h>
#include <nvblox/core/types.h>
#include <nvblox/mapper/mapper.h>
#include <nvblox/sensors/camera.h>
#include <nvblox/sensors/image.h>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <message_filters/subscriber.hpp>
#include <message_filters/sync_policies/approximate_time.hpp>
#include <message_filters/synchronizer.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace {

constexpr int kVoxelsPerSide = 8;
constexpr int kMaxTriangles = 500000;
constexpr int kMaxEsdfPoints = 500000;
// One full mesh is split across markers. The RViz Marker display depth must
// stay at least this large, or the earlier markers in a burst are dropped.
constexpr int kLiveMeshQosDepth = 64;
constexpr size_t kLiveMeshMarkerBytes = 32U * 1024U * 1024U;
constexpr float kEsdfUnknownDistance = 100.0f;
constexpr int64_t kKeyframeImageSlopNs = 50000000LL;
constexpr int64_t kImageQueueNs = 3000000000LL;
constexpr double kKeyframePendingSec = 3.0;

nvblox::Transform poseToTransform(
    double x, double y, double z, double qx, double qy, double qz, double qw) {
  nvblox::Transform transform = nvblox::Transform::Identity();
  transform.linear() <<
      1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw),
      2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw),
      2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy);
  transform.translation() << static_cast<float>(x), static_cast<float>(y), static_cast<float>(z);
  return transform;
}

nvblox::Transform groundConstrainPose(const nvblox::Transform& pose) {
  const nvblox::Vector3f forward = pose.linear().col(0);
  const float yaw = std::atan2(forward.y(), forward.x());
  const float cy = std::cos(yaw);
  const float sy = std::sin(yaw);
  nvblox::Transform grounded = nvblox::Transform::Identity();
  grounded.linear() << cy, -sy, 0.0f, sy, cy, 0.0f, 0.0f, 0.0f, 1.0f;
  grounded.translation() << pose.translation().x(), pose.translation().y(), 0.0f;
  return grounded;
}

nvblox::Transform transformFromPose(const geometry_msgs::msg::Pose& pose) {
  return poseToTransform(
      pose.position.x, pose.position.y, pose.position.z, pose.orientation.x, pose.orientation.y,
      pose.orientation.z, pose.orientation.w);
}

bool poseChangedEnough(
    const nvblox::Transform& a, const nvblox::Transform& b, float distance_threshold,
    float angle_threshold) {
  const float translation = (a.translation() - b.translation()).norm();
  if (translation >= distance_threshold) {
    return true;
  }
  const nvblox::Matrix3f relative = a.linear().transpose() * b.linear();
  const float cosine = std::clamp((relative.trace() - 1.0f) / 2.0f, -1.0f, 1.0f);
  return std::acos(cosine) >= angle_threshold;
}

std::string expandUser(const std::string& path) {
  if (path.empty() || path[0] != '~') {
    return path;
  }
  const char* home = std::getenv("HOME");
  if (home == nullptr) {
    return path;
  }
  if (path.size() == 1) {
    return home;
  }
  if (path[1] == '/') {
    return std::string(home) + path.substr(1);
  }
  return path;
}

struct MapExtent {
  int x_voxels{0};
  int y_voxels{0};
  float x_min_m{0.0f};
  float y_min_m{0.0f};
  float voxel_size{0.0f};
  int num_blocks{0};
};

std::optional<MapExtent> mapExtent(const nvblox::TsdfLayer& layer, int max_grid_voxels) {
  const std::vector<nvblox::Index3D> blocks = layer.getAllBlockIndices();
  if (blocks.empty()) {
    return std::nullopt;
  }
  nvblox::Index3D minimum = blocks.front();
  nvblox::Index3D maximum = blocks.front();
  for (const nvblox::Index3D& index : blocks) {
    minimum = minimum.cwiseMin(index);
    maximum = maximum.cwiseMax(index);
  }
  MapExtent extent;
  extent.num_blocks = static_cast<int>(blocks.size());
  extent.voxel_size = layer.voxel_size();
  extent.x_voxels = (maximum.x() - minimum.x() + 1) * kVoxelsPerSide;
  extent.y_voxels = (maximum.y() - minimum.y() + 1) * kVoxelsPerSide;
  if (extent.x_voxels <= 0 || extent.y_voxels <= 0 || extent.x_voxels > max_grid_voxels ||
      extent.y_voxels > max_grid_voxels) {
    return std::nullopt;
  }
  extent.x_min_m = (static_cast<float>(minimum.x()) * kVoxelsPerSide + 0.5f) * extent.voxel_size;
  extent.y_min_m = (static_cast<float>(minimum.y()) * kVoxelsPerSide + 0.5f) * extent.voxel_size;
  return extent;
}

std::vector<nvblox::Vector3f> slicePoints(const MapExtent& extent, float height) {
  std::vector<nvblox::Vector3f> points;
  points.reserve(static_cast<size_t>(extent.x_voxels) * extent.y_voxels);
  for (int ix = 0; ix < extent.x_voxels; ++ix) {
    for (int iy = 0; iy < extent.y_voxels; ++iy) {
      points.emplace_back(
          extent.x_min_m + static_cast<float>(ix) * extent.voxel_size,
          extent.y_min_m + static_cast<float>(iy) * extent.voxel_size, height);
    }
  }
  return points;
}

int queryIndex(int ix, int iy, int y_voxels) { return ix * y_voxels + iy; }

struct StoredGrid {
  int x0{0};
  int y0{0};
  int x_voxels{0};
  int y_voxels{0};
  float voxel_size{0.0f};
  std::vector<int8_t> data;

  void clear() {
    x0 = 0;
    y0 = 0;
    x_voxels = 0;
    y_voxels = 0;
    voxel_size = 0.0f;
    data.clear();
  }

  MapExtent extent() const {
    MapExtent result;
    result.x_voxels = x_voxels;
    result.y_voxels = y_voxels;
    result.voxel_size = voxel_size;
    result.x_min_m = (static_cast<float>(x0) + 0.5f) * voxel_size;
    result.y_min_m = (static_cast<float>(y0) + 0.5f) * voxel_size;
    return result;
  }
};

struct VoxelRect {
  int x0{0};
  int y0{0};
  int x_voxels{0};
  int y_voxels{0};
  float voxel_size{0.05f};

  bool contains(float x, float y) const {
    const int ix = static_cast<int>(std::floor(x / voxel_size));
    const int iy = static_cast<int>(std::floor(y / voxel_size));
    return ix >= x0 && ix < x0 + x_voxels && iy >= y0 && iy < y0 + y_voxels;
  }

  MapExtent extent() const {
    MapExtent result;
    result.x_voxels = x_voxels;
    result.y_voxels = y_voxels;
    result.voxel_size = voxel_size;
    result.x_min_m = (static_cast<float>(x0) + 0.5f) * voxel_size;
    result.y_min_m = (static_cast<float>(y0) + 0.5f) * voxel_size;
    return result;
  }
};

struct MeshBlockId {
  int x{0};
  int y{0};
  int z{0};

  bool operator<(const MeshBlockId& other) const {
    if (x != other.x) {
      return x < other.x;
    }
    if (y != other.y) {
      return y < other.y;
    }
    return z < other.z;
  }
};

void relocateGrid(StoredGrid* grid, int new_x0, int new_y0, int new_width, int new_height) {
  std::vector<int8_t> next(static_cast<size_t>(new_width) * new_height, -1);
  for (int iy = 0; iy < grid->y_voxels; ++iy) {
    for (int ix = 0; ix < grid->x_voxels; ++ix) {
      const int nx = grid->x0 + ix - new_x0;
      const int ny = grid->y0 + iy - new_y0;
      next[static_cast<size_t>(ny) * new_width + nx] =
          grid->data[static_cast<size_t>(iy) * grid->x_voxels + ix];
    }
  }
  grid->data.swap(next);
  grid->x0 = new_x0;
  grid->y0 = new_y0;
  grid->x_voxels = new_width;
  grid->y_voxels = new_height;
}


template <typename Voxel>
void queryLayerVoxels(
    const nvblox::VoxelBlockLayer<Voxel>& layer, const std::vector<nvblox::Vector3f>& points,
    std::vector<Voxel>* voxels, std::vector<bool>* success) {
  voxels->resize(points.size());
  success->assign(points.size(), false);
  std::map<MeshBlockId, std::vector<Voxel>> blocks;
  const float block_size = layer.block_size();
  const bool device = layer.memory_type() == nvblox::MemoryType::kDevice;
  for (size_t index = 0; index < points.size(); ++index) {
    nvblox::Index3D block_index;
    nvblox::Index3D voxel_index;
    nvblox::getBlockAndVoxelIndexFromPositionInLayer(
        block_size, points[index], &block_index, &voxel_index);
    const MeshBlockId key{block_index.x(), block_index.y(), block_index.z()};
    auto found = blocks.find(key);
    if (found == blocks.end()) {
      std::vector<Voxel> copied;
      const auto block = layer.getBlockAtIndex(block_index);
      const Voxel* raw = block ? &block.get()->voxels[0][0][0] : nullptr;
      if (raw != nullptr) {
        copied.resize(static_cast<size_t>(kVoxelsPerSide) * kVoxelsPerSide * kVoxelsPerSide);
        const size_t bytes = copied.size() * sizeof(Voxel);
        if (device) {
          if (cudaMemcpy(copied.data(), raw, bytes, cudaMemcpyDeviceToHost) != cudaSuccess) {
            copied.clear();
          }
        } else {
          for (size_t voxel = 0; voxel < copied.size(); ++voxel) {
            copied[voxel] = raw[voxel];
          }
        }
      }
      found = blocks.emplace(key, std::move(copied)).first;
    }
    if (found->second.empty()) {
      continue;
    }
    const size_t flat = (static_cast<size_t>(voxel_index.x()) * kVoxelsPerSide + voxel_index.y()) *
                            kVoxelsPerSide +
                        voxel_index.z();
    (*voxels)[index] = found->second[flat];
    (*success)[index] = true;
  }
}

nav_msgs::msg::OccupancyGrid makeGrid(
    const std_msgs::msg::Header& header, const MapExtent& extent,
    const std::vector<int8_t>& data) {
  nav_msgs::msg::OccupancyGrid grid;
  grid.header = header;
  grid.info.resolution = extent.voxel_size;
  grid.info.width = extent.x_voxels;
  grid.info.height = extent.y_voxels;
  grid.info.origin.position.x = extent.x_min_m - extent.voxel_size * 0.5f;
  grid.info.origin.position.y = extent.y_min_m - extent.voxel_size * 0.5f;
  grid.info.origin.orientation.w = 1.0;
  grid.data = data;
  return grid;
}

}  // namespace

class NvbloxNode : public rclcpp::Node {
 public:
  NvbloxNode() : Node("nvblox_node") {
    voxel_size_ = declare_parameter<double>("voxel_size", 0.05);
    max_distance_ = declare_parameter<double>("max_integration_distance", 5.0);
    slice_height_ = declare_parameter<double>("slice_height", 0.1);
    declare_parameter<double>("slice_thickness", 0.3);
    occupancy_threshold_ = declare_parameter<double>("occupancy_threshold", -0.01);
    free_threshold_ = declare_parameter<double>("free_threshold", 0.01);
    grid_rate_ = declare_parameter<double>("grid_publish_rate", 1.0);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    declare_parameter<std::string>("depth_topic", "/camera/depth/image_raw");
    declare_parameter<std::string>("color_topic", "/camera/color/image_raw");
    declare_parameter<std::string>("depth_info_topic", "/camera/depth/camera_info");
    declare_parameter<std::string>("color_info_topic", "/camera/color/camera_info");
    camera_optical_frame_ =
        declare_parameter<std::string>("camera_optical_frame", "camera_color_optical_frame");
    declare_parameter<std::string>("odom_topic", "/visual_odom");
    reliable_qos_ = declare_parameter<bool>("reliable_qos", true);
    declare_parameter<std::string>("save_dir", "~/maps");
    declare_parameter<std::string>("save_name", "nvblox_map");
    integrate_color_ = declare_parameter<bool>("integrate_color", true);
    publish_occupancy_grid_ = declare_parameter<bool>("publish_occupancy_grid", true);
    publish_esdf_ = declare_parameter<bool>("publish_esdf", true);
    publish_color_mesh_ = declare_parameter<bool>("publish_color_mesh", true);
    mesh_rate_ = declare_parameter<double>("mesh_publish_rate", 0.5);
    esdf_rate_ = declare_parameter<double>("esdf_publish_rate", 1.0);
    esdf_min_height_ = declare_parameter<double>("esdf_slice_min_height", -0.1);
    esdf_max_height_ = declare_parameter<double>("esdf_slice_max_height", 1.5);
    esdf_num_heights_ = declare_parameter<int>("esdf_slice_num_heights", 5);
    esdf_distance_threshold_ = declare_parameter<double>("esdf_distance_threshold", 2.0);
    declare_parameter<std::string>("load_map", "");
    keyframe_distance_ = declare_parameter<double>("keyframe_distance", 0.05);
    keyframe_angle_ = declare_parameter<double>("keyframe_angle", 0.052);
    stationary_window_ = declare_parameter<int>("stationary_window", 90);
    stationary_enter_distance_ = declare_parameter<double>("stationary_enter_distance", 0.02);
    stationary_exit_distance_ = declare_parameter<double>("stationary_exit_distance", 0.15);
    motion_confirm_frames_ = declare_parameter<int>("motion_confirm_frames", 15);
    esdf_obstacle_distance_ = declare_parameter<double>("esdf_obstacle_distance", 0.15);
    observed_weight_threshold_ = declare_parameter<double>("observed_weight_threshold", 0.5);
    ground_constrain_ = declare_parameter<bool>("ground_constrain", true);
    cache_frames_for_loop_rebuild_ =
        declare_parameter<bool>("cache_frames_for_loop_rebuild", false);
    keyframe_topic_ = declare_parameter<std::string>("keyframe_topic", "/visual_keyframe");
    integrate_on_keyframe_ = declare_parameter<bool>("integrate_on_keyframe", false);
    if (integrate_on_keyframe_ && !cache_frames_for_loop_rebuild_) {
      RCLCPP_WARN(
          get_logger(),
          "integrate_on_keyframe requires cache_frames_for_loop_rebuild; using /visual_odom");
      integrate_on_keyframe_ = false;
    }
    max_grid_voxels_ = declare_parameter<int>("max_grid_voxels", 8000);
    if (max_grid_voxels_ < 1) {
      max_grid_voxels_ = 1;
    }

    const float max_distance = static_cast<float>(max_distance_);
    mapper_ = std::make_unique<nvblox::Mapper>(static_cast<float>(voxel_size_));
    mapper_->tsdf_integrator().max_integration_distance_m(max_distance);
    mapper_->color_integrator().max_integration_distance_m(max_distance);
    RCLCPP_INFO(get_logger(), "nvblox Mapper created (TSDF mode)");
    RCLCPP_INFO(
        get_logger(), "Publish occupancy_grid=%s esdf=%s color_mesh=%s",
        publish_occupancy_grid_ ? "true" : "false", publish_esdf_ ? "true" : "false",
        publish_color_mesh_ ? "true" : "false");

    const std::string load_map = get_parameter("load_map").as_string();
    if (!load_map.empty()) {
      if (std::filesystem::is_regular_file(load_map)) {
        try {
          mapper_->loadMap(load_map);
          frame_count_ = 1;
          RCLCPP_INFO(get_logger(), "Loaded nvblox map: %s", load_map.c_str());
        } catch (const std::exception& error) {
          RCLCPP_ERROR(get_logger(), "Failed to load nvblox map: %s", error.what());
        }
      } else {
        RCLCPP_WARN(get_logger(), "Nvblox map file not found: %s", load_map.c_str());
      }
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    const auto image_qos = rclcpp::QoS(rclcpp::KeepLast(5))
                               .reliability(
                                   reliable_qos_ ? rclcpp::ReliabilityPolicy::Reliable
                                                 : rclcpp::ReliabilityPolicy::BestEffort);
    const std::string odom_topic = get_parameter("odom_topic").as_string();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, 10, std::bind(&NvbloxNode::onOdom, this, std::placeholders::_1));
    depth_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        get_parameter("depth_info_topic").as_string(), image_qos,
        std::bind(&NvbloxNode::onDepthInfo, this, std::placeholders::_1));
    color_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        get_parameter("color_info_topic").as_string(), image_qos,
        std::bind(&NvbloxNode::onColorInfo, this, std::placeholders::_1));

    depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
        this, get_parameter("depth_topic").as_string(), image_qos.get_rmw_qos_profile());
    color_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
        this, get_parameter("color_topic").as_string(), image_qos.get_rmw_qos_profile());
    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(10), *depth_sub_, *color_sub_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.05));
    sync_->registerCallback(std::bind(&NvbloxNode::onImages, this, std::placeholders::_1,
                                      std::placeholders::_2));

    const std::string occupancy_grid_topic =
        declare_parameter<std::string>("occupancy_grid_topic", "/nvblox/occupancy_grid");
    const bool occupancy_grid_transient_local =
        declare_parameter<bool>("occupancy_grid_transient_local", false);
    const auto grid_qos =
        occupancy_grid_transient_local
            ? rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local()
            : rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(occupancy_grid_topic, grid_qos);
    mesh_pub_ = create_publisher<visualization_msgs::msg::Marker>(
        "/nvblox/color_mesh", rclcpp::QoS(rclcpp::KeepLast(kLiveMeshQosDepth)).reliable());
    {
      visualization_msgs::msg::Marker clear_mesh;
      clear_mesh.header.frame_id = map_frame_;
      clear_mesh.ns = "nvblox_mesh";
      clear_mesh.action = visualization_msgs::msg::Marker::DELETEALL;
      mesh_pub_->publish(clear_mesh);
    }
    if (cache_frames_for_loop_rebuild_) {
      slam_path_sub_ = create_subscription<nav_msgs::msg::Path>(
          "/visual_slam_path", rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
          std::bind(&NvbloxNode::onSlamPath, this, std::placeholders::_1));
      keyframe_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
          keyframe_topic_, rclcpp::QoS(rclcpp::KeepLast(100)).reliable(),
          std::bind(&NvbloxNode::onKeyframe, this, std::placeholders::_1));
      RCLCPP_INFO(
          get_logger(),
          "Caching %s images; /nvblox/rebuild_map republishes from /visual_slam_path",
          keyframe_topic_.c_str());
    }
    esdf_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/nvblox/esdf_pointcloud", 1);
    esdf_costmap_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/nvblox/esdf_costmap", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/nvblox/map_status", 10);

    save_srv_ = create_service<std_srvs::srv::Trigger>(
        "/nvblox/save_map",
        std::bind(&NvbloxNode::onSaveMap, this, std::placeholders::_1, std::placeholders::_2));
    rebuild_srv_ = create_service<std_srvs::srv::Trigger>(
        "/nvblox/rebuild_map",
        std::bind(&NvbloxNode::onRebuildMap, this, std::placeholders::_1, std::placeholders::_2));
    clear_srv_ = create_service<std_srvs::srv::Trigger>(
        "/nvblox/clear_map",
        std::bind(&NvbloxNode::onClearMap, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
        get_logger(),
        "Nvblox mapper initialized: voxel=%.3fm, max_dist=%.3fm, slice_height=%.3fm, "
        "max_grid=%d cells (%.1fm)",
        voxel_size_, max_distance_, slice_height_, max_grid_voxels_,
        static_cast<double>(max_grid_voxels_) * voxel_size_);
    RCLCPP_INFO(
        get_logger(), "Ground constrain %s", ground_constrain_ ? "enabled" : "disabled");
    RCLCPP_INFO(
        get_logger(), "Online integration: %s",
        integrate_on_keyframe_ ? "keyframes" : "/visual_odom");
    worker_ = std::thread([this]() { runWorker(); });
  }

  ~NvbloxNode() override {
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      stop_ = true;
    }
    odom_cv_.notify_one();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

 private:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::Image, sensor_msgs::msg::Image>;

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      odom_history_.push_back(msg);
      while (odom_history_.size() > 200) {
        odom_history_.pop_front();
      }
    }
    odom_cv_.notify_one();
  }

  void onSlamPath(const nav_msgs::msg::Path::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    slam_path_ = msg;
  }

  void onKeyframe(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      const int64_t stamp = stampNs(msg->header.stamp);
      if (keyframeStampKnown(stamp)) {
        return;
      }
      pending_keyframes_.push_back(
          PendingKeyframe{stamp, transformFromPose(msg->pose), std::chrono::steady_clock::now()});
      matchPendingKeyframes();
    }
    odom_cv_.notify_one();
  }

  bool keyframeStampKnown(int64_t stamp) const {
    for (const auto& cached : cached_keyframes_) {
      if (cached.stamp_ns == stamp) {
        return true;
      }
    }
    for (const auto& pending : pending_keyframes_) {
      if (pending.stamp_ns == stamp) {
        return true;
      }
    }
    return false;
  }

  void rememberSyncedImages(
      const sensor_msgs::msg::Image::ConstSharedPtr& depth,
      const sensor_msgs::msg::Image::ConstSharedPtr& color) {
    if (!cache_frames_for_loop_rebuild_) {
      return;
    }
    recent_images_.push_back(RecentImages{stampNs(depth->header.stamp), depth, color});
    const int64_t newest = recent_images_.back().stamp_ns;
    while (!recent_images_.empty() && newest - recent_images_.front().stamp_ns > kImageQueueNs) {
      recent_images_.pop_front();
    }
    matchPendingKeyframes();
  }

  void matchPendingKeyframes() {
    const auto now = std::chrono::steady_clock::now();
    std::deque<PendingKeyframe> still_pending;
    for (const auto& pending : pending_keyframes_) {
      bool have_image_at_or_after = false;
      for (const auto& image : recent_images_) {
        if (image.stamp_ns >= pending.stamp_ns) {
          have_image_at_or_after = true;
          break;
        }
      }
      const double waited = std::chrono::duration<double>(now - pending.arrived).count();
      if (!have_image_at_or_after && waited < kKeyframePendingSec) {
        still_pending.push_back(pending);
        continue;
      }
      const RecentImages* best = nullptr;
      int64_t best_gap = 0;
      for (const auto& image : recent_images_) {
        const int64_t gap = std::llabs(image.stamp_ns - pending.stamp_ns);
        if (best == nullptr || gap < best_gap) {
          best_gap = gap;
          best = &image;
        }
      }
      if (best != nullptr && best_gap <= kKeyframeImageSlopNs) {
        CachedKeyframe cached{pending.stamp_ns, pending.map_T_base, best->depth, best->color};
        cached_keyframes_.push_back(cached);
        if (integrate_on_keyframe_) {
          keyframe_integrate_queue_.push_back(cached);
        }
        continue;
      }
      RCLCPP_WARN(
          get_logger(), "Dropped keyframe at %ld ns: no depth/color within 0.05 s",
          static_cast<long>(pending.stamp_ns));
    }
    pending_keyframes_.swap(still_pending);
  }

  void onDepthInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (depth_camera_.has_value()) {
      return;
    }
    depth_camera_ = nvblox::Camera(
        static_cast<float>(msg->k[0]), static_cast<float>(msg->k[4]),
        static_cast<float>(msg->k[2]), static_cast<float>(msg->k[5]), msg->width, msg->height);
    RCLCPP_INFO(
        get_logger(), "Depth sensor: %ux%u, fx=%.1f, fy=%.1f", msg->width, msg->height, msg->k[0],
        msg->k[4]);
    noteCameraInfo();
  }

  void onColorInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (color_camera_.has_value()) {
      return;
    }
    color_camera_ = nvblox::Camera(
        static_cast<float>(msg->k[0]), static_cast<float>(msg->k[4]),
        static_cast<float>(msg->k[2]), static_cast<float>(msg->k[5]), msg->width, msg->height);
    RCLCPP_INFO(
        get_logger(), "Color sensor: %ux%u, fx=%.1f, fy=%.1f", msg->width, msg->height, msg->k[0],
        msg->k[4]);
    noteCameraInfo();
  }

  void noteCameraInfo() {
    if (depth_camera_.has_value() && color_camera_.has_value() && !camera_info_received_) {
      camera_info_received_ = true;
      RCLCPP_INFO(get_logger(), "Camera info received — ready to map");
    }
  }

  bool lookupBaseToCamera() {
    if (base_T_camera_.has_value()) {
      return true;
    }
    try {
      const auto stamped = tf_buffer_->lookupTransform(
          "base_link", camera_optical_frame_, tf2::TimePointZero, tf2::durationFromSec(0.5));
      const auto& translation = stamped.transform.translation;
      const auto& rotation = stamped.transform.rotation;
      base_T_camera_ = poseToTransform(
          translation.x, translation.y, translation.z, rotation.x, rotation.y, rotation.z,
          rotation.w);
      RCLCPP_INFO(
          get_logger(), "base_link → %s: t=[%.3f, %.3f, %.3f]", camera_optical_frame_.c_str(),
          translation.x, translation.y, translation.z);
      return true;
    } catch (const tf2::TransformException& error) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "TF lookup base→camera failed: %s", error.what());
      return false;
    }
  }

  static int64_t stampNs(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec);
  }

  nav_msgs::msg::Odometry::SharedPtr matchOdom(
      const builtin_interfaces::msg::Time& depth_stamp) const {
    const int64_t limit = stampNs(depth_stamp);
    nav_msgs::msg::Odometry::SharedPtr best;
    int64_t best_ns = -1;
    for (const auto& odom : odom_history_) {
      const int64_t ns = stampNs(odom->header.stamp);
      if (ns <= limit && ns >= best_ns) {
        best = odom;
        best_ns = ns;
      }
    }
    return best;
  }

  void onImages(
      const sensor_msgs::msg::Image::ConstSharedPtr& depth_msg,
      const sensor_msgs::msg::Image::ConstSharedPtr& color_msg) {
    {
      std::lock_guard<std::mutex> lock(camera_mutex_);
      if (!depth_camera_.has_value()) {
        return;
      }
    }
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      if (!integrate_on_keyframe_) {
        while (pending_images_.size() >= 2) {
          pending_images_.pop_front();
        }
        pending_images_.push_back(
            PendingImages{depth_msg, color_msg, std::chrono::steady_clock::now()});
      }
      rememberSyncedImages(depth_msg, color_msg);
    }
    odom_cv_.notify_one();
  }

  void runWorker() {
    while (true) {
      std::optional<PendingImages> frame;
      nav_msgs::msg::Odometry::SharedPtr odom;
      std::optional<CachedKeyframe> keyframe;
      bool idle = false;
      {
        std::unique_lock<std::mutex> lock(odom_mutex_);
        const auto now_steady = std::chrono::steady_clock::now();
        if (stop_) {
          return;
        }
        if (cache_frames_for_loop_rebuild_) {
          matchPendingKeyframes();
        }
        if (integrate_on_keyframe_) {
          if (keyframe_integrate_queue_.empty()) {
            idle = true;
          } else if (!base_T_camera_.has_value()) {
            lock.unlock();
            lookupBaseToCamera();
            continue;
          } else {
            keyframe = keyframe_integrate_queue_.front();
            keyframe_integrate_queue_.pop_front();
          }
        } else {
          while (pending_images_.size() > 1) {
            pending_images_.pop_front();
          }
          if (pending_images_.empty()) {
            idle = true;
          } else if (!base_T_camera_.has_value()) {
            lock.unlock();
            lookupBaseToCamera();
            continue;
          } else {
            odom = matchOdom(pending_images_.back().depth->header.stamp);
            if (odom) {
              frame = std::move(pending_images_.back());
              pending_images_.pop_back();
            } else if (
                std::chrono::duration<double>(now_steady - pending_images_.back().arrived).count() >=
                kOdomWaitSec) {
              pending_images_.pop_back();
              lock.unlock();
              RCLCPP_WARN_THROTTLE(
                  get_logger(), *get_clock(), 2000,
                  "Skipped a depth frame: no odom with stamp <= depth stamp within 100 ms");
              continue;
            } else {
              odom_cv_.wait_for(lock, std::chrono::milliseconds(10), [this]() { return stop_; });
              continue;
            }
          }
        }
      }
      if (keyframe.has_value()) {
        integrateKeyframe(*keyframe);
        publishOneIfDue();
        continue;
      }
      if (frame.has_value()) {
        integrateFrame(frame->depth, frame->color, odom);
        continue;
      }
      if (idle && !publishOneIfDue()) {
        std::unique_lock<std::mutex> lock(odom_mutex_);
        odom_cv_.wait_for(lock, std::chrono::milliseconds(10), [this]() {
          return stop_ || !pending_images_.empty() || !keyframe_integrate_queue_.empty();
        });
      }
    }
  }

  bool periodElapsed(
      const std::chrono::steady_clock::time_point& last, double rate_hz,
      const std::chrono::steady_clock::time_point& now_steady) const {
    return rate_hz > 0.0 &&
           now_steady - last >= std::chrono::duration<double>(1.0 / rate_hz);
  }

  bool publishOneIfDue() {
    {
      std::lock_guard<std::mutex> lock(mapper_mutex_);
      if (frame_count_ < 1) {
        return false;
      }
    }
    const auto now_steady = std::chrono::steady_clock::now();
    if (publish_esdf_ && periodElapsed(last_esdf_pub_, esdf_rate_, now_steady)) {
      publishEsdf();
      last_esdf_pub_ = std::chrono::steady_clock::now();
      return true;
    }
    if (publish_occupancy_grid_ && periodElapsed(last_grid_pub_, grid_rate_, now_steady)) {
      publishOccupancyGrid();
      last_grid_pub_ = std::chrono::steady_clock::now();
      return true;
    }
    if (publish_color_mesh_ && periodElapsed(last_mesh_pub_, mesh_rate_, now_steady)) {
      bool publish_mesh = !integrate_on_keyframe_;
      if (integrate_on_keyframe_) {
        std::lock_guard<std::mutex> lock(mapper_mutex_);
        publish_mesh = mesh_dirty_;
        if (publish_mesh) {
          mesh_dirty_ = false;
        }
      }
      if (publish_mesh) {
        publishColorMesh(false);
        last_mesh_pub_ = std::chrono::steady_clock::now();
        return true;
      }
    }
    return false;
  }

  bool integrateFrame(
      const sensor_msgs::msg::Image::ConstSharedPtr& depth_msg,
      const sensor_msgs::msg::Image::ConstSharedPtr& color_msg,
      const nav_msgs::msg::Odometry::SharedPtr& odom) {
    nvblox::Camera depth_camera;
    std::optional<nvblox::Camera> color_camera;
    {
      std::lock_guard<std::mutex> lock(camera_mutex_);
      if (!depth_camera_.has_value() || !base_T_camera_.has_value()) {
        return false;
      }
      depth_camera = *depth_camera_;
      color_camera = color_camera_;
    }
    const auto& position = odom->pose.pose.position;
    const auto& orientation = odom->pose.pose.orientation;
    const nvblox::Transform odom_pose = poseToTransform(
        position.x, position.y, position.z, orientation.x, orientation.y, orientation.z,
        orientation.w);
    const nvblox::Transform map_T_base =
        ground_constrain_ ? groundConstrainPose(odom_pose) : odom_pose;
    const nvblox::Transform map_T_camera = map_T_base * (*base_T_camera_);

    updateStationary(map_T_camera.translation());
    int integrated_frames = 0;
    {
      std::lock_guard<std::mutex> lock(mapper_mutex_);
      integrated_frames = frame_count_;
    }
    if (stationary_ && integrated_frames > 0) {
      return false;
    }
    if (last_integrated_pose_.has_value() &&
        !poseChangedEnough(
            *last_integrated_pose_, map_T_camera, static_cast<float>(keyframe_distance_),
            static_cast<float>(keyframe_angle_))) {
      return false;
    }

    try {
      nvblox::DepthImage depth_image = depthImageFromMessage(*depth_msg);
      {
      std::lock_guard<std::mutex> lock(mapper_mutex_);
      mapper_->integrateDepth(depth_image, map_T_camera, depth_camera);
      last_depth_stamp_ = depth_msg->header.stamp;
      if (colorIntegrationEnabled() && color_camera.has_value()) {
        if (const auto color_image = colorImageFromMessage(*color_msg)) {
          mapper_->integrateColor(*color_image, map_T_camera, *color_camera);
        }
      }
      last_integrated_pose_ = map_T_camera;
      ++frame_count_;
      if (frame_count_ == 1) {
        const nvblox::Vector3f camera_z = map_T_camera.linear().col(2);
        const nvblox::Vector3f camera_y = map_T_camera.linear().col(1);
        RCLCPP_INFO(
            get_logger(),
            "First frame map_T_camera: cam_Z(depth)=[%.3f,%.3f,%.3f] "
            "cam_Y(down)=[%.3f,%.3f,%.3f]",
            camera_z.x(), camera_z.y(), camera_z.z(), camera_y.x(), camera_y.y(), camera_y.z());
      }
    }
    return true;
    } catch (const std::exception& error) {
      RCLCPP_ERROR(get_logger(), "Frame integration error: %s", error.what());
      return false;
    }
  }

  struct CachedKeyframe;
  bool integrateKeyframe(const CachedKeyframe& frame) {
    nvblox::Camera depth_camera;
    std::optional<nvblox::Camera> color_camera;
    {
      std::lock_guard<std::mutex> lock(camera_mutex_);
      if (!depth_camera_.has_value() || !frame.depth) {
        return false;
      }
      depth_camera = *depth_camera_;
      color_camera = color_camera_;
    }
    if (!base_T_camera_.has_value()) {
      return false;
    }
    const nvblox::Transform base_T_camera = *base_T_camera_;
    nvblox::Transform map_T_base = frame.map_T_base;
    if (ground_constrain_) {
      map_T_base = groundConstrainPose(map_T_base);
    }
    const nvblox::Transform map_T_camera = map_T_base * base_T_camera;
    try {
      nvblox::DepthImage depth_image = depthImageFromMessage(*frame.depth);
      {
        std::lock_guard<std::mutex> lock(mapper_mutex_);
        mapper_->integrateDepth(depth_image, map_T_camera, depth_camera);
        last_depth_stamp_ = frame.depth->header.stamp;
        if (colorIntegrationEnabled() && color_camera.has_value() && frame.color) {
          if (const auto color_image = colorImageFromMessage(*frame.color)) {
            mapper_->integrateColor(*color_image, map_T_camera, *color_camera);
          }
        }
        last_integrated_pose_ = map_T_camera;
        ++frame_count_;
        mesh_dirty_ = true;
        if (frame_count_ == 1) {
          const nvblox::Vector3f camera_z = map_T_camera.linear().col(2);
          const nvblox::Vector3f camera_y = map_T_camera.linear().col(1);
          RCLCPP_INFO(
              get_logger(),
              "First frame map_T_camera: cam_Z(depth)=[%.3f,%.3f,%.3f] "
              "cam_Y(down)=[%.3f,%.3f,%.3f]",
              camera_z.x(), camera_z.y(), camera_z.z(), camera_y.x(), camera_y.y(), camera_y.z());
        }
      }
      return true;
    } catch (const std::exception& error) {
      RCLCPP_ERROR(get_logger(), "Keyframe integration error: %s", error.what());
      return false;
    }
  }

  void updateStationary(const nvblox::Vector3f& position) {
    pose_history_.push_back(position);
    if (static_cast<int>(pose_history_.size()) > stationary_window_) {
      pose_history_.erase(pose_history_.begin());
    }
    if (static_cast<int>(pose_history_.size()) < stationary_window_) {
      return;
    }
    nvblox::Vector3f minimum = pose_history_.front();
    nvblox::Vector3f maximum = pose_history_.front();
    for (const nvblox::Vector3f& point : pose_history_) {
      minimum = minimum.cwiseMin(point);
      maximum = maximum.cwiseMax(point);
    }
    const float spread = (maximum - minimum).maxCoeff();
    if (stationary_) {
      if (spread >= stationary_exit_distance_) {
        ++motion_confirm_count_;
        if (motion_confirm_count_ >= motion_confirm_frames_) {
          stationary_ = false;
          motion_confirm_count_ = 0;
          RCLCPP_INFO(get_logger(), "Motion confirmed (spread=%.4fm) — resuming", spread);
        }
      } else {
        motion_confirm_count_ = 0;
      }
    } else if (spread < stationary_enter_distance_) {
      stationary_ = true;
      motion_confirm_count_ = 0;
      RCLCPP_INFO(get_logger(), "Stationary (spread=%.4fm) — pausing integration", spread);
    }
  }

  nvblox::DepthImage depthImageFromMessage(const sensor_msgs::msg::Image& msg) const {
    const int rows = static_cast<int>(msg.height);
    const int cols = static_cast<int>(msg.width);
    std::vector<float> meters(static_cast<size_t>(rows) * cols, 0.0f);
    if (msg.encoding == "16UC1") {
      for (int row = 0; row < rows; ++row) {
        const uint8_t* source = msg.data.data() + static_cast<size_t>(row) * msg.step;
        for (int col = 0; col < cols; ++col) {
          uint16_t millimeters = 0;
          std::memcpy(&millimeters, source + static_cast<size_t>(col) * 2, sizeof(millimeters));
          const float depth = static_cast<float>(millimeters) * 0.001f;
          meters[static_cast<size_t>(row) * cols + col] = depth > 0.0f ? depth : 0.0f;
        }
      }
    } else if (msg.encoding == "32FC1") {
      for (int row = 0; row < rows; ++row) {
        const uint8_t* source = msg.data.data() + static_cast<size_t>(row) * msg.step;
        for (int col = 0; col < cols; ++col) {
          float depth = 0.0f;
          std::memcpy(&depth, source + static_cast<size_t>(col) * sizeof(float), sizeof(depth));
          meters[static_cast<size_t>(row) * cols + col] = depth > 0.0f ? depth : 0.0f;
        }
      }
    } else {
      throw std::runtime_error("Unsupported depth encoding: " + msg.encoding);
    }
    nvblox::DepthImage image(rows, cols, nvblox::MemoryType::kDevice);
    image.copyFrom(rows, cols, meters.data());
    return image;
  }

  std::optional<nvblox::ColorImage> colorImageFromMessage(const sensor_msgs::msg::Image& msg) {
    int channels = 0;
    bool swap_red_blue = false;
    if (msg.encoding == "rgb8") {
      channels = 3;
    } else if (msg.encoding == "bgr8") {
      channels = 3;
      swap_red_blue = true;
    } else if (msg.encoding == "rgba8") {
      channels = 4;
    } else if (msg.encoding == "bgra8") {
      channels = 4;
      swap_red_blue = true;
    } else {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000, "Unsupported color encoding: %s", msg.encoding.c_str());
      return std::nullopt;
    }
    const int rows = static_cast<int>(msg.height);
    const int cols = static_cast<int>(msg.width);
    std::vector<nvblox::Color> colors(static_cast<size_t>(rows) * cols);
    for (int row = 0; row < rows; ++row) {
      const uint8_t* source = msg.data.data() + static_cast<size_t>(row) * msg.step;
      for (int col = 0; col < cols; ++col) {
        const uint8_t* pixel = source + static_cast<size_t>(col) * channels;
        const uint8_t red = swap_red_blue ? pixel[2] : pixel[0];
        const uint8_t green = pixel[1];
        const uint8_t blue = swap_red_blue ? pixel[0] : pixel[2];
        colors[static_cast<size_t>(row) * cols + col] = nvblox::Color(red, green, blue);
      }
    }
    nvblox::ColorImage image(rows, cols, nvblox::MemoryType::kDevice);
    image.copyFrom(rows, cols, colors.data());
    return image;
  }

  std::optional<VoxelRect> prepareQuery(StoredGrid* grid) {
    if (frame_count_ < 1 || !last_integrated_pose_.has_value()) {
      return std::nullopt;
    }
    const float voxel_size = mapper_->tsdf_layer().voxel_size();
    if (!(voxel_size > 0.0f)) {
      return std::nullopt;
    }
    const nvblox::Vector3f center = last_integrated_pose_->translation();
    const float radius = static_cast<float>(max_distance_);
    int x_begin = static_cast<int>(std::floor((center.x() - radius) / voxel_size));
    int x_end = static_cast<int>(std::floor((center.x() + radius) / voxel_size));
    int y_begin = static_cast<int>(std::floor((center.y() - radius) / voxel_size));
    int y_end = static_cast<int>(std::floor((center.y() + radius) / voxel_size));
    int width = x_end - x_begin + 1;
    int height = y_end - y_begin + 1;
    if (grid->x_voxels == 0) {
      if (width > max_grid_voxels_ || height > max_grid_voxels_) {
        width = std::min(width, max_grid_voxels_);
        height = std::min(height, max_grid_voxels_);
        const int cx = static_cast<int>(std::floor(center.x() / voxel_size));
        const int cy = static_cast<int>(std::floor(center.y() / voxel_size));
        x_begin = cx - width / 2;
        y_begin = cy - height / 2;
        x_end = x_begin + width - 1;
        y_end = y_begin + height - 1;
      }
      grid->x0 = x_begin;
      grid->y0 = y_begin;
      grid->x_voxels = width;
      grid->y_voxels = height;
      grid->voxel_size = voxel_size;
      grid->data.assign(static_cast<size_t>(width) * height, -1);
    } else {
      const int new_x0 = std::min(grid->x0, x_begin);
      const int new_y0 = std::min(grid->y0, y_begin);
      const int new_x1 = std::max(grid->x0 + grid->x_voxels - 1, x_end);
      const int new_y1 = std::max(grid->y0 + grid->y_voxels - 1, y_end);
      const int new_width = new_x1 - new_x0 + 1;
      const int new_height = new_y1 - new_y0 + 1;
      if (new_width <= max_grid_voxels_ && new_height <= max_grid_voxels_ &&
          (new_x0 != grid->x0 || new_y0 != grid->y0 || new_width != grid->x_voxels ||
           new_height != grid->y_voxels)) {
        relocateGrid(grid, new_x0, new_y0, new_width, new_height);
        grid->voxel_size = voxel_size;
      } else if (new_width > max_grid_voxels_ || new_height > max_grid_voxels_) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Occupancy grid stopped at %dx%d; next extent %dx%d exceeds max_grid_voxels=%d",
            grid->x_voxels, grid->y_voxels, new_width, new_height, max_grid_voxels_);
      }
    }
    const int ix0 = std::max(grid->x0, x_begin);
    const int iy0 = std::max(grid->y0, y_begin);
    const int ix1 = std::min(grid->x0 + grid->x_voxels - 1, x_end);
    const int iy1 = std::min(grid->y0 + grid->y_voxels - 1, y_end);
    if (ix1 < ix0 || iy1 < iy0) {
      return std::nullopt;
    }
    VoxelRect rect;
    rect.x0 = ix0;
    rect.y0 = iy0;
    rect.x_voxels = ix1 - ix0 + 1;
    rect.y_voxels = iy1 - iy0 + 1;
    rect.voxel_size = voxel_size;
    return rect;
  }

  int storedIndex(const StoredGrid& grid, int global_x, int global_y) const {
    return (global_y - grid.y0) * grid.x_voxels + (global_x - grid.x0);
  }

  void publishOccupancyGrid() {
    std::lock_guard<std::mutex> lock(mapper_mutex_);
    if (frame_count_ == 0) {
      return;
    }
    try {
      const auto rect = prepareQuery(&occupancy_grid_);
      if (!rect.has_value()) {
        return;
      }
      const MapExtent local = rect->extent();
      const auto points = slicePoints(local, static_cast<float>(slice_height_));
      std::vector<nvblox::TsdfVoxel> voxels;
      std::vector<bool> success;
      queryLayerVoxels(mapper_->tsdf_layer(), points, &voxels, &success);

      int observed_count = 0;
      int occupied_count = 0;
      int free_count = 0;
      for (int ix = 0; ix < local.x_voxels; ++ix) {
        for (int iy = 0; iy < local.y_voxels; ++iy) {
          const int source = queryIndex(ix, iy, local.y_voxels);
          int8_t value = -1;
          if (source < static_cast<int>(success.size()) && success[source] &&
              voxels[source].weight > observed_weight_threshold_) {
            ++observed_count;
            if (voxels[source].distance < occupancy_threshold_) {
              value = 100;
              ++occupied_count;
            } else if (voxels[source].distance > free_threshold_) {
              value = 0;
              ++free_count;
            }
          }
          occupancy_grid_.data[storedIndex(occupancy_grid_, rect->x0 + ix, rect->y0 + iy)] = value;
        }
      }

      std_msgs::msg::Header header;
      header.stamp = last_depth_stamp_;
      header.frame_id = map_frame_;
      const MapExtent stored = occupancy_grid_.extent();
      grid_pub_->publish(makeGrid(header, stored, occupancy_grid_.data));

      std_msgs::msg::String status;
      status.data = "frames=" + std::to_string(frame_count_) + ", grid=" +
                    std::to_string(stored.x_voxels) + "x" + std::to_string(stored.y_voxels) +
                    ", observed=" + std::to_string(observed_count) +
                    ", occupied=" + std::to_string(occupied_count) +
                    ", free=" + std::to_string(free_count);
      status_pub_->publish(status);
    } catch (const std::exception& error) {
      RCLCPP_ERROR(get_logger(), "Occupancy grid generation error: %s", error.what());
    }
  }

  int meshMarkerId(const nvblox::Index3D& index) {
    const MeshBlockId key{index.x(), index.y(), index.z()};
    const auto found = mesh_marker_ids_.find(key);
    if (found != mesh_marker_ids_.end()) {
      return found->second;
    }
    const int marker_id = next_mesh_marker_id_++;
    mesh_marker_ids_.emplace(key, marker_id);
    return marker_id;
  }

  void publishMeshMarker(
      int marker_id, int action, const std::vector<nvblox::Vector3f>& vertices,
      const std::vector<nvblox::Color>& colors, const std::vector<int>& triangles) {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = last_depth_stamp_;
    marker.header.frame_id = map_frame_;
    marker.ns = "nvblox_mesh";
    marker.id = marker_id;
    marker.action = action;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 1.0;
    marker.scale.y = 1.0;
    marker.scale.z = 1.0;
    if (action == visualization_msgs::msg::Marker::ADD) {
      marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
      const int triangle_count =
          std::min(static_cast<int>(triangles.size() / 3), kMaxTriangles);
      marker.points.reserve(static_cast<size_t>(triangle_count) * 3);
      marker.colors.reserve(static_cast<size_t>(triangle_count) * 3);
      for (int triangle = 0; triangle < triangle_count; ++triangle) {
        for (int corner = 0; corner < 3; ++corner) {
          const int vertex_index = triangles[static_cast<size_t>(triangle) * 3 + corner];
          if (vertex_index < 0 || vertex_index >= static_cast<int>(vertices.size())) {
            continue;
          }
          const nvblox::Vector3f& vertex = vertices[vertex_index];
          geometry_msgs::msg::Point point;
          point.x = vertex.x();
          point.y = vertex.y();
          point.z = vertex.z();
          marker.points.push_back(point);
          const nvblox::Color& color = colors[vertex_index];
          std_msgs::msg::ColorRGBA rgba;
          rgba.r = static_cast<float>(color.r()) / 255.0f;
          rgba.g = static_cast<float>(color.g()) / 255.0f;
          rgba.b = static_cast<float>(color.b()) / 255.0f;
          rgba.a = 1.0f;
          marker.colors.push_back(rgba);
        }
      }
    }
    mesh_pub_->publish(marker);
  }

  bool colorIntegrationEnabled() const { return publish_color_mesh_ && integrate_color_; }

  void publishColorMesh(bool all_blocks) {
    (void)all_blocks;
    std::lock_guard<std::mutex> lock(mapper_mutex_);
    if (frame_count_ < 1 || !last_integrated_pose_.has_value()) {
      return;
    }
    try {
      mapper_->updateColorMesh();
      const auto indices = mapper_->color_mesh_layer().getAllBlockIndices();
      nvblox::CudaStreamOwning stream;
      const size_t corner_bytes =
          sizeof(geometry_msgs::msg::Point) + sizeof(std_msgs::msg::ColorRGBA);
      auto start_marker = [this](int id) {
        visualization_msgs::msg::Marker marker;
        marker.header.stamp = last_depth_stamp_;
        marker.header.frame_id = map_frame_;
        marker.ns = "nvblox_mesh";
        marker.id = id;
        marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 1.0;
        marker.scale.y = 1.0;
        marker.scale.z = 1.0;
        return marker;
      };
      visualization_msgs::msg::Marker current = start_marker(0);
      size_t bytes = 0;
      int marker_id = 0;
      int triangle_total = 0;
      bool truncated = false;
      auto publish_current = [&]() {
        if (current.points.empty()) {
          return;
        }
        mesh_pub_->publish(current);
        ++marker_id;
        current = start_marker(marker_id);
        bytes = 0;
      };
      for (const nvblox::Index3D& index : indices) {
        if (truncated) {
          break;
        }
        const auto block = mapper_->color_mesh_layer().getBlockAtIndex(index);
        if (block == nullptr || block->vertices.empty() || block->triangles.empty()) {
          continue;
        }
        const std::vector<nvblox::Vector3f> vertices = block->vertices.toVectorAsync(stream);
        const std::vector<int> triangles = block->triangles.toVectorAsync(stream);
        std::vector<nvblox::Color> colors;
        if (block->vertex_appearances.size() == block->vertices.size()) {
          colors = block->vertex_appearances.toVectorAsync(stream);
        }
        if (colors.size() != vertices.size()) {
          colors.assign(vertices.size(), nvblox::Color::Gray());
        }
        const int triangle_count = static_cast<int>(triangles.size() / 3);
        for (int triangle = 0; triangle < triangle_count; ++triangle) {
          const size_t triangle_bytes = 3 * corner_bytes;
          if (bytes > 0 && bytes + triangle_bytes > kLiveMeshMarkerBytes) {
            publish_current();
            if (marker_id >= kLiveMeshQosDepth) {
              truncated = true;
              break;
            }
          }
          bool complete = true;
          geometry_msgs::msg::Point points[3];
          std_msgs::msg::ColorRGBA rgba[3];
          for (int corner = 0; corner < 3; ++corner) {
            const int vertex_index = triangles[static_cast<size_t>(triangle) * 3 + corner];
            if (vertex_index < 0 || vertex_index >= static_cast<int>(vertices.size())) {
              complete = false;
              break;
            }
            const nvblox::Vector3f& vertex = vertices[static_cast<size_t>(vertex_index)];
            points[corner].x = vertex.x();
            points[corner].y = vertex.y();
            points[corner].z = vertex.z();
            const nvblox::Color& color = colors[static_cast<size_t>(vertex_index)];
            rgba[corner].r = static_cast<float>(color.r()) / 255.0f;
            rgba[corner].g = static_cast<float>(color.g()) / 255.0f;
            rgba[corner].b = static_cast<float>(color.b()) / 255.0f;
            rgba[corner].a = 1.0f;
          }
          if (!complete) {
            continue;
          }
          for (int corner = 0; corner < 3; ++corner) {
            current.points.push_back(points[corner]);
            current.colors.push_back(rgba[corner]);
          }
          bytes += triangle_bytes;
          ++triangle_total;
        }
      }
      if (!truncated) {
        publish_current();
      }
      for (int id = marker_id; id < live_mesh_marker_count_; ++id) {
        publishMeshMarker(id, visualization_msgs::msg::Marker::DELETE, {}, {}, {});
      }
      live_mesh_marker_count_ = marker_id;
      // RCLCPP_INFO_THROTTLE(
      //     get_logger(), *get_clock(), 10000, "Color mesh markers=%d triangles=%d%s", marker_id,
      //     triangle_total, truncated ? " (truncated)" : "");
    } catch (const std::exception& error) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 10000, "Color mesh publish error: %s", error.what());
    }
  }

  void publishEsdf() {
    std::lock_guard<std::mutex> lock(mapper_mutex_);
    if (frame_count_ < 1 || esdf_num_heights_ <= 0) {
      return;
    }
    try {
      mapper_->updateEsdf();
      const auto rect = prepareQuery(&esdf_costmap_);
      if (!rect.has_value()) {
        return;
      }
      const MapExtent local = rect->extent();
      std::vector<nvblox::Vector3f> cloud_points;
      std::vector<float> cloud_distances;
      std::vector<float> min_distances(
          static_cast<size_t>(local.x_voxels) * local.y_voxels, kEsdfUnknownDistance);
      const size_t cells = static_cast<size_t>(local.x_voxels) * local.y_voxels;
      std::vector<nvblox::Vector3f> all_points;
      all_points.reserve(cells * static_cast<size_t>(esdf_num_heights_));
      for (int sample = 0; sample < esdf_num_heights_; ++sample) {
        const float fraction = esdf_num_heights_ == 1
                                   ? 0.0f
                                   : static_cast<float>(sample) /
                                         static_cast<float>(esdf_num_heights_ - 1);
        const float height = static_cast<float>(
            esdf_min_height_ + fraction * (esdf_max_height_ - esdf_min_height_));
        const auto points = slicePoints(local, height);
        all_points.insert(all_points.end(), points.begin(), points.end());
      }
      std::vector<nvblox::EsdfVoxel> voxels;
      std::vector<bool> success;
      queryLayerVoxels(mapper_->esdf_layer(), all_points, &voxels, &success);
      for (int sample = 0; sample < esdf_num_heights_; ++sample) {
        for (size_t index = 0; index < cells; ++index) {
          const size_t source = static_cast<size_t>(sample) * cells + index;
          const float distance = esdfDistance(voxels, success, source, local.voxel_size);
          min_distances[index] = std::min(min_distances[index], distance);
          if (std::abs(distance - kEsdfUnknownDistance) > 1.0f &&
              std::abs(distance) < esdf_distance_threshold_) {
            cloud_points.push_back(all_points[source]);
            cloud_distances.push_back(distance);
          }
        }
      }
      std::vector<nvblox::Vector3f> kept_points;
      std::vector<float> kept_distances;
      kept_points.reserve(esdf_cloud_points_.size());
      kept_distances.reserve(esdf_cloud_distances_.size());
      for (size_t index = 0; index < esdf_cloud_points_.size(); ++index) {
        const nvblox::Vector3f& point = esdf_cloud_points_[index];
        if (rect->contains(point.x(), point.y())) {
          continue;
        }
        kept_points.push_back(point);
        kept_distances.push_back(esdf_cloud_distances_[index]);
      }
      kept_points.insert(kept_points.end(), cloud_points.begin(), cloud_points.end());
      kept_distances.insert(kept_distances.end(), cloud_distances.begin(), cloud_distances.end());
      esdf_cloud_points_.swap(kept_points);
      esdf_cloud_distances_.swap(kept_distances);
      publishEsdfCloud(esdf_cloud_points_, esdf_cloud_distances_);

      for (int ix = 0; ix < local.x_voxels; ++ix) {
        for (int iy = 0; iy < local.y_voxels; ++iy) {
          const float distance = min_distances[queryIndex(ix, iy, local.y_voxels)];
          int8_t value = -1;
          if (std::abs(distance - kEsdfUnknownDistance) > 1.0f) {
            value = distance <= esdf_obstacle_distance_ ? 100 : 0;
          }
          esdf_costmap_.data[storedIndex(esdf_costmap_, rect->x0 + ix, rect->y0 + iy)] = value;
        }
      }
      std_msgs::msg::Header header;
      header.stamp = last_depth_stamp_;
      header.frame_id = map_frame_;
      const MapExtent stored = esdf_costmap_.extent();
      esdf_costmap_pub_->publish(makeGrid(header, stored, esdf_costmap_.data));
    } catch (const std::exception& error) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 10000, "ESDF publish error: %s", error.what());
    }
  }

  static float esdfDistance(
      const std::vector<nvblox::EsdfVoxel>& voxels, const std::vector<bool>& success, size_t index,
      float voxel_size) {
    if (index >= success.size() || !success[index] || !voxels[index].observed) {
      return kEsdfUnknownDistance;
    }
    float distance = voxel_size * std::sqrt(std::max(0.0f, voxels[index].squared_distance_vox));
    if (voxels[index].is_inside) {
      distance = -distance;
    }
    return distance;
  }

  void publishEsdfCloud(
      std::vector<nvblox::Vector3f> points, std::vector<float> distances) {
    if (points.empty()) {
      return;
    }
    if (points.size() > kMaxEsdfPoints) {
      std::vector<size_t> order(points.size());
      std::iota(order.begin(), order.end(), 0);
      std::mt19937 generator(std::random_device{}());
      std::shuffle(order.begin(), order.end(), generator);
      order.resize(kMaxEsdfPoints);
      std::vector<nvblox::Vector3f> sampled_points;
      std::vector<float> sampled_distances;
      sampled_points.reserve(kMaxEsdfPoints);
      sampled_distances.reserve(kMaxEsdfPoints);
      for (size_t index : order) {
        sampled_points.push_back(points[index]);
        sampled_distances.push_back(distances[index]);
      }
      points.swap(sampled_points);
      distances.swap(sampled_distances);
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = last_depth_stamp_;
    cloud.header.frame_id = map_frame_;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(points.size());
    cloud.is_bigendian = false;
    cloud.is_dense = true;
    cloud.point_step = 16;
    cloud.row_step = cloud.point_step * cloud.width;
    sensor_msgs::msg::PointField field;
    field.count = 1;
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    const char* names[] = {"x", "y", "z", "distance"};
    for (int index = 0; index < 4; ++index) {
      field.name = names[index];
      field.offset = static_cast<uint32_t>(index * 4);
      cloud.fields.push_back(field);
    }
    cloud.data.resize(static_cast<size_t>(cloud.row_step));
    for (size_t index = 0; index < points.size(); ++index) {
      float values[4] = {
          points[index].x(), points[index].y(), points[index].z(), distances[index]};
      std::memcpy(cloud.data.data() + index * cloud.point_step, values, sizeof(values));
    }
    esdf_cloud_pub_->publish(cloud);
  }

  bool writeMapFiles(
      nvblox::Mapper& mapper, std_srvs::srv::Trigger::Response& response) const {
    const std::string save_dir = expandUser(get_parameter("save_dir").as_string());
    const std::string save_name = get_parameter("save_name").as_string();
    std::filesystem::create_directories(save_dir);
    const auto extent = mapExtent(mapper.tsdf_layer(), max_grid_voxels_);
    if (!extent.has_value()) {
      response.success = false;
      response.message = "No map data to save (0 blocks)";
      return false;
    }
    const auto points = slicePoints(*extent, static_cast<float>(slice_height_));
    std::vector<nvblox::TsdfVoxel> voxels;
    std::vector<bool> success;
    mapper.tsdf_layer().getVoxels(points, &voxels, &success);

    std::vector<uint8_t> raster(
        static_cast<size_t>(extent->y_voxels) * extent->x_voxels, 205);
    for (int ix = 0; ix < extent->x_voxels; ++ix) {
      for (int iy = 0; iy < extent->y_voxels; ++iy) {
        const int source = queryIndex(ix, iy, extent->y_voxels);
        if (source >= static_cast<int>(success.size()) || !success[source] ||
            !(voxels[source].weight > observed_weight_threshold_)) {
          continue;
        }
        uint8_t value = 205;
        if (voxels[source].distance > free_threshold_) {
          value = 254;
        } else if (voxels[source].distance < occupancy_threshold_) {
          value = 0;
        }
        const int flipped_row = extent->y_voxels - 1 - iy;
        raster[static_cast<size_t>(flipped_row) * extent->x_voxels + ix] = value;
      }
    }

    const std::filesystem::path pgm_path = std::filesystem::path(save_dir) / (save_name + ".pgm");
    const std::filesystem::path yaml_path = std::filesystem::path(save_dir) / (save_name + ".yaml");
    const std::filesystem::path blox_path = std::filesystem::path(save_dir) / (save_name + ".nvblox");
    {
      std::ofstream pgm(pgm_path, std::ios::binary);
      pgm << "P5\n" << extent->x_voxels << " " << extent->y_voxels << "\n255\n";
      pgm.write(
          reinterpret_cast<const char*>(raster.data()), static_cast<std::streamsize>(raster.size()));
    }
    {
      const double origin_x = extent->x_min_m - extent->voxel_size * 0.5;
      const double origin_y = extent->y_min_m - extent->voxel_size * 0.5;
      std::ofstream yaml(yaml_path);
      yaml << "free_thresh: 0.196\n";
      yaml << "image: " << save_name << ".pgm\n";
      yaml << "mode: trinary\n";
      yaml << "negate: 0\n";
      yaml << "occupied_thresh: 0.65\n";
      yaml << "origin:\n";
      yaml << "- " << origin_x << "\n";
      yaml << "- " << origin_y << "\n";
      yaml << "- 0.0\n";
      yaml << "resolution: " << extent->voxel_size << "\n";
    }
    mapper.saveLayerCake(blox_path.string());
    response.success = true;
    response.message = "Map saved: " + pgm_path.string() + " (" + std::to_string(extent->x_voxels) +
                       "x" + std::to_string(extent->y_voxels) + "), " + yaml_path.string() + ", " +
                       blox_path.string();
    return true;
  }

  void rebuildMap(std_srvs::srv::Trigger::Response& response) {
    if (!cache_frames_for_loop_rebuild_) {
      response.success = false;
      response.message = "Keyframe cache is disabled";
      return;
    }
    std::vector<CachedKeyframe> frames;
    nav_msgs::msg::Path::SharedPtr path;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      frames = cached_keyframes_;
      path = slam_path_;
    }
    if (frames.empty()) {
      response.success = false;
      response.message = "No cached keyframes to rebuild";
      return;
    }
    if (!path || path->poses.empty()) {
      response.success = false;
      response.message = "No /visual_slam_path for loop-corrected rebuild";
      return;
    }
    if (!lookupBaseToCamera()) {
      response.success = false;
      response.message = "TF base_link to camera is not ready";
      return;
    }
    nvblox::Camera depth_camera;
    std::optional<nvblox::Camera> color_camera;
    nvblox::Transform base_T_camera;
    {
      std::lock_guard<std::mutex> lock(camera_mutex_);
      if (!depth_camera_.has_value() || !base_T_camera_.has_value()) {
        response.success = false;
        response.message = "Camera model is not ready";
        return;
      }
      depth_camera = *depth_camera_;
      color_camera = color_camera_;
      base_T_camera = *base_T_camera_;
    }
    std::map<int64_t, nvblox::Transform> pose_by_stamp;
    for (const auto& stamped : path->poses) {
      pose_by_stamp[stampNs(stamped.header.stamp)] = transformFromPose(stamped.pose);
    }
    auto rebuilt = std::make_unique<nvblox::Mapper>(static_cast<float>(voxel_size_));
    const float max_distance = static_cast<float>(max_distance_);
    rebuilt->tsdf_integrator().max_integration_distance_m(max_distance);
    rebuilt->color_integrator().max_integration_distance_m(max_distance);
    int used = 0;
    int fallback = 0;
    std::optional<nvblox::Transform> last_camera_pose;
    for (const auto& frame : frames) {
      const auto found = pose_by_stamp.find(frame.stamp_ns);
      nvblox::Transform map_T_base = frame.map_T_base;
      if (found == pose_by_stamp.end()) {
        ++fallback;
      } else {
        map_T_base = found->second;
      }
      if (ground_constrain_) {
        map_T_base = groundConstrainPose(map_T_base);
      }
      const nvblox::Transform map_T_camera = map_T_base * base_T_camera;
      nvblox::DepthImage depth_image = depthImageFromMessage(*frame.depth);
      rebuilt->integrateDepth(depth_image, map_T_camera, depth_camera);
      if (colorIntegrationEnabled() && color_camera.has_value() && frame.color) {
        if (const auto color_image = colorImageFromMessage(*frame.color)) {
          rebuilt->integrateColor(*color_image, map_T_camera, *color_camera);
        }
      }
      last_camera_pose = map_T_camera;
      ++used;
    }
    rebuilt->updateColorMesh();
    {
      std::lock_guard<std::mutex> lock(mapper_mutex_);
      mapper_ = std::move(rebuilt);
      if (frame_count_ < 1) {
        frame_count_ = 1;
      }
      if (last_camera_pose.has_value()) {
        last_integrated_pose_ = last_camera_pose;
      }
      mesh_dirty_ = false;
    }
    publishColorMesh(false);
    if (publish_occupancy_grid_) {
      publishOccupancyGrid();
    }
    response.success = true;
    response.message = "rebuilt keyframes=" + std::to_string(used) +
                       " fallback=" + std::to_string(fallback);
    RCLCPP_INFO(
        get_logger(), "Rebuilt loop-corrected map from %d keyframes, fallback %d", used, fallback);
  }

  void onRebuildMap(
      const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
    try {
      rebuildMap(*response);
      if (response->success) {
        RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
      }
    } catch (const std::exception& error) {
      response->success = false;
      response->message = std::string("Rebuild failed: ") + error.what();
      RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
    }
  }

  void onSaveMap(
      const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
    try {
      std::lock_guard<std::mutex> lock(mapper_mutex_);
      if (writeMapFiles(*mapper_, *response)) {
        RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
      }
    } catch (const std::exception& error) {
      response->success = false;
      response->message = std::string("Save failed: ") + error.what();
      RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
    }
  }

  void onClearMap(
      const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
    std::lock_guard<std::mutex> lock(mapper_mutex_);
    try {
      mapper_->tsdf_layer().clear();
      mapper_->esdf_layer().clear();
      mapper_->color_layer().clear();
      mapper_->color_mesh_layer().clear();
      frame_count_ = 0;
      mesh_dirty_ = false;
      occupancy_grid_.clear();
      esdf_costmap_.clear();
      esdf_cloud_points_.clear();
      esdf_cloud_distances_.clear();
      mesh_marker_ids_.clear();
      next_mesh_marker_id_ = 1;
      {
        std::lock_guard<std::mutex> cache_lock(odom_mutex_);
        cached_keyframes_.clear();
        pending_keyframes_.clear();
        recent_images_.clear();
        keyframe_integrate_queue_.clear();
      }
      visualization_msgs::msg::Marker clear_mesh;
      clear_mesh.header.stamp = last_depth_stamp_;
      clear_mesh.header.frame_id = map_frame_;
      clear_mesh.ns = "nvblox_mesh";
      clear_mesh.action = visualization_msgs::msg::Marker::DELETEALL;
      mesh_pub_->publish(clear_mesh);
      response->success = true;
      response->message = "Map cleared";
      RCLCPP_INFO(get_logger(), "Map cleared");
    } catch (const std::exception& error) {
      response->success = false;
      response->message = std::string("Clear failed: ") + error.what();
    }
  }

  double voxel_size_{0.05};
  double max_distance_{5.0};
  double slice_height_{0.1};
  double occupancy_threshold_{-0.01};
  double free_threshold_{0.01};
  double grid_rate_{1.0};
  double mesh_rate_{0.5};
  double esdf_rate_{1.0};
  double esdf_min_height_{-0.1};
  double esdf_max_height_{1.5};
  int esdf_num_heights_{5};
  double esdf_distance_threshold_{2.0};
  double esdf_obstacle_distance_{0.15};
  double observed_weight_threshold_{0.5};
  double keyframe_distance_{0.05};
  double keyframe_angle_{0.052};
  int stationary_window_{90};
  double stationary_enter_distance_{0.02};
  double stationary_exit_distance_{0.15};
  int motion_confirm_frames_{15};
  bool reliable_qos_{true};
  bool integrate_color_{true};
  bool publish_occupancy_grid_{true};
  bool publish_esdf_{true};
  bool publish_color_mesh_{true};
  bool ground_constrain_{true};
  bool cache_frames_for_loop_rebuild_{false};
  bool integrate_on_keyframe_{false};
  std::string keyframe_topic_{"/visual_keyframe"};
  struct CachedKeyframe {
    int64_t stamp_ns{0};
    nvblox::Transform map_T_base{nvblox::Transform::Identity()};
    sensor_msgs::msg::Image::ConstSharedPtr depth;
    sensor_msgs::msg::Image::ConstSharedPtr color;
  };
  struct PendingKeyframe {
    int64_t stamp_ns{0};
    nvblox::Transform map_T_base{nvblox::Transform::Identity()};
    std::chrono::steady_clock::time_point arrived;
  };
  struct RecentImages {
    int64_t stamp_ns{0};
    sensor_msgs::msg::Image::ConstSharedPtr depth;
    sensor_msgs::msg::Image::ConstSharedPtr color;
  };
  std::vector<CachedKeyframe> cached_keyframes_;
  std::deque<CachedKeyframe> keyframe_integrate_queue_;
  std::deque<PendingKeyframe> pending_keyframes_;
  std::deque<RecentImages> recent_images_;
  nav_msgs::msg::Path::SharedPtr slam_path_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr slam_path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr keyframe_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr rebuild_srv_;
  int live_mesh_marker_count_{0};
  int max_grid_voxels_{8000};
  std::string map_frame_{"map"};
  std::string camera_optical_frame_{"camera_color_optical_frame"};

  std::unique_ptr<nvblox::Mapper> mapper_;
  struct PendingImages {
    sensor_msgs::msg::Image::ConstSharedPtr depth;
    sensor_msgs::msg::Image::ConstSharedPtr color;
    std::chrono::steady_clock::time_point arrived;
  };

  static constexpr double kOdomWaitSec = 0.1;

  std::mutex mapper_mutex_;
  std::mutex odom_mutex_;
  std::mutex camera_mutex_;
  std::condition_variable odom_cv_;
  std::deque<nav_msgs::msg::Odometry::SharedPtr> odom_history_;
  std::deque<PendingImages> pending_images_;
  bool stop_{false};
  std::thread worker_;
  builtin_interfaces::msg::Time last_depth_stamp_;
  std::chrono::steady_clock::time_point last_esdf_pub_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point last_grid_pub_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point last_mesh_pub_{std::chrono::steady_clock::now()};
  std::optional<nvblox::Camera> depth_camera_;
  std::optional<nvblox::Camera> color_camera_;
  std::optional<nvblox::Transform> base_T_camera_;
  std::optional<nvblox::Transform> last_integrated_pose_;
  StoredGrid occupancy_grid_;
  StoredGrid esdf_costmap_;
  std::vector<nvblox::Vector3f> esdf_cloud_points_;
  std::vector<float> esdf_cloud_distances_;
  std::map<MeshBlockId, int> mesh_marker_ids_;
  int next_mesh_marker_id_{1};
  std::vector<nvblox::Vector3f> pose_history_;
  bool stationary_{false};
  int motion_confirm_count_{0};
  int frame_count_{0};
  bool mesh_dirty_{false};
  bool camera_info_received_{false};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> depth_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> color_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr mesh_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr esdf_cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr esdf_costmap_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_srv_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NvbloxNode>());
  rclcpp::shutdown();
  return 0;
}
