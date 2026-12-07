#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include "robot_sensor_bringup/imu_sync.hpp"

namespace
{

int64_t stamp_to_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec);
}

robot_sensor_bringup::ImuHalf half_from_vector(
  const sensor_msgs::msg::Imu & msg,
  const geometry_msgs::msg::Vector3 & vector,
  const std::array<double, 9> & covariance)
{
  robot_sensor_bringup::ImuHalf half;
  half.stamp_ns = stamp_to_ns(msg.header.stamp);
  half.frame_id = msg.header.frame_id;
  half.vector = robot_sensor_bringup::Vector3{vector.x, vector.y, vector.z};
  half.covariance.assign(covariance.begin(), covariance.end());
  return half;
}

void copy_covariance(const std::vector<double> & source, std::array<double, 9> & destination)
{
  if (source.size() == 9) {
    std::copy(source.begin(), source.end(), destination.begin());
  }
}

void fill_imu(sensor_msgs::msg::Imu & msg, const robot_sensor_bringup::MergedImu & fields)
{
  msg.header.stamp.sec = static_cast<int32_t>(fields.stamp_ns / 1000000000LL);
  msg.header.stamp.nanosec = static_cast<uint32_t>(fields.stamp_ns % 1000000000LL);
  msg.header.frame_id = fields.frame_id;
  msg.orientation.x = fields.orientation_x;
  msg.orientation.y = fields.orientation_y;
  msg.orientation.z = fields.orientation_z;
  msg.orientation.w = fields.orientation_w;
  copy_covariance(fields.orientation_covariance, msg.orientation_covariance);
  msg.angular_velocity.x = fields.angular_velocity.x;
  msg.angular_velocity.y = fields.angular_velocity.y;
  msg.angular_velocity.z = fields.angular_velocity.z;
  msg.linear_acceleration.x = fields.linear_acceleration.x;
  msg.linear_acceleration.y = fields.linear_acceleration.y;
  msg.linear_acceleration.z = fields.linear_acceleration.z;
  copy_covariance(fields.angular_velocity_covariance, msg.angular_velocity_covariance);
  copy_covariance(fields.linear_acceleration_covariance, msg.linear_acceleration_covariance);
}

class CameraImuMerger : public rclcpp::Node
{
public:
  CameraImuMerger()
  : rclcpp::Node("camera_imu_merger"),
    sync_(0)
  {
    declare_parameter<std::string>("gyro_topic", "/camera/gyro/sample");
    declare_parameter<std::string>("accel_topic", "/camera/accel/sample");
    declare_parameter<std::string>("imu_topic", "/camera/imu");
    declare_parameter<std::string>("frame_id", "");
    declare_parameter<double>("sync_slop_ms", 4.0);

    const auto gyro_topic = get_parameter("gyro_topic").as_string();
    const auto accel_topic = get_parameter("accel_topic").as_string();
    imu_topic_ = get_parameter("imu_topic").as_string();
    frame_id_ = get_parameter("frame_id").as_string();
    const double slop_ms = get_parameter("sync_slop_ms").as_double();
    if (slop_ms < 0.0) {
      throw std::invalid_argument("sync_slop_ms must be >= 0, got " + std::to_string(slop_ms));
    }
    sync_ = robot_sensor_bringup::ImuSync(static_cast<int64_t>(std::llround(slop_ms * 1000000.0)));

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable().durability_volatile();
    publisher_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, qos);
    gyro_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      gyro_topic, qos, std::bind(&CameraImuMerger::on_gyro, this, std::placeholders::_1));
    accel_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      accel_topic, qos, std::bind(&CameraImuMerger::on_accel, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::seconds(5), std::bind(&CameraImuMerger::log_rate, this));
    RCLCPP_INFO(
      get_logger(), "Merging %s + %s -> %s (sync_slop_ms=%g)",
      gyro_topic.c_str(), accel_topic.c_str(), imu_topic_.c_str(), slop_ms);
  }

private:
  void on_gyro(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    ++gyro_count_;
    publish_pairs(sync_.add_gyro(
      half_from_vector(*msg, msg->angular_velocity, msg->angular_velocity_covariance)));
  }

  void on_accel(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    ++accel_count_;
    publish_pairs(sync_.add_accel(
      half_from_vector(*msg, msg->linear_acceleration, msg->linear_acceleration_covariance)));
  }

  void publish_pairs(const std::vector<robot_sensor_bringup::ImuPair> & pairs)
  {
    for (const auto & pair : pairs) {
      sensor_msgs::msg::Imu msg;
      fill_imu(msg, robot_sensor_bringup::merged_fields(pair, frame_id_));
      publisher_->publish(msg);
      ++pair_count_;
    }
  }

  void log_rate()
  {
    if (gyro_count_ > 0 && accel_count_ > 0 && pair_count_ == 0) {
      RCLCPP_WARN(
        get_logger(),
        "Received gyro and accel but published no IMU. "
        "Increase sync_slop_ms if the two stamps differ by more than the slop.");
    }
  }

  robot_sensor_bringup::ImuSync sync_;
  std::string imu_topic_;
  std::string frame_id_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gyro_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr accel_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  int gyro_count_{0};
  int accel_count_{0};
  int pair_count_{0};
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CameraImuMerger>());
  } catch (const std::invalid_argument & error) {
    RCLCPP_FATAL(rclcpp::get_logger("camera_imu_merger"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
