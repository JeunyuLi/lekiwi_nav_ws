#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("robot_sensor_static_tf");
  node->declare_parameter<std::vector<std::string>>("parent_frame", std::vector<std::string>{});
  node->declare_parameter<std::vector<std::string>>("child_frame", std::vector<std::string>{});
  node->declare_parameter<std::vector<double>>("x", std::vector<double>{});
  node->declare_parameter<std::vector<double>>("y", std::vector<double>{});
  node->declare_parameter<std::vector<double>>("z", std::vector<double>{});
  node->declare_parameter<std::vector<double>>("roll", std::vector<double>{});
  node->declare_parameter<std::vector<double>>("pitch", std::vector<double>{});
  node->declare_parameter<std::vector<double>>("yaw", std::vector<double>{});

  const auto parent = node->get_parameter("parent_frame").as_string_array();
  const auto child = node->get_parameter("child_frame").as_string_array();
  const auto x = node->get_parameter("x").as_double_array();
  const auto y = node->get_parameter("y").as_double_array();
  const auto z = node->get_parameter("z").as_double_array();
  const auto roll = node->get_parameter("roll").as_double_array();
  const auto pitch = node->get_parameter("pitch").as_double_array();
  const auto yaw = node->get_parameter("yaw").as_double_array();
  const auto count = parent.size();
  if (
    child.size() != count || x.size() != count || y.size() != count || z.size() != count ||
    roll.size() != count || pitch.size() != count || yaw.size() != count)
  {
    RCLCPP_FATAL(node->get_logger(), "static transform parameter arrays must have the same length");
    rclcpp::shutdown();
    return 1;
  }

  const auto stamp = node->now();
  std::vector<geometry_msgs::msg::TransformStamped> messages;
  messages.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    geometry_msgs::msg::TransformStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = parent[index];
    message.child_frame_id = child[index];
    message.transform.translation.x = x[index];
    message.transform.translation.y = y[index];
    message.transform.translation.z = z[index];
    tf2::Quaternion rotation;
    rotation.setRPY(roll[index], pitch[index], yaw[index]);
    message.transform.rotation.x = rotation.x();
    message.transform.rotation.y = rotation.y();
    message.transform.rotation.z = rotation.z();
    message.transform.rotation.w = rotation.w();
    messages.push_back(message);
  }

  tf2_ros::StaticTransformBroadcaster broadcaster(node);
  broadcaster.sendTransform(messages);
  RCLCPP_INFO(node->get_logger(), "Published %zu static transforms", messages.size());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
