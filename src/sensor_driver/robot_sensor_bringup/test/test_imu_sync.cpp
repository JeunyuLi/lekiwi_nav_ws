#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "robot_sensor_bringup/imu_sync.hpp"

namespace
{

constexpr int64_t kNs = 1000000;
constexpr int64_t kSlop = 4 * kNs;

robot_sensor_bringup::ImuHalf sample(
  double stamp_ms, double x, const std::string & frame_id = "camera_gyro_optical_frame")
{
  robot_sensor_bringup::ImuHalf half;
  half.stamp_ns = static_cast<int64_t>(stamp_ms * static_cast<double>(kNs));
  half.frame_id = frame_id;
  half.vector = robot_sensor_bringup::Vector3{x, x + 1.0, x + 2.0};
  half.covariance = {0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0};
  return half;
}

}  // namespace

TEST(ImuSync, PairsSamplesInsideSlopAndKeepsBothMeasurements)
{
  robot_sensor_bringup::ImuSync sync(kSlop);
  EXPECT_TRUE(sync.add_gyro(sample(0.0, 1.0)).empty());
  const auto pairs = sync.add_accel(sample(2.0, 10.0, "camera_accel_optical_frame"));
  ASSERT_EQ(pairs.size(), 1u);
  const auto fields = robot_sensor_bringup::merged_fields(pairs[0], "");
  EXPECT_EQ(fields.stamp_ns, 0);
  EXPECT_EQ(fields.frame_id, "camera_gyro_optical_frame");
  EXPECT_DOUBLE_EQ(fields.angular_velocity.x, 1.0);
  EXPECT_DOUBLE_EQ(fields.angular_velocity.y, 2.0);
  EXPECT_DOUBLE_EQ(fields.angular_velocity.z, 3.0);
  EXPECT_DOUBLE_EQ(fields.linear_acceleration.x, 10.0);
  EXPECT_DOUBLE_EQ(fields.linear_acceleration.y, 11.0);
  EXPECT_DOUBLE_EQ(fields.linear_acceleration.z, 12.0);
  ASSERT_FALSE(fields.orientation_covariance.empty());
  EXPECT_DOUBLE_EQ(fields.orientation_covariance[0], -1.0);
  EXPECT_DOUBLE_EQ(fields.orientation_x, 0.0);
  EXPECT_DOUBLE_EQ(fields.orientation_y, 0.0);
  EXPECT_DOUBLE_EQ(fields.orientation_z, 0.0);
  EXPECT_DOUBLE_EQ(fields.orientation_w, 1.0);
}

TEST(ImuSync, FrameIdOverride)
{
  robot_sensor_bringup::ImuSync sync(kSlop);
  sync.add_gyro(sample(0.0, 1.0));
  const auto pairs = sync.add_accel(sample(0.0, 2.0));
  ASSERT_EQ(pairs.size(), 1u);
  EXPECT_EQ(robot_sensor_bringup::merged_fields(pairs[0], "imu_link").frame_id, "imu_link");
}

TEST(ImuSync, DropsSampleOutsideSlop)
{
  robot_sensor_bringup::ImuSync sync(kSlop);
  EXPECT_TRUE(sync.add_gyro(sample(0.0, 1.0)).empty());
  EXPECT_TRUE(sync.add_accel(sample(10.0, 2.0)).empty());
  const auto pairs = sync.add_gyro(sample(10.0, 3.0));
  ASSERT_EQ(pairs.size(), 1u);
  EXPECT_DOUBLE_EQ(pairs[0].gyro.vector.x, 3.0);
  EXPECT_DOUBLE_EQ(pairs[0].accel.vector.x, 2.0);
}

TEST(ImuSync, PairsA200HzStreamInOrder)
{
  robot_sensor_bringup::ImuSync sync(kSlop);
  std::vector<robot_sensor_bringup::ImuPair> published;
  for (int index = 0; index < 5; ++index) {
    const double stamp = index * 5.0;
    const auto gyro_pairs = sync.add_gyro(sample(stamp, static_cast<double>(index)));
    published.insert(published.end(), gyro_pairs.begin(), gyro_pairs.end());
    const auto accel_pairs = sync.add_accel(sample(stamp + 1.0, static_cast<double>(100 + index)));
    published.insert(published.end(), accel_pairs.begin(), accel_pairs.end());
  }
  ASSERT_EQ(published.size(), 5u);
  for (int index = 0; index < 5; ++index) {
    EXPECT_DOUBLE_EQ(published[index].gyro.vector.x, static_cast<double>(index));
    EXPECT_DOUBLE_EQ(published[index].accel.vector.x, static_cast<double>(100 + index));
  }
}

TEST(ImuSync, AccelArrivingFirstWaitsForGyro)
{
  robot_sensor_bringup::ImuSync sync(kSlop);
  EXPECT_TRUE(sync.add_accel(sample(5.0, 8.0)).empty());
  const auto pairs = sync.add_gyro(sample(6.0, 9.0));
  ASSERT_EQ(pairs.size(), 1u);
  EXPECT_DOUBLE_EQ(pairs[0].accel.vector.x, 8.0);
  EXPECT_DOUBLE_EQ(pairs[0].gyro.vector.x, 9.0);
}

TEST(ImuSync, RejectsBadLimits)
{
  EXPECT_THROW(robot_sensor_bringup::ImuSync(-1), std::invalid_argument);
  EXPECT_THROW(robot_sensor_bringup::ImuSync(0, 0), std::invalid_argument);
}
