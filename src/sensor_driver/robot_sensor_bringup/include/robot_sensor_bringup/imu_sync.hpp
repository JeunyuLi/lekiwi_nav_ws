#ifndef ROBOT_SENSOR_BRINGUP__IMU_SYNC_HPP_
#define ROBOT_SENSOR_BRINGUP__IMU_SYNC_HPP_

#include <cstdint>
#include <deque>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace robot_sensor_bringup
{

struct Vector3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct ImuHalf
{
  int64_t stamp_ns{0};
  std::string frame_id;
  Vector3 vector;
  std::vector<double> covariance;
};

struct ImuPair
{
  ImuHalf gyro;
  ImuHalf accel;
};

struct MergedImu
{
  int64_t stamp_ns{0};
  std::string frame_id;
  Vector3 angular_velocity;
  std::vector<double> angular_velocity_covariance;
  Vector3 linear_acceleration;
  std::vector<double> linear_acceleration_covariance;
  double orientation_x{0.0};
  double orientation_y{0.0};
  double orientation_z{0.0};
  double orientation_w{1.0};
  std::vector<double> orientation_covariance;
};

inline const std::vector<double> & unknown_orientation_covariance()
{
  static const std::vector<double> covariance{-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  return covariance;
}

inline MergedImu merged_fields(const ImuPair & pair, const std::string & frame_id)
{
  MergedImu fields;
  fields.stamp_ns = pair.gyro.stamp_ns;
  fields.frame_id = frame_id.empty() ? pair.gyro.frame_id : frame_id;
  fields.angular_velocity = pair.gyro.vector;
  fields.angular_velocity_covariance = pair.gyro.covariance;
  fields.linear_acceleration = pair.accel.vector;
  fields.linear_acceleration_covariance = pair.accel.covariance;
  fields.orientation_covariance = unknown_orientation_covariance();
  return fields;
}

class ImuSync
{
public:
  ImuSync(int64_t slop_ns, int max_queue = 200)
  : slop_ns_(slop_ns), max_queue_(max_queue)
  {
    if (slop_ns < 0) {
      throw std::invalid_argument("slop_ns must be >= 0, got " + std::to_string(slop_ns));
    }
    if (max_queue < 1) {
      throw std::invalid_argument("max_queue must be >= 1, got " + std::to_string(max_queue));
    }
  }

  std::vector<ImuPair> add_gyro(const ImuHalf & sample)
  {
    gyro_.push_back(sample);
    trim(gyro_);
    return match();
  }

  std::vector<ImuPair> add_accel(const ImuHalf & sample)
  {
    accel_.push_back(sample);
    trim(accel_);
    return match();
  }

  int64_t slop_ns() const {return slop_ns_;}
  int max_queue() const {return max_queue_;}

private:
  void trim(std::deque<ImuHalf> & bucket) const
  {
    while (static_cast<int>(bucket.size()) > max_queue_) {
      bucket.pop_front();
    }
  }

  std::vector<ImuPair> match()
  {
    std::vector<ImuPair> pairs;
    while (!gyro_.empty() && !accel_.empty()) {
      const ImuHalf gyro = gyro_.front();
      int best_index = -1;
      int64_t best_dt = 0;
      for (std::size_t index = 0; index < accel_.size(); ++index) {
        const int64_t dt = stamp_distance(accel_[index].stamp_ns, gyro.stamp_ns);
        if (dt <= slop_ns_ && (best_index < 0 || dt < best_dt)) {
          best_dt = dt;
          best_index = static_cast<int>(index);
        }
      }
      if (best_index >= 0) {
        const ImuHalf accel = accel_[static_cast<std::size_t>(best_index)];
        gyro_.pop_front();
        for (int index = 0; index < best_index + 1; ++index) {
          accel_.pop_front();
        }
        pairs.push_back(ImuPair{gyro, accel});
        continue;
      }
      if (gyro.stamp_ns + slop_ns_ < accel_.back().stamp_ns) {
        gyro_.pop_front();
        continue;
      }
      if (accel_.front().stamp_ns + slop_ns_ < gyro_.back().stamp_ns) {
        accel_.pop_front();
        continue;
      }
      break;
    }
    return pairs;
  }

  static int64_t stamp_distance(int64_t left, int64_t right)
  {
    return left > right ? left - right : right - left;
  }

  int64_t slop_ns_;
  int max_queue_;
  std::deque<ImuHalf> gyro_;
  std::deque<ImuHalf> accel_;
};

}  // namespace robot_sensor_bringup

#endif  // ROBOT_SENSOR_BRINGUP__IMU_SYNC_HPP_
