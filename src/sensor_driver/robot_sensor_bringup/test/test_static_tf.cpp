#include "gtest/gtest.h"

#include "tf2/LinearMath/Quaternion.h"

TEST(StaticTf, OpticalRpyMatchesDriverQuaternion)
{
  tf2::Quaternion rotation;
  rotation.setRPY(-1.570796, 0.0, -1.570796);
  EXPECT_NEAR(rotation.x(), -0.5, 1e-4);
  EXPECT_NEAR(rotation.y(), 0.5, 1e-4);
  EXPECT_NEAR(rotation.z(), -0.5, 1e-4);
  EXPECT_NEAR(rotation.w(), 0.5, 1e-4);
}
