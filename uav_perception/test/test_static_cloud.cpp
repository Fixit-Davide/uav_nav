// withoutPoints: the points of moving objects taken out of a scan, its layout kept.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "uav_perception/static_cloud.hpp"

using sensor_msgs::msg::PointCloud2;

namespace
{

// A 2 x 3 organized cloud (x, y, z, intensity); point i is (i, 10 i, +inf for i = 4).
PointCloud2 organized()
{
  PointCloud2 c;
  c.header.frame_id = "lidar";
  sensor_msgs::PointCloud2Modifier mod(c);
  mod.setPointCloud2Fields(
    4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
    sensor_msgs::msg::PointField::FLOAT32);
  c.height = 2;
  c.width = 3;
  mod.resize(6);
  c.height = 2;
  c.width = 3;
  c.row_step = c.width * c.point_step;
  c.data.resize(c.row_step * c.height);
  sensor_msgs::PointCloud2Iterator<float> x(c, "x"), y(c, "y"), z(c, "z"), in(c, "intensity");
  for (int i = 0; i < 6; ++i, ++x, ++y, ++z, ++in) {
    const float inf = std::numeric_limits<float>::infinity();
    *x = i == 4 ? inf : static_cast<float>(i);
    *y = i == 4 ? inf : 10.0f * i;
    *z = 0.5f;
    *in = 7.0f;
  }
  return c;
}

}  // namespace

TEST(StaticCloud, NothingTakenOutIsTheScanAsItCame)
{
  const auto c = organized();
  PointCloud2 out;
  EXPECT_EQ(uav_perception::withoutPoints(c, std::vector<uint8_t>(6, 0), out), 0u);
  EXPECT_EQ(out.height, 2u);
  EXPECT_EQ(out.width, 3u);
  EXPECT_EQ(out.data, c.data);
}

TEST(StaticCloud, PointsTakenOutBecomeNanAndTheLayoutStays)
{
  const auto c = organized();
  PointCloud2 out;
  // Points 1 and 5 belong to a moving object.
  EXPECT_EQ(uav_perception::withoutPoints(c, {0, 1, 0, 0, 0, 1}, out), 2u);
  EXPECT_EQ(out.height, 2u);
  EXPECT_EQ(out.width, 3u);
  EXPECT_FALSE(out.is_dense);
  sensor_msgs::PointCloud2ConstIterator<float> x(out, "x"), y(out, "y"), z(out, "z"),
  in(out, "intensity");
  for (int i = 0; i < 6; ++i, ++x, ++y, ++z, ++in) {
    if (i == 1 || i == 5) {
      EXPECT_TRUE(std::isnan(*x) && std::isnan(*y) && std::isnan(*z)) << i;
    } else if (i == 4) {
      EXPECT_TRUE(std::isinf(*x)) << "the ray without a return is kept";
    } else {
      EXPECT_FLOAT_EQ(*x, static_cast<float>(i));
      EXPECT_FLOAT_EQ(*y, 10.0f * i);
    }
    EXPECT_FLOAT_EQ(*in, 7.0f);  // other fields as they came
  }
}
