// A depth image to a cloud: the pinhole projection, thinning by stride, pixels with no depth
// as NaN, millimetre images, and images it cannot use.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "uav_perception/depth_cloud.hpp"

using uav_perception::depthToCloud;

namespace
{

sensor_msgs::msg::CameraInfo intrinsics(double f, double cx, double cy)
{
  sensor_msgs::msg::CameraInfo info;
  info.k = {f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0};
  info.p = {f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  return info;
}

sensor_msgs::msg::Image metresImage(uint32_t w, uint32_t h, const std::vector<float> & depth)
{
  sensor_msgs::msg::Image img;
  img.header.frame_id = "depth_camera_optical_frame";
  img.header.stamp.sec = 7;
  img.width = w;
  img.height = h;
  img.encoding = "32FC1";
  img.step = w * 4;
  img.data.resize(depth.size() * 4);
  std::memcpy(img.data.data(), depth.data(), img.data.size());
  return img;
}

std::vector<std::array<float, 3>> points(const sensor_msgs::msg::PointCloud2 & c)
{
  std::vector<std::array<float, 3>> out;
  sensor_msgs::PointCloud2ConstIterator<float> x(c, "x"), y(c, "y"), z(c, "z");
  for (; x != x.end(); ++x, ++y, ++z) {out.push_back({*x, *y, *z});}
  return out;
}

}  // namespace

TEST(DepthCloud, ProjectsEveryPixelWithTheIntrinsics)
{
  // 4 x 2 image, f = 2, centre (1.5, 0.5), all at 2 m.
  const auto img = metresImage(4, 2, std::vector<float>(8, 2.0f));
  sensor_msgs::msg::PointCloud2 cloud;
  ASSERT_TRUE(depthToCloud(img, intrinsics(2.0, 1.5, 0.5), 1, 30.0, cloud));
  EXPECT_EQ(cloud.width, 4u);
  EXPECT_EQ(cloud.height, 2u);
  EXPECT_EQ(cloud.header.frame_id, "depth_camera_optical_frame");
  EXPECT_EQ(cloud.header.stamp.sec, 7);
  const auto p = points(cloud);
  ASSERT_EQ(p.size(), 8u);
  // Pixel (u, v) = (0, 0): x = (0 - 1.5) * 2 / 2, y = (0 - 0.5) * 2 / 2.
  EXPECT_FLOAT_EQ(p[0][0], -1.5f);
  EXPECT_FLOAT_EQ(p[0][1], -0.5f);
  EXPECT_FLOAT_EQ(p[0][2], 2.0f);
  // Pixel (3, 1), the last.
  EXPECT_FLOAT_EQ(p[7][0], 1.5f);
  EXPECT_FLOAT_EQ(p[7][1], 0.5f);
}

TEST(DepthCloud, AStrideKeepsEveryNthPixelOfEveryNthRow)
{
  // 5 x 3, depth = 1 + column: stride 2 keeps columns 0, 2, 4 of rows 0 and 2.
  std::vector<float> d;
  for (int v = 0; v < 3; ++v) {
    for (int u = 0; u < 5; ++u) {d.push_back(1.0f + u);}
  }
  sensor_msgs::msg::PointCloud2 cloud;
  ASSERT_TRUE(depthToCloud(metresImage(5, 3, d), intrinsics(1.0, 0.0, 0.0), 2, 30.0, cloud));
  EXPECT_EQ(cloud.width, 3u);
  EXPECT_EQ(cloud.height, 2u);
  const auto p = points(cloud);
  ASSERT_EQ(p.size(), 6u);
  EXPECT_FLOAT_EQ(p[1][2], 3.0f);  // column 2
  EXPECT_FLOAT_EQ(p[2][2], 5.0f);  // column 4
  EXPECT_FLOAT_EQ(p[4][1], 2.0f * 3.0f);  // row 2, column 2: y = 2 * 3 / 1
}

TEST(DepthCloud, PixelsWithNoDepthAreNaN)
{
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const auto img = metresImage(5, 1, {0.0f, inf, nan, 40.0f, 3.0f});
  sensor_msgs::msg::PointCloud2 cloud;
  ASSERT_TRUE(depthToCloud(img, intrinsics(1.0, 0.0, 0.0), 1, 30.0, cloud));
  const auto p = points(cloud);
  ASSERT_EQ(p.size(), 5u);
  for (int i = 0; i < 4; ++i) {EXPECT_TRUE(std::isnan(p[i][2])) << i;}  // 40 m: past max_range
  EXPECT_FLOAT_EQ(p[4][2], 3.0f);
}

TEST(DepthCloud, MillimetreImagesAndKWithoutP)
{
  sensor_msgs::msg::Image img;
  img.width = 2;
  img.height = 1;
  img.encoding = "16UC1";
  img.step = 4;
  const uint16_t mm[2] = {0, 2500};
  img.data.resize(4);
  std::memcpy(img.data.data(), mm, 4);
  auto info = intrinsics(2.0, 0.0, 0.0);
  info.p.fill(0.0);  // only K
  sensor_msgs::msg::PointCloud2 cloud;
  ASSERT_TRUE(depthToCloud(img, info, 1, 30.0, cloud));
  const auto p = points(cloud);
  EXPECT_TRUE(std::isnan(p[0][2]));
  EXPECT_FLOAT_EQ(p[1][2], 2.5f);
  EXPECT_FLOAT_EQ(p[1][0], 1.0f * 2.5f / 2.0f);
}

TEST(DepthCloud, RefusesWhatItCannotUse)
{
  sensor_msgs::msg::PointCloud2 cloud;
  std::string why;
  auto img = metresImage(2, 1, {1.0f, 1.0f});
  img.encoding = "rgb8";
  EXPECT_FALSE(depthToCloud(img, intrinsics(1.0, 0.0, 0.0), 1, 30.0, cloud, &why));
  EXPECT_NE(why.find("encoding"), std::string::npos);
  img = metresImage(2, 1, {1.0f, 1.0f});
  img.data.resize(4);  // one pixel short
  EXPECT_FALSE(depthToCloud(img, intrinsics(1.0, 0.0, 0.0), 1, 30.0, cloud, &why));
  img = metresImage(2, 1, {1.0f, 1.0f});
  sensor_msgs::msg::CameraInfo none;
  EXPECT_FALSE(depthToCloud(img, none, 1, 30.0, cloud, &why));
}
