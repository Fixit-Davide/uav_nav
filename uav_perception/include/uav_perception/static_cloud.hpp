// The scan without the points of moving objects, for the map server (static_points).
#ifndef UAV_PERCEPTION__STATIC_CLOUD_HPP_
#define UAV_PERCEPTION__STATIC_CLOUD_HPP_

#include <cstdint>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>

namespace uav_perception
{

// `msg` with the points flagged in `drop` (one flag per point, row by row) taken out. The
// layout is kept: their x, y and z become NaN, which carries no information (REP 117), so an
// organized lidar cloud stays organized and the map server still finds the rays that
// returned nothing in it. A cloud whose x, y, z are not float32 has its points removed
// instead (one row). Returns how many were taken out.
size_t withoutPoints(
  const sensor_msgs::msg::PointCloud2 & msg, const std::vector<uint8_t> & drop,
  sensor_msgs::msg::PointCloud2 & out);

}  // namespace uav_perception

#endif  // UAV_PERCEPTION__STATIC_CLOUD_HPP_
