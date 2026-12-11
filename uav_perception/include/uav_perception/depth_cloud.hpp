// A depth image turned into a point cloud inside the perception node (the role of
// depth_image_proc's PointCloudXyzNode, which ran in a container of its own): the image
// comes in, not a cloud four times its size, and the cloud is thinned on the way.
#ifndef UAV_PERCEPTION__DEPTH_CLOUD_HPP_
#define UAV_PERCEPTION__DEPTH_CLOUD_HPP_

#include <string>

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace uav_perception
{

// The organized cloud (x, y, z float32, in the image's optical frame, the image's header) of
// every stride-th pixel of every stride-th row of a depth image: 32FC1 in metres or 16UC1 in
// millimetres (REP 118), projected with the camera's intrinsics (P, or K when P is unset).
// A pixel with no depth (0, NaN, +-inf) or farther than max_range is a NaN point, as
// depth_image_proc makes it. Returns false, with the reason in *error, if the image cannot
// be used (encoding, size, intrinsics).
bool depthToCloud(
  const sensor_msgs::msg::Image & image, const sensor_msgs::msg::CameraInfo & info, int stride,
  double max_range, sensor_msgs::msg::PointCloud2 & out, std::string * error = nullptr);

}  // namespace uav_perception

#endif  // UAV_PERCEPTION__DEPTH_CLOUD_HPP_
