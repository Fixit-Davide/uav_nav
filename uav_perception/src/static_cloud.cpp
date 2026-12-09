#include "uav_perception/static_cloud.hpp"

#include <cstring>
#include <limits>
#include <string>

namespace uav_perception
{

size_t withoutPoints(
  const sensor_msgs::msg::PointCloud2 & msg, const std::vector<uint8_t> & drop,
  sensor_msgs::msg::PointCloud2 & out)
{
  const size_t n = static_cast<size_t>(msg.width) * msg.height;
  size_t removed = 0;
  for (size_t i = 0; i < n && i < drop.size(); ++i) {removed += drop[i] != 0;}
  out.header = msg.header;
  out.fields = msg.fields;
  out.is_bigendian = msg.is_bigendian;
  out.point_step = msg.point_step;
  if (removed == 0) {
    out.height = msg.height;
    out.width = msg.width;
    out.row_step = msg.row_step;
    out.is_dense = msg.is_dense;
    out.data = msg.data;
    return 0;
  }
  // Offsets of float32 x, y, z.
  int off[3] = {-1, -1, -1};
  const char * names[3] = {"x", "y", "z"};
  for (const auto & f : msg.fields) {
    for (int a = 0; a < 3; ++a) {
      if (f.name == names[a] && f.datatype == sensor_msgs::msg::PointField::FLOAT32 && f.count == 1) {
        off[a] = static_cast<int>(f.offset);
      }
    }
  }
  const size_t step = msg.point_step;
  if (off[0] >= 0 && off[1] >= 0 && off[2] >= 0) {
    out.height = msg.height;
    out.width = msg.width;
    out.row_step = msg.row_step;
    out.is_dense = false;
    out.data = msg.data;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (size_t i = 0; i < n && i < drop.size(); ++i) {
      if (!drop[i]) {continue;}
      const size_t row = msg.width ? i / msg.width : 0, col = msg.width ? i % msg.width : 0;
      uint8_t * p = out.data.data() + row * msg.row_step + col * step;
      for (int a = 0; a < 3; ++a) {std::memcpy(p + off[a], &nan, sizeof(float));}
    }
    return removed;
  }
  // Not float32 x, y, z: take the points out (one row).
  out.height = 1;
  out.width = static_cast<uint32_t>(n - removed);
  out.row_step = out.width * out.point_step;
  out.is_dense = msg.is_dense;
  out.data.resize(static_cast<size_t>(out.row_step));
  uint8_t * dst = out.data.data();
  for (size_t i = 0; i < n; ++i) {
    if (i < drop.size() && drop[i]) {continue;}
    const size_t row = msg.width ? i / msg.width : 0, col = msg.width ? i % msg.width : 0;
    std::memcpy(dst, msg.data.data() + row * msg.row_step + col * step, step);
    dst += step;
  }
  return removed;
}

}  // namespace uav_perception
