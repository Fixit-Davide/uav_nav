#include "uav_perception/depth_cloud.hpp"

#include <cmath>
#include <cstdint>
#include <bit>
#include <cstring>
#include <limits>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace uav_perception
{

namespace
{
bool fail(std::string * error, const std::string & why)
{
  if (error) {*error = why;}
  return false;
}
}  // namespace

bool depthToCloud(
  const sensor_msgs::msg::Image & image, const sensor_msgs::msg::CameraInfo & info, int stride,
  double max_range, sensor_msgs::msg::PointCloud2 & out, std::string * error)
{
  const bool metres = image.encoding == "32FC1";
  const bool millimetres = image.encoding == "16UC1" || image.encoding == "mono16";
  if (!metres && !millimetres) {return fail(error, "unsupported encoding " + image.encoding);}
  const size_t bytes_per_pixel = metres ? 4 : 2;
  if (image.width == 0 || image.height == 0 ||
    image.step < image.width * bytes_per_pixel ||
    image.data.size() < static_cast<size_t>(image.step) * image.height)
  {
    return fail(error, "image size does not match its data");
  }
  // Rectified images are projected with P; K when no P was set.
  double fx = info.p[0], fy = info.p[5], cx = info.p[2], cy = info.p[6];
  if (!(fx > 0.0) || !(fy > 0.0)) {fx = info.k[0]; fy = info.k[4]; cx = info.k[2]; cy = info.k[5];}
  if (!(fx > 0.0) || !(fy > 0.0)) {return fail(error, "camera_info has no focal length");}
  const uint32_t s = static_cast<uint32_t>(std::max(1, stride));

  out.header = image.header;
  const uint32_t rows = (image.height + s - 1) / s, cols = (image.width + s - 1) / s;
  sensor_msgs::PointCloud2Modifier mod(out);
  mod.setPointCloud2FieldsByString(1, "xyz");
  mod.resize(static_cast<size_t>(rows) * cols);  // leaves it one row: organized below
  out.height = rows;
  out.width = cols;
  out.row_step = cols * out.point_step;
  out.is_dense = false;
  out.is_bigendian = false;

  const float nan = std::numeric_limits<float>::quiet_NaN();
  // The image's byte order against this machine's.
  const bool swap = (image.is_bigendian != 0) != (std::endian::native == std::endian::big);
  sensor_msgs::PointCloud2Iterator<float> x(out, "x"), y(out, "y"), z(out, "z");
  for (uint32_t v = 0; v < image.height; v += s) {
    const uint8_t * row = image.data.data() + static_cast<size_t>(v) * image.step;
    for (uint32_t u = 0; u < image.width; u += s, ++x, ++y, ++z) {
      double depth;
      const uint8_t * px = row + static_cast<size_t>(u) * bytes_per_pixel;
      if (metres) {
        uint32_t bits;
        std::memcpy(&bits, px, 4);
        if (swap) {bits = __builtin_bswap32(bits);}
        float f;
        std::memcpy(&f, &bits, 4);
        depth = f;
      } else {
        uint16_t mm;
        std::memcpy(&mm, px, 2);
        if (swap) {mm = __builtin_bswap16(mm);}
        depth = mm * 1e-3;
      }
      if (!std::isfinite(depth) || !(depth > 0.0) || depth > max_range) {
        *x = *y = *z = nan;
        continue;
      }
      *x = static_cast<float>((u - cx) * depth / fx);
      *y = static_cast<float>((v - cy) * depth / fy);
      *z = static_cast<float>(depth);
    }
  }
  return true;
}

}  // namespace uav_perception
