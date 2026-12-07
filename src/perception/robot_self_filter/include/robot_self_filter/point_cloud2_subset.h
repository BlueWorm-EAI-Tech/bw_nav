#ifndef ROBOT_SELF_FILTER_POINT_CLOUD2_SUBSET_H_
#define ROBOT_SELF_FILTER_POINT_CLOUD2_SUBSET_H_

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <stdexcept>

namespace robot_self_filter
{
// Decode only coordinates. All retained point records (including unknown fields,
// alignment bytes and NaN payloads) are copied verbatim in row-major input order.
inline sensor_msgs::msg::PointCloud2 selectPointCloud2(
  const sensor_msgs::msg::PointCloud2 &input,
  const std::function<bool(double, double, double)> &keep,
  bool organized = false, bool zero_removed = false)
{
  using Field = sensor_msgs::msg::PointField;
  std::array<Field, 3> xyz;
  const std::array<std::string, 3> names{{"x", "y", "z"}};
  for (size_t axis = 0; axis < 3; ++axis)
  {
    auto it = std::find_if(input.fields.begin(), input.fields.end(),
      [&](const Field &field) { return field.name == names[axis]; });
    if (it == input.fields.end() || it->count != 1 ||
      (it->datatype != Field::FLOAT32 && it->datatype != Field::FLOAT64))
      throw std::invalid_argument("PointCloud2 requires scalar FLOAT32/FLOAT64 x/y/z");
    xyz[axis] = *it;
    const size_t bytes = it->datatype == Field::FLOAT32 ? 4 : 8;
    if (size_t(it->offset) + bytes > input.point_step)
      throw std::invalid_argument("PointCloud2 coordinate exceeds point_step");
  }
  if (uint64_t(input.width) * input.point_step > input.row_step ||
    uint64_t(input.row_step) * input.height > input.data.size())
    throw std::invalid_argument("PointCloud2 row/data layout is truncated");
  sensor_msgs::msg::PointCloud2 output = input;
  if (!organized) output.data.clear();
  uint32_t count = 0;
  const uint16_t endian_probe = 1;
  const bool native_big = *reinterpret_cast<const uint8_t *>(&endian_probe) == 0;
  auto read = [&](const uint8_t *ptr, const Field &field) {
    std::array<uint8_t, 8> bytes{};
    const size_t size = field.datatype == Field::FLOAT32 ? 4 : 8;
    std::copy_n(ptr + field.offset, size, bytes.begin());
    if (input.is_bigendian != native_big) std::reverse(bytes.begin(), bytes.begin() + size);
    if (size == 4) { float value; std::memcpy(&value, bytes.data(), 4); return double(value); }
    double value; std::memcpy(&value, bytes.data(), 8); return value;
  };
  for (uint32_t row = 0; row < input.height; ++row)
    for (uint32_t col = 0; col < input.width; ++col)
    {
      const size_t offset = size_t(row) * input.row_step + size_t(col) * input.point_step;
      const auto *point = input.data.data() + offset;
      if (keep(read(point, xyz[0]), read(point, xyz[1]), read(point, xyz[2])))
      {
        ++count;
        if (!organized) output.data.insert(output.data.end(), point, point + input.point_step);
      }
      else if (organized)
      {
        for (const auto &field : xyz)
        {
          std::array<uint8_t, 8> bytes{};
          const size_t size = field.datatype == Field::FLOAT32 ? 4 : 8;
          if (size == 4) { float value = zero_removed ? 0.F : std::numeric_limits<float>::quiet_NaN(); std::memcpy(bytes.data(), &value, 4); }
          else { double value = zero_removed ? 0. : std::numeric_limits<double>::quiet_NaN(); std::memcpy(bytes.data(), &value, 8); }
          if (input.is_bigendian != native_big) std::reverse(bytes.begin(), bytes.begin() + size);
          std::copy_n(bytes.begin(), size, output.data.begin() + offset + field.offset);
        }
        if (!zero_removed) output.is_dense = false;
      }
    }
  if (!organized)
  {
    output.height = 1;
    output.width = count;
    output.row_step = count * output.point_step;
  }
  return output;
}
}  // namespace robot_self_filter
#endif
