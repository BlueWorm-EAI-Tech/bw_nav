// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once
#include <cstdint>
#include <algorithm>
#include <array>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>
#include <Eigen/Geometry>
#include <sensor_msgs/msg/point_cloud2.hpp>
namespace esdf_work {
// Raw IEEE-754 XYZI words (no PCL padding or float comparisons).
using PointKey = std::array<uint32_t, 4>;
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
inline bool native_big_endian() {
  const uint16_t one = 1;
  return *reinterpret_cast<const uint8_t *>(&one) == 0;
}

inline std::vector<PointKey> point_keys(const Cloud &cloud) {
  constexpr uint64_t kMaxPoints = 200000;
  const auto count = static_cast<uint64_t>(cloud.width) * cloud.height;
  if (count == 0) {
    if (!cloud.data.empty()) throw std::invalid_argument("malformed empty PointCloud2");
    return {};
  }
  if (cloud.point_step == 0 || count > kMaxPoints ||
      static_cast<uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
      static_cast<uint64_t>(cloud.height) * cloud.row_step > cloud.data.size()) {
    throw std::invalid_argument("invalid PointCloud2 size/stride");
  }
  std::array<uint32_t, 4> offsets{};
  const std::array<std::string, 4> names{{"x", "y", "z", "intensity"}};
  for (size_t i = 0; i < names.size(); ++i) {
    auto it = std::find_if(cloud.fields.begin(), cloud.fields.end(),
      [&](const auto &field) { return field.name == names[i]; });
    if (it == cloud.fields.end() || it->datatype != Field::FLOAT32 || it->count != 1 ||
        static_cast<uint64_t>(it->offset) + sizeof(uint32_t) > cloud.point_step) {
      throw std::invalid_argument("invalid XYZI point field: " + names[i]);
    }
    offsets[i] = it->offset;
  }
  const bool swap = native_big_endian() != cloud.is_bigendian;
  std::vector<PointKey> keys;
  keys.reserve(count);
  for (uint32_t r = 0; r < cloud.height; ++r) {
    for (uint32_t c = 0; c < cloud.width; ++c) {
      const uint8_t *p = cloud.data.data() + size_t{r} * cloud.row_step + size_t{c} * cloud.point_step;
      PointKey key{};
      for (size_t i = 0; i < offsets.size(); ++i) {
        std::array<uint8_t, 4> bytes;
        std::copy_n(p + offsets[i], bytes.size(), bytes.begin());
        if (swap) std::reverse(bytes.begin(), bytes.end());
        std::memcpy(&key[i], bytes.data(), bytes.size());
      }
      keys.push_back(key);
    }
  }
  return keys;
}

inline std::vector<Eigen::Vector3d> endpoints(const std::vector<PointKey> &keys) {
  std::vector<Eigen::Vector3d> points;
  points.reserve(keys.size());
  for (const auto &key : keys) {
    std::array<float, 3> xyz;
    std::memcpy(xyz.data(), key.data(), xyz.size() * sizeof(float));
    points.emplace_back(xyz[0], xyz[1], xyz[2]);
  }
  return points;
}

}  // namespace esdf_work
