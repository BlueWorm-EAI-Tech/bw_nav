#ifndef ROBOT_SELF_FILTER_ACQUISITION_TF_H_
#define ROBOT_SELF_FILTER_ACQUISITION_TF_H_
#include <tf2/buffer_core.h>
#include <std_msgs/msg/header.hpp>
#include <stdexcept>

namespace robot_self_filter
{
// A non-blocking exact-time lookup. Missing/extrapolated transforms propagate;
// never substitute latest TF, an identity transform or a cached body pose.
inline geometry_msgs::msg::TransformStamped acquisitionTransform(
  tf2::BufferCore &buffer, const std_msgs::msg::Header &header, const std::string &link)
{
  if (header.frame_id.empty() || (header.stamp.sec == 0 && header.stamp.nanosec == 0))
    throw std::invalid_argument("Acquisition TF requires frame and nonzero stamp");
  const auto duration = std::chrono::seconds(header.stamp.sec) +
    std::chrono::nanoseconds(header.stamp.nanosec);
  return buffer.lookupTransform(header.frame_id, link, tf2::TimePoint(duration));
}
}
#endif
