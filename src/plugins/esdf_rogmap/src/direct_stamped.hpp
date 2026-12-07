// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <cstdint>

namespace esdf_work {

// All arguments share either the local steady domain (elapsed) or the sensor
// acquisition domain (source/odom). Never compare a LiDAR stamp to host epoch.
inline bool direct_source_fresh(int64_t elapsed_ns, int64_t source_ns,
                                int64_t odom_ns, int64_t max_age_ns) {
  if (elapsed_ns < 0 || elapsed_ns > max_age_ns || source_ns <= 0) return false;
  if (odom_ns <= 0) return true;  // Source-time TF remains independently required.
  return source_ns >= odom_ns ? source_ns - odom_ns <= max_age_ns
                              : odom_ns - source_ns <= max_age_ns;
}

}  // namespace esdf_work
