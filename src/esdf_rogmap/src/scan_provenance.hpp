// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace esdf_work {

// Raw IEEE-754 XYZI words (no PCL padding or float comparisons).
using PointKey = std::array<uint32_t, 4>;

inline bool ordered_subset(const std::vector<PointKey> &subset,
                           const std::vector<PointKey> &full) {
  auto next = subset.begin();
  for (const auto &key : full) {
    if (next == subset.end()) break;
    if (key == *next) ++next;
  }
  return next == subset.end();
}

struct Publication {
  int64_t write_ns;   // DDS source write timestamp (system-clock domain).
  int64_t header_ns;  // ROS header: host/sim for live, LiDAR for FOV/registered.
};

// Association is an interval *uniqueness* check, never nearest-neighbor or
// an estimated cross-clock offset. Queue arrival order is immaterial. The
// caller verifies writer identity, buffers deliveries for reordering, bounds
// queue lifetime, and checks the ordered XYZI payload witness independently.
inline std::optional<size_t> stamp_candidate(const Publication &live,
                                             const std::vector<Publication> &other_live,
                                             const std::vector<Publication> &fov,
                                             const std::vector<Publication> &registered,
                                             int64_t pair_window, int64_t raw_window,
                                             bool live_header_on_system_clock = false) {
  if (live.write_ns <= 0 || live.header_ns <= 0) return {};
  std::optional<size_t> found;
  for (size_t i = 0; i < fov.size(); ++i) {
    const auto &sample = fov[i];
    if (sample.write_ns <= live.write_ns || sample.write_ns - live.write_ns > pair_window) continue;
    if (found) return {};
    found = i;
  }
  if (!found) return {};
  const auto &sibling = fov[*found];
  for (const auto &other : other_live) {
    if (other.write_ns <= 0) continue;
    if (other.write_ns <= sibling.write_ns && sibling.write_ns - other.write_ns <= pair_window)
      return {};  // Could describe a different live cloud, even if content happens to agree.
  }
  size_t prior_count = 0;
  bool same_source = false;
  for (const auto &raw : registered) {
    if (raw.write_ns <= 0 || raw.write_ns >= live.write_ns || live.write_ns - raw.write_ns > raw_window) continue;
    ++prior_count;
    const bool plausible_receive = !live_header_on_system_clock ||
      (raw.write_ns <= live.header_ns && live.header_ns <= live.write_ns);
    same_source = same_source || (plausible_receive && sibling.header_ns > 0 && raw.header_ns == sibling.header_ns);
  }
  if (prior_count != 1 || !same_source) return {};
  return found;
}

}  // namespace esdf_work
