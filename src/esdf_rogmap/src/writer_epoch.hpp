// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace esdf_work {

enum class WriterTopic { live, fov, registered };
enum class WriterAdmission { accept, reject, conflict };

// Cyclone Humble takes expose a 64-bit publication handle, whereas discovery
// exposes a DDS GUID. Without a public RMW reader handle to resolve it directly,
// pin the token only while both discovery and DDS report a single writer.
// Other RMWs still require message/graph GID equality.
template<std::size_t GidSize>
class WriterEpoch {
 public:
  using Gid = std::array<uint8_t, GidSize>;
  using Graph = std::array<Gid, 3>;

  explicit WriterEpoch(bool cyclone = false) : cyclone_(cyclone) {}

  // The caller supplies no graph when any topic lacks a unique, matched writer
  // or live/FOV owner metadata disagrees. Return true when buffered data must
  // be discarded. Missing/ambiguous discovery does not itself allow rebinding.
  bool observe_graph(const std::optional<Graph> &graph) {
    const bool valid = graph && std::all_of(graph->begin(), graph->end(), nonzero);
    bool changed = active_ != valid;
    active_ = valid;
    if (!active_) return changed;
    for (std::size_t i = 0; i < graph->size(); ++i) {
      auto &slot = slots_[i];
      if (slot.endpoint != (*graph)[i]) {
        slot = Slot{(*graph)[i], {}, false};
        changed = true;
      }
    }
    return changed;
  }

  bool ready() const {
    return active_ && std::none_of(slots_.begin(), slots_.end(),
      [](const auto &slot) { return slot.conflict; });
  }

  WriterAdmission admit(WriterTopic topic, const Gid &token) {
    if (!ready()) return WriterAdmission::reject;
    auto &slot = slots_[static_cast<std::size_t>(topic)];
    if (!cyclone_) {
      return token == slot.endpoint ? WriterAdmission::accept : WriterAdmission::reject;
    }
    if ((token != slot.endpoint && !cyclone_handle(token)) ||
        (slot.token && *slot.token != token)) {
      slot.conflict = true;
      return WriterAdmission::conflict;
    }
    slot.token = token;
    return WriterAdmission::accept;
  }

 private:
  struct Slot {
    Gid endpoint{};
    std::optional<Gid> token;
    bool conflict{};
  };

  static bool nonzero(const Gid &gid) {
    return std::any_of(gid.begin(), gid.end(), [](uint8_t b) { return b != 0; });
  }

  static bool cyclone_handle(const Gid &gid) {
    static_assert(GidSize >= 16, "Expected storage for a DDS GUID");
    const auto suffix = gid.begin() + sizeof(uint64_t);
    return std::any_of(gid.begin(), suffix, [](uint8_t b) { return b != 0; }) &&
      std::all_of(suffix, gid.end(), [](uint8_t b) { return b == 0; });
  }

  bool cyclone_;
  bool active_{};
  std::array<Slot, 3> slots_{};
};

}  // namespace esdf_work
