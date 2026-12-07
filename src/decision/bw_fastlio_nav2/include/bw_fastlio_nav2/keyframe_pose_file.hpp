#ifndef BW_FASTLIO_NAV2__KEYFRAME_POSE_FILE_HPP_
#define BW_FASTLIO_NAV2__KEYFRAME_POSE_FILE_HPP_

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

namespace bw_fastlio_nav2 {

struct KeyframePoseRow {
  std::uint64_t id;
  std::array<double, 12> matrix;
  std::size_t line;
};

struct KeyframePoseFile {
  bool indexed = false;
  std::vector<KeyframePoseRow> rows;
};

// Batch exports use ID + twelve row-major values. Legacy KITTI files have
// twelve values and implicit IDs starting at zero. Never mix row formats.
inline KeyframePoseFile read_keyframe_poses(const std::filesystem::path &path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open pose file: " + path.string());

  KeyframePoseFile poses;
  bool format_known = false;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(input, line)) {
    ++line_number;
    const auto first = line.find_first_not_of(" \t\r");
    const auto location = path.string() + ":" + std::to_string(line_number);
    if (first != std::string::npos && line[first] == '#') {
      std::istringstream header(line.substr(first + 1));
      std::string field;
      if (header >> field && field == "keyframe_id") {
        if (format_known && !poses.indexed) {
          throw std::runtime_error("unexpected indexed pose header at " + location);
        }
        poses.indexed = true;
        format_known = true;
      }
      continue;
    }

    std::istringstream stream(line);
    std::vector<std::string> fields;
    for (std::string field; stream >> field;) fields.push_back(field);
    if (!format_known && (fields.size() == 12 || fields.size() == 13)) {
      poses.indexed = fields.size() == 13;
      format_known = true;
    }
    const std::size_t offset = poses.indexed ? 1 : 0;
    if (fields.size() != 12 + offset) {
      throw std::runtime_error("invalid 3x4 pose row " + std::to_string(line_number) +
                               " in " + path.string() + "; expected " +
                               (poses.indexed ? "an ID and 12 values" : "12 values"));
    }

    KeyframePoseRow row{poses.rows.size(), {}, line_number};
    if (poses.indexed) {
      const auto &token = fields.front();
      const auto end = token.data() + token.size();
      const auto parsed = std::from_chars(token.data(), end, row.id);
      if (parsed.ec != std::errc{} || parsed.ptr != end) {
        throw std::runtime_error("invalid keyframe ID at " + location);
      }
    }
    for (std::size_t i = 0; i < row.matrix.size(); ++i) {
      std::istringstream number(fields[i + offset]);
      number.imbue(std::locale::classic());
      char extra;
      if (!(number >> row.matrix[i]) || number >> extra || !std::isfinite(row.matrix[i])) {
        throw std::runtime_error("invalid pose value at " + location);
      }
    }
    poses.rows.push_back(row);
  }
  if (input.bad()) throw std::runtime_error("failed reading pose file: " + path.string());
  if (poses.rows.empty()) throw std::runtime_error("pose file is empty: " + path.string());
  if (poses.indexed) {
    std::sort(poses.rows.begin(), poses.rows.end(), [](const auto &a, const auto &b) {
      return a.id < b.id;
    });
    const auto duplicate = std::adjacent_find(poses.rows.begin(), poses.rows.end(),
        [](const auto &a, const auto &b) { return a.id == b.id; });
    if (duplicate != poses.rows.end()) {
      throw std::runtime_error("duplicate keyframe ID " + std::to_string(duplicate->id) +
                               " in " + path.string());
    }
  }
  return poses;
}

// Projection uses all valid trajectory seeds, even if a scan was missing.
inline std::vector<std::array<double, 2>> read_keyframe_xy(const std::filesystem::path &path) {
  const auto poses = read_keyframe_poses(path);
  std::vector<std::array<double, 2>> seeds;
  seeds.reserve(poses.rows.size());
  for (const auto &pose : poses.rows) seeds.push_back({pose.matrix[3], pose.matrix[7]});
  return seeds;
}

}  // namespace bw_fastlio_nav2

#endif  // BW_FASTLIO_NAV2__KEYFRAME_POSE_FILE_HPP_
