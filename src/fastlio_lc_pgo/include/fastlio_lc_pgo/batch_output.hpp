#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace fastlio_lc_pgo {

// Stage both outputs beside their destinations. A write failure leaves the
// last export intact; a failed rename rolls back files already published.
class BatchOutput {
 public:
  explicit BatchOutput(const std::filesystem::path& directory) : root_(directory) {
    std::filesystem::create_directories(root_);
    static std::atomic<unsigned long> sequence{0};
    const auto tick = std::chrono::steady_clock::now().time_since_epoch().count();
    stage_ = root_ / (".batch_export_" + std::to_string(tick) + "_" +
                      std::to_string(sequence.fetch_add(1)));
    if (!std::filesystem::create_directory(stage_))
      throw std::runtime_error("cannot create batch staging directory");
  }

  ~BatchOutput() {
    if (cleanup_) {
      std::error_code error;
      std::filesystem::remove_all(stage_, error);
    }
  }
  BatchOutput(const BatchOutput&) = delete;
  BatchOutput& operator=(const BatchOutput&) = delete;

  std::filesystem::path poses() const { return stage_ / names_[0]; }
  std::filesystem::path map() const { return stage_ / names_[1]; }

  void commit() {
    std::array<bool, 2> previous{false, false}, published{false, false};
    for (std::size_t i = 0; i < names_.size(); ++i) {
      const auto source = stage_ / names_[i];
      const auto target = root_ / names_[i];
      if (!std::filesystem::is_regular_file(source) ||
          std::filesystem::file_size(source) == 0)
        throw std::runtime_error("missing/empty staged output: " + source.string());
      if (std::filesystem::exists(target)) {
        if (!std::filesystem::is_regular_file(target))
          throw std::runtime_error("batch output is not a regular file: " + target.string());
        std::filesystem::copy_file(target, backup(i));
        previous[i] = true;
      }
    }
    try {
      for (std::size_t i = 0; i < names_.size(); ++i) {
        std::filesystem::rename(stage_ / names_[i], root_ / names_[i]);
        published[i] = true;
      }
    } catch (const std::exception& error) {
      std::string rollback_error;
      for (std::size_t i = 0; i < names_.size(); ++i) {
        if (!published[i]) continue;
        std::error_code ec;
        if (previous[i])
          std::filesystem::copy_file(backup(i), root_ / names_[i],
              std::filesystem::copy_options::overwrite_existing, ec);
        else
          std::filesystem::remove(root_ / names_[i], ec);
        if (ec) rollback_error += ec.message() + "; ";
      }
      if (!rollback_error.empty()) {
        cleanup_ = false;  // preserve backups for recovery
        throw std::runtime_error(std::string(error.what()) +
            "; rollback failed: " + rollback_error + "backups: " + stage_.string());
      }
      throw;
    }
  }

 private:
  std::filesystem::path backup(std::size_t i) const {
    return stage_ / (names_[i] + ".previous");
  }
  const std::array<std::string, 2> names_{
      "optimized_poses_batch.txt", "map_batch.pcd"};
  std::filesystem::path root_, stage_;
  bool cleanup_{true};
};
}  // namespace fastlio_lc_pgo
