// SPDX-License-Identifier: MIT
// Deterministic zero-copy POSIX ustar .tar virtual archive for streaming rosbag
// directories with exact Content-Length and HTTP Range resume support.
#ifndef UMEONIGIRI_WEBNAV_ROSBAG_ARCHIVE_HPP_
#define UMEONIGIRI_WEBNAV_ROSBAG_ARCHIVE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace umeonigiri_webnav {

class RosbagTarArchive {
 public:
  struct Entry {
    std::filesystem::path fs_path;
    std::string tar_path;
    std::array<char, 512> header{};
    std::uint64_t header_offset = 0;
    std::uint64_t data_offset = 0;
    std::uint64_t file_size = 0;
    std::uint64_t padded_end = 0;
  };

  // Builds a virtual uncompressed ustar tar layout for all regular files under bag_dir.
  // Returns nullopt if bag_dir does not exist or contains no readable regular files.
  static std::optional<RosbagTarArchive> Build(const std::filesystem::path& bag_dir,
                                               const std::string& root_name);

  std::uint64_t total_size() const { return total_size_; }
  std::size_t file_count() const { return entries_.size(); }
  const std::string& etag() const { return etag_; }
  const std::vector<Entry>& entries() const { return entries_; }

 private:
  std::vector<Entry> entries_;
  std::uint64_t total_size_ = 0;
  std::string etag_;
};

// Stateful sequential/random-access reader over a RosbagTarArchive.
// Keeps the currently streamed file descriptor open across consecutive chunks.
class RosbagTarReader {
 public:
  explicit RosbagTarReader(std::shared_ptr<const RosbagTarArchive> archive);
  ~RosbagTarReader();

  RosbagTarReader(const RosbagTarReader&) = delete;
  RosbagTarReader& operator=(const RosbagTarReader&) = delete;

  // Reads up to len bytes starting at byte offset into out.
  // Returns number of bytes read, or 0 on EOF / error (sets *io_error on failure).
  std::size_t ReadAt(std::uint64_t offset, char* out, std::size_t len, bool* io_error = nullptr);

 private:
  void CloseFd();
  bool OpenEntry(std::size_t idx);

  std::shared_ptr<const RosbagTarArchive> archive_;
  int fd_ = -1;
  std::size_t open_idx_ = static_cast<std::size_t>(-1);
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_ROSBAG_ARCHIVE_HPP_
