// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/rosbag_archive.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <system_error>

namespace umeonigiri_webnav {
namespace {

constexpr std::uint64_t kTarBlock = 512;
constexpr std::uint64_t kTarEofTrailer = 1024;

std::uint64_t RoundUp512(std::uint64_t n) {
  return (n + kTarBlock - 1) & ~(kTarBlock - 1);
}

void WriteOctal(char* dst, std::size_t width, std::uint64_t val) {
  // Standard ustar octal field: width-1 octal digits followed by NUL.
  std::memset(dst, '0', width - 1);
  dst[width - 1] = '\0';
  for (std::size_t i = width - 1; i > 0 && val > 0; --i) {
    dst[i - 1] = static_cast<char>('0' + (val & 7u));
    val >>= 3;
  }
}

void WriteTarSize(char* dst, std::size_t width, std::uint64_t val) {
  // Standard octal fits up to 8 GiB - 1 (11 octal digits); use GNU base-256 above that.
  constexpr std::uint64_t kMaxOctalSize = (1ULL << 33) - 1;
  if (val <= kMaxOctalSize) {
    WriteOctal(dst, width, val);
    return;
  }
  std::memset(dst, 0, width);
  dst[0] = static_cast<char>(0x80);
  for (std::size_t i = width; i > 1 && val > 0; --i) {
    dst[i - 1] = static_cast<char>(val & 0xFFu);
    val >>= 8;
  }
}

bool BuildUstarHeader(const std::string& tar_path, std::uint64_t file_size,
                      std::uint64_t mtime_sec, std::uint32_t mode,
                      std::array<char, 512>* out) {
  out->fill('\0');
  char* h = out->data();

  // Split path into ustar prefix (<= 155) and name (<= 100) if longer than 100 bytes.
  if (tar_path.size() <= 100) {
    std::memcpy(h + 0, tar_path.data(), tar_path.size());
  } else {
    const std::size_t split = tar_path.rfind('/', 155);
    if (split == std::string::npos || split == 0 || split > 155) {
      return false;
    }
    const std::size_t name_len = tar_path.size() - (split + 1);
    if (name_len == 0 || name_len > 100) {
      return false;
    }
    std::memcpy(h + 345, tar_path.data(), split);
    std::memcpy(h + 0, tar_path.data() + split + 1, name_len);
  }

  WriteOctal(h + 100, 8, mode & 0777u);
  WriteOctal(h + 108, 8, 0);
  WriteOctal(h + 116, 8, 0);
  WriteTarSize(h + 124, 12, file_size);
  WriteOctal(h + 136, 12, mtime_sec);

  // Checksum field must be spaces while summing.
  std::memset(h + 148, ' ', 8);
  h[156] = '0';  // Regular file
  std::memcpy(h + 257, "ustar", 6);
  h[263] = '0';
  h[264] = '0';

  std::uint64_t sum = 0;
  for (std::size_t i = 0; i < 512; ++i) {
    sum += static_cast<unsigned char>(h[i]);
  }
  WriteOctal(h + 148, 7, sum);
  h[155] = ' ';
  return true;
}

void Fnv1aMix(std::uint64_t* hash, const void* data, std::size_t len) {
  const auto* bytes = static_cast<const unsigned char*>(data);
  for (std::size_t i = 0; i < len; ++i) {
    *hash ^= bytes[i];
    *hash *= 1099511628211ULL;
  }
}

}  // namespace

std::optional<RosbagTarArchive> RosbagTarArchive::Build(const std::filesystem::path& bag_dir,
                                                        const std::string& root_name) {
  std::error_code ec;
  if (!std::filesystem::exists(bag_dir, ec) || !std::filesystem::is_directory(bag_dir, ec)) {
    return std::nullopt;
  }

  struct RawFile {
    std::filesystem::path fs_path;
    std::string rel_path;
    std::uint64_t size = 0;
    std::uint64_t mtime_sec = 0;
    std::uint32_t mode = 0644;
  };

  std::vector<RawFile> files;
  for (const auto& entry : std::filesystem::recursive_directory_iterator(
           bag_dir, std::filesystem::directory_options::skip_permission_denied, ec)) {
    if (ec) break;
    if (entry.is_symlink(ec) || !entry.is_regular_file(ec)) {
      continue;
    }
    struct stat st{};
    if (::stat(entry.path().c_str(), &st) != 0 || !S_ISREG(st.st_mode)) {
      continue;
    }
    const auto rel = std::filesystem::relative(entry.path(), bag_dir, ec);
    if (ec || rel.empty()) continue;
    const std::string rel_generic = rel.generic_string();
    if (rel_generic.empty() || rel_generic.front() == '/' ||
        rel_generic.find("..") != std::string::npos) {
      continue;
    }
    RawFile rf;
    rf.fs_path = entry.path();
    rf.rel_path = rel_generic;
    rf.size = static_cast<std::uint64_t>(st.st_size);
    rf.mtime_sec = st.st_mtime > 0 ? static_cast<std::uint64_t>(st.st_mtime) : 0;
    rf.mode = static_cast<std::uint32_t>(st.st_mode & 0777u);
    files.push_back(std::move(rf));
  }

  if (files.empty()) {
    return std::nullopt;
  }

  std::sort(files.begin(), files.end(),
            [](const RawFile& a, const RawFile& b) { return a.rel_path < b.rel_path; });

  RosbagTarArchive archive;
  archive.entries_.reserve(files.size());
  std::uint64_t cursor = 0;
  std::uint64_t hash = 14695981039346656037ULL;

  for (const auto& f : files) {
    Entry e;
    e.fs_path = f.fs_path;
    e.tar_path = root_name + "/" + f.rel_path;
    if (!BuildUstarHeader(e.tar_path, f.size, f.mtime_sec, f.mode, &e.header)) {
      return std::nullopt;
    }
    e.header_offset = cursor;
    e.data_offset = cursor + kTarBlock;
    e.file_size = f.size;
    e.padded_end = e.data_offset + RoundUp512(f.size);
    cursor = e.padded_end;

    Fnv1aMix(&hash, e.tar_path.data(), e.tar_path.size());
    Fnv1aMix(&hash, &f.size, sizeof(f.size));
    Fnv1aMix(&hash, &f.mtime_sec, sizeof(f.mtime_sec));
    archive.entries_.push_back(std::move(e));
  }

  archive.total_size_ = cursor + kTarEofTrailer;
  std::ostringstream oss;
  oss << std::hex << std::setw(16) << std::setfill('0') << hash << "-" << std::dec
      << archive.total_size_;
  archive.etag_ = oss.str();
  return archive;
}

RosbagTarReader::RosbagTarReader(std::shared_ptr<const RosbagTarArchive> archive)
    : archive_(std::move(archive)) {}

RosbagTarReader::~RosbagTarReader() { CloseFd(); }

void RosbagTarReader::CloseFd() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  open_idx_ = static_cast<std::size_t>(-1);
}

bool RosbagTarReader::OpenEntry(std::size_t idx) {
  if (open_idx_ == idx && fd_ >= 0) {
    return true;
  }
  CloseFd();
  const auto& path = archive_->entries()[idx].fs_path;
  fd_ = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd_ < 0) {
    return false;
  }
  // Hint sequential access to kernel readahead for large .mcap files.
  (void)::posix_fadvise(fd_, 0, 0, POSIX_FADV_SEQUENTIAL);
  open_idx_ = idx;
  return true;
}

std::size_t RosbagTarReader::ReadAt(std::uint64_t offset, char* out, std::size_t len,
                                    bool* io_error) {
  if (io_error) *io_error = false;
  if (!archive_ || offset >= archive_->total_size() || len == 0) {
    return 0;
  }
  const std::uint64_t remaining_total = archive_->total_size() - offset;
  std::size_t to_read = static_cast<std::size_t>(
      std::min<std::uint64_t>(len, remaining_total));
  std::size_t written = 0;

  const auto& entries = archive_->entries();
  while (written < to_read) {
    const std::uint64_t pos = offset + written;
    const std::size_t need = to_read - written;

    // Locate the first entry whose padded_end > pos.
    auto it = std::upper_bound(
        entries.begin(), entries.end(), pos,
        [](std::uint64_t p, const RosbagTarArchive::Entry& e) { return p < e.padded_end; });

    if (it == entries.end()) {
      // Inside the trailing 1024-byte EOF zero blocks.
      std::memset(out + written, 0, need);
      written += need;
      break;
    }

    const std::size_t idx = static_cast<std::size_t>(it - entries.begin());
    const auto& entry = *it;

    if (pos < entry.data_offset) {
      // Inside the 512-byte ustar header.
      const std::size_t hdr_off = static_cast<std::size_t>(pos - entry.header_offset);
      const std::size_t chunk = std::min(need, static_cast<std::size_t>(kTarBlock) - hdr_off);
      std::memcpy(out + written, entry.header.data() + hdr_off, chunk);
      written += chunk;
    } else if (pos < entry.data_offset + entry.file_size) {
      // Inside file payload.
      if (!OpenEntry(idx)) {
        if (io_error) *io_error = true;
        return 0;
      }
      const std::uint64_t file_off = pos - entry.data_offset;
      const std::uint64_t file_rem = entry.file_size - file_off;
      const std::size_t chunk = static_cast<std::size_t>(std::min<std::uint64_t>(need, file_rem));
      std::size_t got = 0;
      while (got < chunk) {
        const ssize_t n = ::pread(fd_, out + written + got, chunk - got,
                                  static_cast<off_t>(file_off + got));
        if (n < 0) {
          if (errno == EINTR) continue;
          if (io_error) *io_error = true;
          return 0;
        }
        if (n == 0) {
          // File shrank unexpectedly; fail loudly rather than corrupting tar framing.
          if (io_error) *io_error = true;
          return 0;
        }
        got += static_cast<std::size_t>(n);
      }
      written += got;
    } else {
      // Zero padding to the next 512-byte boundary.
      const std::uint64_t pad_rem = entry.padded_end - pos;
      const std::size_t chunk = static_cast<std::size_t>(std::min<std::uint64_t>(need, pad_rem));
      std::memset(out + written, 0, chunk);
      written += chunk;
    }
  }
  return written;
}

}  // namespace umeonigiri_webnav
