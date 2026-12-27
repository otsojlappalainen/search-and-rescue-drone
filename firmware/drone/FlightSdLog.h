#pragma once

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/stat.h>
#include <unistd.h>

namespace sar {

// SD.begin() mounts FatFs at /sd. Use the VFS directly so we can detect a
// failed sync as well as a short write. Only the Arduino loop accesses SPI.
class FlightSdLog {
 public:
  static constexpr size_t kFileLimit = 2 * 1024 * 1024;

  bool start() {
    // Atomically reserve a new session. Never reuse or trim another flight.
    for (unsigned index = 1; index <= 99999; ++index) {
      snprintf(directory_, sizeof(directory_), "/sd/SAR%05u", index);
      if (::mkdir(directory_, 0755) == 0) {
        enabled_ = true;
        state_ = "ready";
        return true;
      }
      if (errno != EEXIST) break;
    }
    directory_[0] = '\0';
    return fail("directory_error");
  }

  bool append(const uint8_t *buf, size_t length) {
    if (!enabled_ || !length) return false;
    if (!buf || length > kFileLimit) return fail("invalid_block");
    if (fileBytes_ + length > kFileLimit) {
      if (fileIndex_ == 9999) return fail("session_full");
      ++fileIndex_;
      fileBytes_ = 0;
    }
    char path[40];
    snprintf(path, sizeof(path), "%s/log_%04u.bin", directory_, fileIndex_);
    const int flags = O_WRONLY | (fileBytes_ ? O_APPEND : (O_CREAT | O_EXCL));
    const int fd = ::open(path, flags, 0644);
    if (fd < 0) return fail("open_error");
    // A changed file or a swapped card must not receive the next block.
    const bool ok = ::lseek(fd, 0, SEEK_END) == static_cast<off_t>(fileBytes_) &&
                    ::write(fd, buf, length) == static_cast<ssize_t>(length) &&
                    ::fsync(fd) == 0;
    const int closed = ::close(fd);
    if (!ok || closed != 0) return fail("write_error");
    fileBytes_ += length;
    written_ += length;
    return true;
  }

  const char *state() const { return state_; }
  const char *directory() const { return directory_[0] ? directory_ + 3 : ""; }
  bool enabled() const { return enabled_; }
  uint64_t written() const { return written_; }

 private:
  bool fail(const char *state) {
    state_ = state;
    enabled_ = false;
    return false;
  }

  const char *state_ = "not_mounted";
  char directory_[16] = {};
  bool enabled_ = false;
  unsigned fileIndex_ = 1;
  size_t fileBytes_ = 0;
  uint64_t written_ = 0;
};

}  // namespace sar
