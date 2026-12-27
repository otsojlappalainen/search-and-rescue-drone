#pragma once

#include <stddef.h>

namespace sar {

// Accept a whole ASCII line ending in LF or CRLF. A malformed or truncated
// command must never turn into a valid command by dropping individual bytes.
class UsbLine {
 public:
  void reset() { len_ = 0; cr_ = bad_ = false; }
  const char *push(int c) {
    if (c == '\n') {
      buf_[len_] = 0;
      bool ok = len_ != 0 && !bad_;
      reset();
      return ok ? buf_ : nullptr;
    }
    if (cr_) bad_ = true;
    if (c == '\r') cr_ = true;
    else if (c < 32 || c > 126 || len_ >= sizeof(buf_) - 1) bad_ = true;
    else buf_[len_++] = char(c);
    return nullptr;
  }
 private:
  char buf_[64] = {};
  size_t len_ = 0;
  bool cr_ = false;
  bool bad_ = false;
};

}  // namespace sar
