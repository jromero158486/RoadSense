#include "roadsense/core/result.hpp"

#include <fmt/format.h>

namespace rs {

const char* to_string(ErrorCode code) noexcept {
  switch (code) {
    case ErrorCode::kIo:
      return "io";
    case ErrorCode::kParse:
      return "parse";
    case ErrorCode::kTruncated:
      return "truncated";
    case ErrorCode::kOutOfRange:
      return "out_of_range";
    case ErrorCode::kInconsistent:
      return "inconsistent";
    case ErrorCode::kMissing:
      return "missing";
    case ErrorCode::kInvalidArgument:
      return "invalid_argument";
  }
  return "unknown";
}

std::string Error::describe() const {
  std::string out = fmt::format("[{}] {}", to_string(code), message);
  if (!path.empty()) {
    out += line > 0 ? fmt::format(" ({}:{})", path, line) : fmt::format(" ({})", path);
  }
  return out;
}

Error make_error(ErrorCode code, std::string message, std::string path, std::size_t line) {
  return Error{code, std::move(message), std::move(path), line};
}

}  // namespace rs
