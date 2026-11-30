#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <variant>

namespace rs {

enum class ErrorCode {
  kIo,               // file missing / unreadable / unwritable
  kParse,            // token cannot be parsed as the expected type
  kTruncated,        // file or record shorter than its format requires
  kOutOfRange,       // value parses but is physically implausible or non-finite
  kInconsistent,     // values disagree with each other (counts, ordering, dimensions)
  kMissing,          // a required key / sensor / file is absent
  kInvalidArgument,  // caller passed an unusable argument
};

[[nodiscard]] const char* to_string(ErrorCode code) noexcept;

struct Error {
  ErrorCode code = ErrorCode::kIo;
  std::string message;
  std::string path;      // file the error refers to, empty if none
  std::size_t line = 0;  // 1-based line, 0 if not applicable

  [[nodiscard]] std::string describe() const;
};

[[nodiscard]] Error make_error(ErrorCode code, std::string message, std::string path = {},
                               std::size_t line = 0);

/// Value-or-error return type for C++20.
/// Accessing the wrong alternative throws std::bad_variant_access instead of being UB.
template <typename T>
class [[nodiscard]] Result {
 public:
  Result(T value) : storage_(std::in_place_index<0>, std::move(value)) {}      // NOLINT
  Result(Error error) : storage_(std::in_place_index<1>, std::move(error)) {}  // NOLINT

  [[nodiscard]] bool ok() const noexcept { return storage_.index() == 0; }
  explicit operator bool() const noexcept { return ok(); }

  [[nodiscard]] T& value() & { return std::get<0>(storage_); }
  [[nodiscard]] const T& value() const& { return std::get<0>(storage_); }
  [[nodiscard]] T&& value() && { return std::get<0>(std::move(storage_)); }
  [[nodiscard]] const Error& error() const { return std::get<1>(storage_); }

  T& operator*() & { return value(); }
  const T& operator*() const& { return value(); }
  T* operator->() { return &value(); }
  const T* operator->() const { return &value(); }

 private:
  std::variant<T, Error> storage_;
};

/// Result<void> equivalent.
class [[nodiscard]] Status {
 public:
  Status() = default;
  Status(Error error) : error_(std::move(error)) {}  // NOLINT

  [[nodiscard]] static Status ok_status() { return {}; }
  [[nodiscard]] bool ok() const noexcept { return !error_.has_value(); }
  explicit operator bool() const noexcept { return ok(); }
  [[nodiscard]] const Error& error() const { return error_.value(); }

 private:
  std::optional<Error> error_;
};

}  // namespace rs
