// Copyright 2026 Selfpatch
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ROS2_MEDKIT_SERIALIZATION__SERIALIZATION_ERROR_HPP_
#define ROS2_MEDKIT_SERIALIZATION__SERIALIZATION_ERROR_HPP_

#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace ros2_medkit_serialization {

/// Base class for all serialization errors
class SerializationError : public std::runtime_error {
 public:
  explicit SerializationError(const std::string & message) : std::runtime_error(message) {
  }
};

/// Error when type cannot be found or loaded
class TypeNotFoundError : public SerializationError {
 public:
  explicit TypeNotFoundError(const std::string & type_name)
    : SerializationError("Type not found: " + type_name), type_name_(type_name) {
  }

  const std::string & type_name() const noexcept {
    return type_name_;
  }

 private:
  std::string type_name_;
};

/// Error during JSON parsing or conversion
class JsonConversionError : public SerializationError {
 public:
  explicit JsonConversionError(const std::string & message) : SerializationError("JSON conversion error: " + message) {
  }
};

/// Error during YAML parsing or conversion
class YamlConversionError : public SerializationError {
 public:
  explicit YamlConversionError(const std::string & message) : SerializationError("YAML conversion error: " + message) {
  }
};

/// Error when a required field is missing
class MissingFieldError : public SerializationError {
 public:
  explicit MissingFieldError(const std::string & field_name)
    : SerializationError("Missing required field: " + field_name), field_name_(field_name) {
  }

  const std::string & field_name() const noexcept {
    return field_name_;
  }

 private:
  std::string field_name_;
};

/// Error when field type doesn't match expected type
class TypeMismatchError : public SerializationError {
 public:
  TypeMismatchError(const std::string & field_name, const std::string & expected_type, const std::string & actual_type)
    : SerializationError("Type mismatch for field '" + field_name + "': expected " + expected_type + ", got " +
                         actual_type)
    , field_name_(field_name)
    , expected_type_(expected_type)
    , actual_type_(actual_type) {
  }

  const std::string & field_name() const noexcept {
    return field_name_;
  }
  const std::string & expected_type() const noexcept {
    return expected_type_;
  }
  const std::string & actual_type() const noexcept {
    return actual_type_;
  }

 private:
  std::string field_name_;
  std::string expected_type_;
  std::string actual_type_;
};

/// One field of a write whose value does not fit the field's type
struct FieldError {
  /// Path of the field from the message: "label", "single.label",
  /// "list[2].values[0]". Empty when the message itself does not fit.
  std::string field;
  /// What does not fit, e.g. "has 12 bytes, the limit is 8"
  std::string message;
};

/// The JSON of a write does not fit the message type. Thrown before anything is
/// converted, so nothing is published or sent.
///
/// what() names every field, for logs and for the message of an error
/// response. The fields are the client's own JSON keys, so control characters
/// in them are escaped (a newline as "\\n", so a key cannot forge a log line),
/// and the text is cut at kMaxMessageLength bytes, on a UTF-8 character
/// boundary. errors() keeps each field as the client sent it.
class InvalidMessageError : public SerializationError {
 public:
  /// Longest what(), in bytes, like the message of every error response
  static constexpr size_t kMaxMessageLength = 512;

  InvalidMessageError(const std::string & type_name, std::vector<FieldError> errors)
    : SerializationError(describe(type_name, errors)), type_name_(type_name), errors_(std::move(errors)) {
  }

  const std::string & type_name() const noexcept {
    return type_name_;
  }

  const std::vector<FieldError> & errors() const noexcept {
    return errors_;
  }

 private:
  static std::string describe(const std::string & type_name, const std::vector<FieldError> & errors) {
    std::string out = "Data does not fit " + escape_control(type_name) + ": ";
    for (size_t i = 0; i < errors.size() && out.size() <= kMaxMessageLength; ++i) {
      if (i > 0) {
        out += "; ";
      }
      out += (errors[i].field.empty() ? std::string("the message") : escape_control(errors[i].field)) + " " +
             escape_control(errors[i].message);
    }
    return cut_utf8(std::move(out), kMaxMessageLength);
  }

  /// A newline as "\\n", a tab as "\\t", other control characters as "\\u00XX".
  static std::string escape_control(const std::string & text) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(text.size());
    for (const char c : text) {
      const auto byte = static_cast<unsigned char>(c);
      if (byte == '\n') {
        out += "\\n";
      } else if (byte == '\r') {
        out += "\\r";
      } else if (byte == '\t') {
        out += "\\t";
      } else if (byte < 0x20 || byte == 0x7f) {
        out += "\\u00";
        out += kHex[byte >> 4U];
        out += kHex[byte & 0x0fU];
      } else {
        out += c;
      }
    }
    return out;
  }

  /// At most `limit` bytes, ending in "..." when cut. Never inside a UTF-8
  /// character: a cut there makes the JSON of an error response invalid.
  static std::string cut_utf8(std::string text, size_t limit) {
    if (text.size() <= limit) {
      return text;
    }
    static constexpr char kEllipsis[] = "...";
    size_t end = limit - (sizeof(kEllipsis) - 1);
    // Step back over continuation bytes (10xxxxxx) to the start of a character.
    while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xC0U) == 0x80U) {
      --end;
    }
    text.resize(end);
    return text + kEllipsis;
  }

  std::string type_name_;
  std::vector<FieldError> errors_;
};

}  // namespace ros2_medkit_serialization

#endif  // ROS2_MEDKIT_SERIALIZATION__SERIALIZATION_ERROR_HPP_
