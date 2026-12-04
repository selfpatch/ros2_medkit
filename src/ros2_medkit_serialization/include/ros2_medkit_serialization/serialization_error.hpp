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
class InvalidMessageError : public SerializationError {
 public:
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
    std::string out = "Data does not fit " + type_name + ": ";
    for (size_t i = 0; i < errors.size(); ++i) {
      if (i > 0) {
        out += "; ";
      }
      out += (errors[i].field.empty() ? std::string("the message") : errors[i].field) + " " + errors[i].message;
    }
    return out;
  }

  std::string type_name_;
  std::vector<FieldError> errors_;
};

}  // namespace ros2_medkit_serialization

#endif  // ROS2_MEDKIT_SERIALIZATION__SERIALIZATION_ERROR_HPP_
