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

#include "ros2_medkit_serialization/json_serializer.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>

#include "ros2_medkit_serialization/message_cleanup.hpp"

#include "rcpputils/shared_library.hpp"
#include "rmw/rmw.h"
#include "ros2_medkit_serialization/vendored/dynmsg/message_reading.hpp"
#include "ros2_medkit_serialization/vendored/dynmsg/msg_parser.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"

namespace ros2_medkit_serialization {

namespace {

/// Destroys a message allocated with the default allocator when it goes out of
/// scope, so every exit path frees it exactly once.
class MessageGuard {
 public:
  explicit MessageGuard(RosMessage_Cpp & msg) : msg_(msg) {
  }
  ~MessageGuard() {
    destroy_ros_message(&msg_);
  }
  MessageGuard(const MessageGuard &) = delete;
  MessageGuard & operator=(const MessageGuard &) = delete;
  MessageGuard(MessageGuard &&) = delete;
  MessageGuard & operator=(MessageGuard &&) = delete;

 private:
  RosMessage_Cpp & msg_;
};

namespace rti = rosidl_typesupport_introspection_cpp;

/// The magnitude from which a double no longer rounds to a finite float32:
/// 2^128 - 2^103, halfway between FLT_MAX and the next step of float32. A
/// value below it rounds to at most FLT_MAX, so the FLT_MAX that a read
/// writes as 3.40282347e+38 (a little above FLT_MAX as a double) fits.
double float32_limit() {
  return std::ldexp(1.0, 128) - std::ldexp(1.0, 103);
}

nlohmann::json message_yaml_to_json(const YAML::Node & yaml, const TypeInfo_Cpp * type_info);

/// One value of a member, read as the member's type says. dynmsg writes every
/// value as YAML text, where the string "123" and the number 123 are the same
/// scalar, so the text alone cannot tell which JSON type it is.
nlohmann::json value_yaml_to_json(const YAML::Node & node, const MemberInfo_Cpp & member) {
  try {
    switch (member.type_id_) {
      case rti::ROS_TYPE_MESSAGE:
        return message_yaml_to_json(node, static_cast<const TypeInfo_Cpp *>(member.members_->data));
      case rti::ROS_TYPE_BOOLEAN:
        return node.as<bool>();
      case rti::ROS_TYPE_STRING:
      case rti::ROS_TYPE_WSTRING:
        return node.as<std::string>();
      case rti::ROS_TYPE_INT8:
      case rti::ROS_TYPE_INT16:
      case rti::ROS_TYPE_INT32:
      case rti::ROS_TYPE_INT64:
        return node.as<int64_t>();
      case rti::ROS_TYPE_UINT8:
      case rti::ROS_TYPE_UINT16:
      case rti::ROS_TYPE_UINT32:
      case rti::ROS_TYPE_UINT64:
      case rti::ROS_TYPE_OCTET:
      case rti::ROS_TYPE_CHAR:
      case rti::ROS_TYPE_WCHAR:
        return node.as<uint64_t>();
      case rti::ROS_TYPE_FLOAT:
      case rti::ROS_TYPE_DOUBLE:
      case rti::ROS_TYPE_LONG_DOUBLE: {
        const double value = node.as<double>();
        if (std::isfinite(value)) {
          return value;
        }
        // JSON has no number for NaN or infinity. They stay the strings yaml-cpp
        // writes for them (.nan, .inf, -.inf), as before.
        return node.Scalar();
      }
      default:
        break;
    }
  } catch (const YAML::Exception &) {
    // Not in the form dynmsg writes for this type; read it untyped, as before.
  }
  return JsonSerializer::yaml_to_json(node);
}

/// A message, member by member, from the YAML dynmsg wrote for it.
nlohmann::json message_yaml_to_json(const YAML::Node & yaml, const TypeInfo_Cpp * type_info) {
  nlohmann::json out = nlohmann::json::object();
  for (uint32_t i = 0; i < type_info->member_count_; ++i) {
    const auto & member = type_info->members_[i];
    const YAML::Node node = yaml[member.name_];
    if (!member.is_array_) {
      out[member.name_] = value_yaml_to_json(node, member);
      continue;
    }
    // dynmsg leaves an empty sequence as a null node; it is still an array.
    nlohmann::json items = nlohmann::json::array();
    if (node.IsSequence()) {
      for (const auto & item : node) {
        items.push_back(value_yaml_to_json(item, member));
      }
    }
    out[member.name_] = std::move(items);
  }
  return out;
}

// --- Checking a write against the type --------------------------------------

/// "a string", "an array", ... for "must be X, not <kind>".
std::string kind_of(const nlohmann::json & value) {
  switch (value.type()) {
    case nlohmann::json::value_t::null:
      return "null";
    case nlohmann::json::value_t::boolean:
      return "a boolean";
    case nlohmann::json::value_t::number_integer:
    case nlohmann::json::value_t::number_unsigned:
      return "an integer";
    case nlohmann::json::value_t::number_float:
      return "a number";
    case nlohmann::json::value_t::string:
      return "a string";
    case nlohmann::json::value_t::array:
      return "an array";
    case nlohmann::json::value_t::object:
      return "an object";
    case nlohmann::json::value_t::binary:
    case nlohmann::json::value_t::discarded:
      break;
  }
  return "a " + std::string(value.type_name());
}

/// "custom_msgs/msg/Outer" from the introspection's "custom_msgs::msg" and "Outer".
std::string type_name_of(const TypeInfo_Cpp * type_info) {
  std::string ns = type_info->message_namespace_;
  for (size_t pos = ns.find("::"); pos != std::string::npos; pos = ns.find("::", pos + 1)) {
    ns.replace(pos, 2, "/");
  }
  return ns + "/" + type_info->message_name_;
}

/// Name and range of an integer field type.
struct IntegerType {
  const char * name;
  int64_t min;
  uint64_t max;
};

const IntegerType * integer_type(uint8_t type_id) {
  static const IntegerType kInt8{"int8", INT8_MIN, INT8_MAX};
  static const IntegerType kInt16{"int16", INT16_MIN, INT16_MAX};
  static const IntegerType kInt32{"int32", INT32_MIN, INT32_MAX};
  static const IntegerType kInt64{"int64", INT64_MIN, INT64_MAX};
  static const IntegerType kUint8{"uint8", 0, UINT8_MAX};
  static const IntegerType kByte{"byte", 0, UINT8_MAX};
  static const IntegerType kChar{"char", 0, UINT8_MAX};
  static const IntegerType kUint16{"uint16", 0, UINT16_MAX};
  static const IntegerType kWchar{"wchar", 0, UINT16_MAX};
  static const IntegerType kUint32{"uint32", 0, UINT32_MAX};
  static const IntegerType kUint64{"uint64", 0, UINT64_MAX};
  switch (type_id) {
    case rti::ROS_TYPE_INT8:
      return &kInt8;
    case rti::ROS_TYPE_INT16:
      return &kInt16;
    case rti::ROS_TYPE_INT32:
      return &kInt32;
    case rti::ROS_TYPE_INT64:
      return &kInt64;
    case rti::ROS_TYPE_UINT8:
      return &kUint8;
    case rti::ROS_TYPE_OCTET:
      return &kByte;
    case rti::ROS_TYPE_CHAR:
      return &kChar;
    case rti::ROS_TYPE_UINT16:
      return &kUint16;
    case rti::ROS_TYPE_WCHAR:
      return &kWchar;
    case rti::ROS_TYPE_UINT32:
      return &kUint32;
    case rti::ROS_TYPE_UINT64:
      return &kUint64;
    default:
      return nullptr;
  }
}

/// UTF-16 code units of UTF-8 text: one per character, two for a character
/// outside the Basic Multilingual Plane (a 4-byte UTF-8 sequence).
size_t utf16_length(const std::string & utf8) {
  size_t units = 0;
  for (const char ch : utf8) {
    const auto c = static_cast<unsigned char>(ch);
    if ((c & 0xC0) != 0x80) {  // not a continuation byte: a new character
      units += (c >= 0xF0) ? 2 : 1;
    }
  }
  return units;
}

/// Walks a write's JSON together with the message type and records every value
/// that does not fit its field, before anything is converted. dynmsg converts
/// by reading YAML text, so on its own it truncates (300 into a uint8 is 44),
/// ignores (a key the type does not have, a string over its limit) or throws
/// with no field name.
///
/// A whole float is accepted for an integer field, as JSON Schema does, and is
/// replaced by the integer, so the YAML text dynmsg reads is an integer.
class MessageChecker {
 public:
  explicit MessageChecker(size_t max_errors) : max_errors_(max_errors) {
  }

  void check_message(const TypeInfo_Cpp * type_info, nlohmann::json & value, const std::string & path) {
    if (!value.is_object()) {
      add(path, "must be an object (" + type_name_of(type_info) + "), not " + kind_of(value));
      return;
    }
    for (auto it = value.begin(); it != value.end() && !full(); ++it) {
      const std::string field = join(path, it.key());
      const MemberInfo_Cpp * member = find_member(type_info, it.key());
      if (member == nullptr) {
        add(field, "is not a field of " + type_name_of(type_info));
        continue;
      }
      check_member(*member, it.value(), field);
    }
  }

  std::vector<FieldError> take_errors() {
    return std::move(errors_);
  }

 private:
  static std::string join(const std::string & path, const std::string & key) {
    return path.empty() ? key : path + "." + key;
  }

  static const MemberInfo_Cpp * find_member(const TypeInfo_Cpp * type_info, const std::string & name) {
    for (uint32_t i = 0; i < type_info->member_count_; ++i) {
      if (name == type_info->members_[i].name_) {
        return &type_info->members_[i];
      }
    }
    return nullptr;
  }

  bool full() const {
    return errors_.size() >= max_errors_;
  }

  void add(const std::string & field, std::string message) {
    if (!full()) {
      errors_.push_back({field, std::move(message)});
    }
  }

  void check_member(const MemberInfo_Cpp & member, nlohmann::json & value, const std::string & field) {
    if (!member.is_array_) {
      check_value(member, value, field);
      return;
    }
    if (!value.is_array()) {
      add(field, "must be an array, not " + kind_of(value));
      return;
    }
    const size_t size = value.size();
    if (member.is_upper_bound_ && size > member.array_size_) {
      add(field, "has " + std::to_string(size) + " items, the limit is " + std::to_string(member.array_size_));
      return;
    }
    if (!member.is_upper_bound_ && member.array_size_ > 0 && size != member.array_size_) {
      add(field, "has " + std::to_string(size) + " items, the array has exactly " + std::to_string(member.array_size_));
      return;
    }
    for (size_t i = 0; i < size && !full(); ++i) {
      check_value(member, value[i], field + "[" + std::to_string(i) + "]");
    }
  }

  void check_value(const MemberInfo_Cpp & member, nlohmann::json & value, const std::string & field) {
    switch (member.type_id_) {
      case rti::ROS_TYPE_MESSAGE:
        check_message(static_cast<const TypeInfo_Cpp *>(member.members_->data), value, field);
        return;
      case rti::ROS_TYPE_BOOLEAN:
        if (!value.is_boolean()) {
          add(field, "must be a boolean, not " + kind_of(value));
        }
        return;
      case rti::ROS_TYPE_STRING:
      case rti::ROS_TYPE_WSTRING:
        check_string(member, value, field);
        return;
      case rti::ROS_TYPE_FLOAT:
      case rti::ROS_TYPE_DOUBLE:
      case rti::ROS_TYPE_LONG_DOUBLE:
        check_float(member, value, field);
        return;
      default:
        break;
    }
    if (const IntegerType * type = integer_type(member.type_id_)) {
      check_integer(*type, value, field);
      return;
    }
    add(field, "has a field type this gateway cannot write");
  }

  void check_string(const MemberInfo_Cpp & member, const nlohmann::json & value, const std::string & field) {
    if (!value.is_string()) {
      add(field, "must be a string, not " + kind_of(value));
      return;
    }
    if (member.string_upper_bound_ == 0) {
      return;
    }
    const auto & text = value.get_ref<const std::string &>();
    if (member.type_id_ == rti::ROS_TYPE_STRING && text.size() > member.string_upper_bound_) {
      add(field,
          "has " + std::to_string(text.size()) + " bytes, the limit is " + std::to_string(member.string_upper_bound_));
    } else if (member.type_id_ == rti::ROS_TYPE_WSTRING && utf16_length(text) > member.string_upper_bound_) {
      add(field, "has " + std::to_string(utf16_length(text)) + " UTF-16 code units, the limit is " +
                     std::to_string(member.string_upper_bound_));
    }
  }

  void check_float(const MemberInfo_Cpp & member, const nlohmann::json & value, const std::string & field) {
    if (value.is_string()) {
      // NaN and infinity read as these strings (JSON has no number for them),
      // so a value read can be written back.
      const auto & text = value.get_ref<const std::string &>();
      if (text == ".nan" || text == ".inf" || text == "-.inf") {
        return;
      }
    }
    if (!value.is_number()) {
      add(field, "must be a number, not " + kind_of(value));
      return;
    }
    const double number = value.get<double>();
    if (member.type_id_ == rti::ROS_TYPE_FLOAT && std::isfinite(number) && std::fabs(number) >= float32_limit()) {
      add(field, "is " + value.dump() + ", outside the range of float32");
    }
  }

  void check_integer(const IntegerType & type, nlohmann::json & value, const std::string & field) {
    const std::string range =
        std::string(type.name) + " (" + std::to_string(type.min) + " to " + std::to_string(type.max) + ")";
    if (value.is_number_unsigned()) {
      if (value.get<uint64_t>() > type.max) {
        add(field, "is " + value.dump() + ", outside " + range);
      }
      return;
    }
    if (value.is_number_integer()) {
      const int64_t number = value.get<int64_t>();
      if (number < type.min || (number > 0 && static_cast<uint64_t>(number) > type.max)) {
        add(field, "is " + value.dump() + ", outside " + range);
      }
      return;
    }
    if (value.is_number_float()) {
      const double number = value.get<double>();
      // No fraction: `number - trunc(number)` is exactly 0 for a whole double.
      if (!std::isfinite(number) || std::fabs(number - std::trunc(number)) > 0.0) {
        add(field, "must be an integer, not " + value.dump());
        return;
      }
      // Compared as doubles against min and max + 1: every max here is 2^n - 1,
      // so both bounds are powers of two and exact as doubles (INT64_MAX is not).
      const double above_max = std::ldexp(static_cast<double>(type.max / 2 + 1), 1);
      if (number < static_cast<double>(type.min) || number >= above_max) {
        add(field, "is " + value.dump() + ", outside " + range);
        return;
      }
      if (number < 0) {
        value = static_cast<int64_t>(number);
      } else {
        value = static_cast<uint64_t>(number);
      }
      return;
    }
    add(field, "must be an integer, not " + kind_of(value));
  }

  size_t max_errors_;
  std::vector<FieldError> errors_;
};

/// A copy of `json` that fits the message type, ready for dynmsg.
/// @throws InvalidMessageError naming every field that does not fit
nlohmann::json checked_copy(const TypeInfo_Cpp * type_info, const nlohmann::json & json) {
  nlohmann::json checked = json;
  MessageChecker checker(JsonSerializer::kMaxFieldErrors);
  checker.check_message(type_info, checked, "");
  auto errors = checker.take_errors();
  if (!errors.empty()) {
    throw InvalidMessageError(type_name_of(type_info), std::move(errors));
  }
  return checked;
}

/// `minimum` and `maximum` of an integer type.
template <typename T>
void set_range(nlohmann::json & prop) {
  prop["minimum"] = std::numeric_limits<T>::min();
  prop["maximum"] = std::numeric_limits<T>::max();
}

}  // namespace

nlohmann::json JsonSerializer::to_json(const TypeInfo_Cpp * type_info, const void * message_data) const {
  if (type_info == nullptr || message_data == nullptr) {
    throw JsonConversionError("Null type_info or message_data");
  }

  // Create a RosMessage_Cpp structure for dynmsg
  RosMessage_Cpp ros_msg;
  ros_msg.type_info = type_info;
  ros_msg.data = const_cast<uint8_t *>(static_cast<const uint8_t *>(message_data));

  // Use dynmsg to convert to YAML
  YAML::Node yaml_node = dynmsg::cpp::message_to_yaml(ros_msg);

  // Convert YAML to JSON, each value as its member's type says
  return message_yaml_to_json(yaml_node, type_info);
}

nlohmann::json JsonSerializer::to_json(const std::string & type_string, const void * message_data) const {
  const TypeInfo_Cpp * type_info = get_type_info_or_throw(type_string);
  return to_json(type_info, message_data);
}

RosMessage_Cpp JsonSerializer::from_json(const TypeInfo_Cpp * type_info, const nlohmann::json & json) const {
  if (type_info == nullptr) {
    throw JsonConversionError("Null type_info");
  }

  // Convert JSON to YAML, once it is known to fit the type
  YAML::Node yaml_node = json_to_yaml(checked_copy(type_info, json));

  // Convert YAML to string for dynmsg
  std::stringstream ss;
  ss << yaml_node;
  std::string yaml_str = ss.str();

  // Allocate the message here rather than in dynmsg: when the YAML does not fit
  // the type, dynmsg throws after allocating, and the message has to be freed.
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  RosMessage_Cpp ros_msg;
  if (dynmsg::cpp::ros_message_with_typeinfo_init(type_info, &ros_msg, &allocator) != DYNMSG_RET_OK) {
    return {nullptr, nullptr};
  }
  try {
    dynmsg::cpp::yaml_and_typeinfo_to_rosmsg(type_info, yaml_str, ros_msg.data);
  } catch (const std::exception & e) {
    dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);
    // dynmsg throws std::runtime_error and YAML::Exception; callers catch the
    // documented JsonConversionError (a SerializationError).
    throw JsonConversionError(e.what());
  } catch (...) {
    dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);
    throw;
  }
  return ros_msg;
}

RosMessage_Cpp JsonSerializer::from_json(const std::string & type_string, const nlohmann::json & json) const {
  const TypeInfo_Cpp * type_info = get_type_info_or_throw(type_string);
  return from_json(type_info, json);
}

void JsonSerializer::from_json_to_message(const TypeInfo_Cpp * type_info, const nlohmann::json & json,
                                          void * message_data) const {
  if (type_info == nullptr || message_data == nullptr) {
    throw JsonConversionError("Null type_info or message_data");
  }

  // Convert JSON to YAML, once it is known to fit the type
  YAML::Node yaml_node = json_to_yaml(checked_copy(type_info, json));

  // Convert YAML to string for dynmsg
  std::stringstream ss;
  ss << yaml_node;
  std::string yaml_str = ss.str();

  // Use dynmsg to populate existing message
  try {
    dynmsg::cpp::yaml_and_typeinfo_to_rosmsg(type_info, yaml_str, message_data);
  } catch (const std::exception & e) {
    throw JsonConversionError(e.what());
  }
}

std::vector<FieldError> JsonSerializer::validate(const TypeInfo_Cpp * type_info, const nlohmann::json & json) const {
  if (type_info == nullptr) {
    throw JsonConversionError("Null type_info");
  }
  nlohmann::json copy = json;
  MessageChecker checker(kMaxFieldErrors);
  checker.check_message(type_info, copy, "");
  return checker.take_errors();
}

std::vector<FieldError> JsonSerializer::validate(const std::string & type_string, const nlohmann::json & json) const {
  return validate(get_type_info_or_throw(type_string), json);
}

nlohmann::json JsonSerializer::get_schema(const TypeInfo_Cpp * type_info) const {
  if (type_info == nullptr) {
    throw JsonConversionError("Null type_info");
  }

  nlohmann::json schema;
  schema["type"] = "object";
  schema["properties"] = nlohmann::json::object();
  // A write with a key the type does not have is refused (validate()).
  schema["additionalProperties"] = false;

  // Iterate over message members to build schema
  for (uint32_t i = 0; i < type_info->member_count_; ++i) {
    const auto & member = type_info->members_[i];
    nlohmann::json prop;

    // Map ROS types to JSON schema types, with the limits of the type
    switch (member.type_id_) {
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_BOOL:
        prop["type"] = "boolean";
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_INT8:
        prop["type"] = "integer";
        set_range<int8_t>(prop);
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_INT16:
        prop["type"] = "integer";
        set_range<int16_t>(prop);
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_INT32:
        prop["type"] = "integer";
        set_range<int32_t>(prop);
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_INT64:
        prop["type"] = "integer";
        set_range<int64_t>(prop);
        break;
      // byte (octet) and char are read as their value 0..255, wchar as 0..65535.
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_UINT8:
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_OCTET:
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_CHAR:
        prop["type"] = "integer";
        set_range<uint8_t>(prop);
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_UINT16:
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_WCHAR:
        prop["type"] = "integer";
        set_range<uint16_t>(prop);
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_UINT32:
        prop["type"] = "integer";
        set_range<uint32_t>(prop);
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_UINT64:
        prop["type"] = "integer";
        set_range<uint64_t>(prop);
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT:
        // The range validate() accepts; a read of FLT_MAX stays inside it.
        prop["type"] = "number";
        prop["exclusiveMinimum"] = -float32_limit();
        prop["exclusiveMaximum"] = float32_limit();
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE:
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_LONG_DOUBLE:
        prop["type"] = "number";
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING:
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_WSTRING:
        prop["type"] = "string";
        if (member.string_upper_bound_ > 0) {
          // string<=N: N bytes of UTF-8 (wstring<=N: N UTF-16 code units), so
          // the same N characters for ASCII text.
          prop["maxLength"] = member.string_upper_bound_;
        }
        break;
      case rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE:
        // Nested message - recursively get schema
        if (member.members_ != nullptr) {
          prop = get_schema(static_cast<const TypeInfo_Cpp *>(member.members_->data));
        } else {
          prop["type"] = "object";
        }
        break;
      default:
        prop["type"] = "string";  // Fallback
        break;
    }

    // Handle arrays/sequences
    if (member.is_array_) {
      nlohmann::json array_schema;
      array_schema["type"] = "array";
      array_schema["items"] = prop;
      if (member.array_size_ > 0 && !member.is_upper_bound_) {
        // Fixed-size array T[N]
        array_schema["minItems"] = member.array_size_;
        array_schema["maxItems"] = member.array_size_;
      } else if (member.is_upper_bound_) {
        // Bounded sequence T[<=N]
        array_schema["maxItems"] = member.array_size_;
      }
      prop = array_schema;
    }

    schema["properties"][member.name_] = prop;
  }

  return schema;
}

nlohmann::json JsonSerializer::get_schema(const std::string & type_string) const {
  const TypeInfo_Cpp * type_info = get_type_info_or_throw(type_string);
  return get_schema(type_info);
}

nlohmann::json JsonSerializer::get_defaults(const TypeInfo_Cpp * type_info) const {
  if (type_info == nullptr) {
    throw JsonConversionError("Null type_info");
  }

  // Allocate a default-initialized message. The guard frees it, also when
  // to_json throws.
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  RosMessage_Cpp ros_msg{nullptr, nullptr};
  if (dynmsg::cpp::ros_message_with_typeinfo_init(type_info, &ros_msg, &allocator) != DYNMSG_RET_OK) {
    throw JsonConversionError("Could not allocate a default message");
  }
  MessageGuard guard(ros_msg);

  // Convert the default message to JSON
  return to_json(type_info, ros_msg.data);
}

nlohmann::json JsonSerializer::get_defaults(const std::string & type_string) const {
  const TypeInfo_Cpp * type_info = get_type_info_or_throw(type_string);
  return get_defaults(type_info);
}

nlohmann::json JsonSerializer::yaml_to_json(const YAML::Node & yaml) {
  switch (yaml.Type()) {
    case YAML::NodeType::Null:
      return nullptr;

    case YAML::NodeType::Scalar: {
      // Try to parse as different types using type detection heuristics.
      // Empty catch blocks are intentional - we try each type in order and
      // fall through to the next on failure. This is a common pattern for
      // YAML scalar type inference.

      // First try boolean
      try {
        bool b = yaml.as<bool>();
        // YAML::as<bool> succeeds for "true"/"false"/"yes"/"no" etc.
        std::string str = yaml.as<std::string>();
        if (str == "true" || str == "false" || str == "yes" || str == "no" || str == "True" || str == "False" ||
            str == "Yes" || str == "No") {
          return b;
        }
      } catch (...) {
        // Not a boolean - try next type
      }

      // Try integer
      try {
        int64_t i = yaml.as<int64_t>();
        std::string str = yaml.as<std::string>();
        // Check if it looks like an integer
        if (!str.empty() && (std::isdigit(str[0]) || str[0] == '-')) {
          try {
            size_t pos;
            std::stoll(str, &pos);
            if (pos == str.length()) {
              return i;
            }
          } catch (...) {
            // String doesn't parse as integer - continue
          }
        }
      } catch (...) {
        // Not an integer - try next type
      }

      // Try floating point
      try {
        double d = yaml.as<double>();
        std::string str = yaml.as<std::string>();
        // Check if it looks like a number
        if (!str.empty() && (std::isdigit(str[0]) || str[0] == '-' || str[0] == '.')) {
          try {
            size_t pos;
            std::stod(str, &pos);
            if (pos == str.length()) {
              return d;
            }
          } catch (...) {
            // String doesn't parse as double - continue
          }
        }
      } catch (...) {
        // Not a double - fall back to string
      }

      // Fall back to string
      return yaml.as<std::string>();
    }

    case YAML::NodeType::Sequence: {
      nlohmann::json arr = nlohmann::json::array();
      for (const auto & elem : yaml) {
        arr.push_back(yaml_to_json(elem));
      }
      return arr;
    }

    case YAML::NodeType::Map: {
      nlohmann::json obj = nlohmann::json::object();
      for (const auto & pair : yaml) {
        obj[pair.first.as<std::string>()] = yaml_to_json(pair.second);
      }
      return obj;
    }

    case YAML::NodeType::Undefined:
      return nullptr;
  }
  return nullptr;  // Unreachable - all enum values handled above
}

YAML::Node JsonSerializer::json_to_yaml(const nlohmann::json & json) {
  YAML::Node yaml;

  if (json.is_null()) {
    return yaml;  // Null node
  } else if (json.is_boolean()) {
    yaml = json.get<bool>();
  } else if (json.is_number_unsigned()) {
    // Before is_number_integer(), which is true for an unsigned value too: a
    // uint64 above the int64 range would be written as a negative number, which
    // yaml-cpp does not read back as uint64_t.
    yaml = json.get<uint64_t>();
  } else if (json.is_number_integer()) {
    yaml = json.get<int64_t>();
  } else if (json.is_number_float()) {
    yaml = json.get<double>();
  } else if (json.is_string()) {
    yaml = json.get<std::string>();
  } else if (json.is_array()) {
    for (const auto & elem : json) {
      yaml.push_back(json_to_yaml(elem));
    }
  } else if (json.is_object()) {
    for (auto it = json.begin(); it != json.end(); ++it) {
      yaml[it.key()] = json_to_yaml(it.value());
    }
  }

  return yaml;
}

const TypeInfo_Cpp * JsonSerializer::get_type_info_or_throw(const std::string & type_string) const {
  const TypeInfo_Cpp * type_info = TypeCache::instance().get_message_type_info(type_string);

  if (type_info == nullptr) {
    throw TypeNotFoundError(type_string);
  }

  return type_info;
}

rclcpp::SerializedMessage JsonSerializer::serialize(const std::string & type_string,
                                                    const nlohmann::json & json) const {
  // Get type info for introspection
  const TypeInfo_Cpp * type_info = get_type_info_or_throw(type_string);

  // Create a ROS message from JSON using dynmsg. The guard frees it on every
  // path below, once.
  RosMessage_Cpp ros_msg = from_json(type_info, json);
  MessageGuard guard(ros_msg);

  // Get the type support for serialization
  // We need to load the type support handle for rmw_serialize
  auto parsed = TypeCache::parse_type_string(type_string);
  if (!parsed) {
    throw SerializationError("Invalid type string format: " + type_string);
  }

  const std::string & pkg_name = std::get<0>(*parsed);
  const std::string & iface_type = std::get<1>(*parsed);
  const std::string & type_name = std::get<2>(*parsed);

  // Get generic type support (for serialization)
  // Use platform-independent library name resolution
  std::string ts_lib_name = rcpputils::get_platform_library_name(pkg_name + "__rosidl_typesupport_cpp");
  std::string ts_func_name =
      "rosidl_typesupport_cpp__get_message_type_support_handle__" + pkg_name + "__" + iface_type + "__" + type_name;

  // Use rcpputils to load the library
  try {
    auto ts_lib = std::make_shared<rcpputils::SharedLibrary>(ts_lib_name);
    auto get_ts_func = reinterpret_cast<get_message_ts_func>(ts_lib->get_symbol(ts_func_name));
    const rosidl_message_type_support_t * type_support = get_ts_func();

    // Create serialized message
    rclcpp::SerializedMessage serialized_msg;

    // Serialize using rmw
    rmw_ret_t ret = rmw_serialize(ros_msg.data, type_support, &serialized_msg.get_rcl_serialized_message());

    if (ret != RMW_RET_OK) {
      throw SerializationError("rmw_serialize failed for type: " + type_string);
    }

    return serialized_msg;
  } catch (const TypeNotFoundError &) {
    throw;
  } catch (const SerializationError &) {
    throw;
  } catch (const std::runtime_error & e) {
    // Library load errors from SharedLibrary
    std::string msg = e.what();
    if (msg.find("library") != std::string::npos || msg.find("symbol") != std::string::npos) {
      throw TypeNotFoundError(type_string + " (" + msg + ")");
    }
    throw SerializationError(std::string("Serialization failed: ") + e.what());
  } catch (const std::exception & e) {
    throw SerializationError(std::string("Serialization failed: ") + e.what());
  }
}

nlohmann::json JsonSerializer::deserialize(const std::string & type_string,
                                           const rclcpp::SerializedMessage & serialized_msg) const {
  // Get type info for introspection
  const TypeInfo_Cpp * type_info = get_type_info_or_throw(type_string);

  // Parse type string
  auto parsed = TypeCache::parse_type_string(type_string);
  if (!parsed) {
    throw SerializationError("Invalid type string format: " + type_string);
  }

  const std::string & pkg_name = std::get<0>(*parsed);
  const std::string & iface_type = std::get<1>(*parsed);
  const std::string & type_name = std::get<2>(*parsed);

  // Load the type support
  // Use platform-independent library name resolution
  std::string ts_lib_name = rcpputils::get_platform_library_name(pkg_name + "__rosidl_typesupport_cpp");
  std::string ts_func_name =
      "rosidl_typesupport_cpp__get_message_type_support_handle__" + pkg_name + "__" + iface_type + "__" + type_name;

  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  try {
    auto ts_lib = std::make_shared<rcpputils::SharedLibrary>(ts_lib_name);
    auto get_ts_func = reinterpret_cast<get_message_ts_func>(ts_lib->get_symbol(ts_func_name));
    const rosidl_message_type_support_t * type_support = get_ts_func();

    // Allocate a message to deserialize into. The guard frees it on every path
    // below, also when to_json throws.
    RosMessage_Cpp ros_msg{nullptr, nullptr};
    if (dynmsg::cpp::ros_message_with_typeinfo_init(type_info, &ros_msg, &allocator) != DYNMSG_RET_OK) {
      throw SerializationError("Could not allocate a message of type: " + type_string);
    }
    MessageGuard guard(ros_msg);

    // Deserialize using rmw
    rmw_ret_t ret = rmw_deserialize(&serialized_msg.get_rcl_serialized_message(), type_support, ros_msg.data);

    if (ret != RMW_RET_OK) {
      throw SerializationError("rmw_deserialize failed for type: " + type_string);
    }

    // Convert to JSON
    return to_json(type_info, ros_msg.data);
  } catch (const TypeNotFoundError &) {
    throw;
  } catch (const SerializationError &) {
    throw;
  } catch (const std::runtime_error & e) {
    // Library load errors from SharedLibrary
    std::string msg = e.what();
    if (msg.find("library") != std::string::npos || msg.find("symbol") != std::string::npos) {
      throw TypeNotFoundError(type_string + " (" + msg + ")");
    }
    throw SerializationError(std::string("Deserialization failed: ") + e.what());
  } catch (const std::exception & e) {
    throw SerializationError(std::string("Deserialization failed: ") + e.what());
  }
}

}  // namespace ros2_medkit_serialization
