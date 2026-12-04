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

  // Convert JSON to YAML
  YAML::Node yaml_node = json_to_yaml(json);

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

  // Convert JSON to YAML
  YAML::Node yaml_node = json_to_yaml(json);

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

nlohmann::json JsonSerializer::get_schema(const TypeInfo_Cpp * type_info) const {
  if (type_info == nullptr) {
    throw JsonConversionError("Null type_info");
  }

  nlohmann::json schema;
  schema["type"] = "object";
  schema["properties"] = nlohmann::json::object();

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
