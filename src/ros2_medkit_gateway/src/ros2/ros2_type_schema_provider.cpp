// Copyright 2026 bburda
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

#include "ros2_medkit_gateway/ros2/ros2_type_schema_provider.hpp"

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_search_paths.hpp>
#include <exception>
#include <filesystem>
#include <rclcpp/logging.hpp>
#include <stdexcept>

#include "ros2_medkit_serialization/service_action_types.hpp"
#include "ros2_medkit_serialization/type_cache.hpp"

namespace ros2_medkit_gateway::ros2 {

namespace {
rclcpp::Logger logger() {
  return rclcpp::get_logger("type_schema_provider");
}
}  // namespace

bool has_type_support(const std::string & type_name, TypeUse use) {
  if (type_name.empty()) {
    return true;  // Discovery has no type yet.
  }
  using ros2_medkit_serialization::TypeCache;
  const auto parsed = TypeCache::parse_type_string(type_name);
  if (!parsed) {
    return false;
  }
  const auto & package = std::get<0>(*parsed);
  // A library on the loader path need not be registered with ament. Check
  // before run_sync / generic client creation erases the exception type.
  std::filesystem::path prefix;
  try {
    prefix = ament_index_cpp::get_package_prefix(package);
  } catch (const ament_index_cpp::PackageNotFoundError &) {
    // ament can also fail to open an existing marker (e.g. no file
    // descriptors left). In that case preserve the gateway error.
    for (const auto & root : ament_index_cpp::get_search_paths()) {
      if (std::filesystem::exists(std::filesystem::path(root) / "share/ament_index/resource_index/packages" /
                                  package)) {
        throw;
      }
    }
    return false;
  }

  // TypeCache remembers successful lookups only. An absent library can
  // become available later, and an empty message is still a valid type.
  const auto resolves = [&](const std::string & message) {
    const auto status = TypeCache::instance().probe_message_type(message);
    // An installed library that fails to load is a gateway fault. Never
    // dlopen a second copy by absolute path: it can change what concurrent
    // lookups resolve through the process-wide loader.
    if (status == TypeCache::TypeStatus::LibraryLoadFailed &&
        std::filesystem::exists(prefix / "lib" / ("lib" + package + "__rosidl_typesupport_introspection_cpp.so"))) {
      throw std::runtime_error("Failed to load installed introspection library for " + package);
    }
    return status == TypeCache::TypeStatus::Available;
  };
  using Types = ros2_medkit_serialization::ServiceActionTypes;
  bool available = false;
  if (use == TypeUse::Message) {
    available = resolves(type_name);
  } else if (Types::is_service_type(type_name)) {
    available =
        resolves(Types::get_service_request_type(type_name)) && resolves(Types::get_service_response_type(type_name));
  } else if (Types::is_action_type(type_name)) {
    available = resolves(Types::get_action_goal_type(type_name)) &&
                resolves(Types::get_action_result_type(type_name)) &&
                resolves(Types::get_action_feedback_type(type_name)) &&
                resolves(Types::get_action_send_goal_request_type(type_name)) &&
                resolves(Types::get_action_send_goal_response_type(type_name)) &&
                resolves(Types::get_action_get_result_request_type(type_name)) &&
                resolves(Types::get_action_get_result_response_type(type_name));
  }
  return available;
}

Ros2TypeSchemaProvider::Ros2TypeSchemaProvider() : serializer_(), introspection_("") {
}

std::optional<nlohmann::json> Ros2TypeSchemaProvider::message_schema(const std::string & type_name) {
  try {
    return serializer_.get_schema(type_name);
  } catch (const std::exception & e) {
    RCLCPP_DEBUG(logger(), "No schema for '%s': %s", type_name.c_str(), e.what());
  } catch (...) {
    RCLCPP_DEBUG(logger(), "No schema for '%s'", type_name.c_str());
  }
  return std::nullopt;
}

std::optional<nlohmann::json> Ros2TypeSchemaProvider::type_info(const std::string & type_name) {
  try {
    auto info = introspection_.get_type_info(type_name);
    return nlohmann::json{{"schema", info.schema}, {"default_value", info.default_value}};
  } catch (const std::exception & e) {
    RCLCPP_DEBUG(logger(), "Could not get type info for '%s': %s", type_name.c_str(), e.what());
  }
  return std::nullopt;
}

std::shared_ptr<const nlohmann::json> Ros2TypeSchemaProvider::service_type_info(const std::string & type_name) {
  try {
    return introspection_.get_service_type_info(type_name);
  } catch (const std::exception & e) {
    RCLCPP_DEBUG(logger(), "Could not get type info for service '%s': %s", type_name.c_str(), e.what());
  }
  return nullptr;
}

std::shared_ptr<const nlohmann::json> Ros2TypeSchemaProvider::action_type_info(const std::string & type_name) {
  try {
    return introspection_.get_action_type_info(type_name);
  } catch (const std::exception & e) {
    RCLCPP_DEBUG(logger(), "Could not get type info for action '%s': %s", type_name.c_str(), e.what());
  }
  return nullptr;
}

}  // namespace ros2_medkit_gateway::ros2
