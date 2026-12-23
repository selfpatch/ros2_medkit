// Copyright 2026 mfaferek93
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

#include "ros2_medkit_gateway/core/plugins/plugin_types.hpp"
#include "ros2_medkit_opcua/opcua_plugin.hpp"

using namespace ros2_medkit_gateway;

extern "C" GATEWAY_PLUGIN_EXPORT int plugin_api_version() {
  return PLUGIN_API_VERSION;
}

extern "C" GATEWAY_PLUGIN_EXPORT GatewayPlugin * create_plugin() {
  return new ros2_medkit_gateway::OpcuaPlugin();
}

extern "C" GATEWAY_PLUGIN_EXPORT IntrospectionProvider * get_introspection_provider(GatewayPlugin * plugin) {
  return static_cast<ros2_medkit_gateway::OpcuaPlugin *>(plugin);
}

extern "C" GATEWAY_PLUGIN_EXPORT DataProvider * get_data_provider(GatewayPlugin * plugin) {
  return static_cast<ros2_medkit_gateway::OpcuaPlugin *>(plugin);
}

extern "C" GATEWAY_PLUGIN_EXPORT OperationProvider * get_operation_provider(GatewayPlugin * plugin) {
  return static_cast<ros2_medkit_gateway::OpcuaPlugin *>(plugin);
}

extern "C" GATEWAY_PLUGIN_EXPORT FaultProvider * get_fault_provider(GatewayPlugin * plugin) {
  return static_cast<ros2_medkit_gateway::OpcuaPlugin *>(plugin);
}

extern "C" GATEWAY_PLUGIN_EXPORT LifecycleProvider * get_lifecycle_provider(GatewayPlugin * plugin) {
  return static_cast<ros2_medkit_gateway::OpcuaPlugin *>(plugin);
}
