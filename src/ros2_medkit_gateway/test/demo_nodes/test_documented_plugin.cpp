// Copyright 2026 Daniel Foth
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

#include "ros2_medkit_gateway/core/openapi/route_descriptions.hpp"
#include "ros2_medkit_gateway/core/plugins/gateway_plugin.hpp"

using namespace ros2_medkit_gateway;

class TestDocumentedPlugin : public GatewayPlugin {
 public:
  std::string name() const override {
    return "documented_plugin";
  }
  void configure(const nlohmann::json & /*config*/) override {
  }
  std::vector<PluginRoute> get_routes() override {
    return {{"GET", "x-documented/ping", [](const PluginRequest &, PluginResponse & res) {
               res.send_json({{"response", "pong"}});
             }}};
  }
};

extern "C" GATEWAY_PLUGIN_EXPORT int plugin_api_version() {
  return PLUGIN_API_VERSION;
}

extern "C" GATEWAY_PLUGIN_EXPORT GatewayPlugin * create_plugin() {
  return new TestDocumentedPlugin();
}

extern "C" GATEWAY_PLUGIN_EXPORT openapi::RouteDescriptions describe_plugin_routes() {
  openapi::RouteDescriptionBuilder builder;
  openapi::OperationDesc op;
  op.response(200, openapi::SchemaDesc::object().property("response", openapi::SchemaDesc::string()));
  builder.add("/x-documented/ping").get(std::move(op));
  return builder.build();
}
