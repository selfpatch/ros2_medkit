// Copyright 2026 ahmedsleem109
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

// Paints the lamp of the robot in the colour that the robot asks for on /robot/status_light.
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/color.pb.h>
#include <gz/msgs/visual.pb.h>

#include <functional>
#include <gz/transport/Node.hh>
#include <iostream>

int main() {
  gz::transport::Node node;
  std::function<void(const gz::msgs::Boolean &, bool)> on_reply = [](const gz::msgs::Boolean & reply, bool ok) {
    if (!ok || !reply.data()) {
      std::cerr << "status light not set" << std::endl;
    }
  };
  std::function<void(const gz::msgs::Color &)> on_colour = [&](const gz::msgs::Color & colour) {
    gz::msgs::Visual visual;
    visual.set_name("status_light");
    visual.set_parent_name("lamp");
    auto * material = visual.mutable_material();
    for (auto * part : {material->mutable_ambient(), material->mutable_diffuse(), material->mutable_emissive()}) {
      *part = colour;
      part->set_a(1);
    }
    // Not the blocking request: it cannot finish inside of a callback.
    node.Request("/world/farm/visual_config", visual, on_reply);
  };
  if (!node.Subscribe("/robot/status_light", on_colour)) {
    return 1;
  }
  gz::transport::waitForShutdown();
  return 0;
}
