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

// Tyres of the robot in Gazebo. The contact model needs a little slip, so that four fixed wheels can turn the robot.
// With the same slip a parked robot creeps sideways down a slope, metres in a few minutes, which real tyres do not do.
// So this plugin takes the slip away while the drive says that the robot is parked, and gives it back after that.
#include <gz/msgs/boolean.pb.h>

#include <atomic>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/SlipComplianceCmd.hh>
#include <gz/transport/Node.hh>
#include <memory>
#include <vector>

class TyreGrip : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
                 gz::sim::EntityComponentManager & /*ecm*/, gz::sim::EventManager & /*events*/) override {
    model_ = gz::sim::Model(entity);
    slip_ = {sdf->Get<double>("slip1"), sdf->Get<double>("slip2")};
    node_.Subscribe("/robot/parked", &TyreGrip::on_parked, this);
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override {
    if (info.paused) {
      return;
    }
    if (tyres_.empty()) {
      find_tyres(ecm);
    }
    const std::vector<double> slip = parked_ ? std::vector<double>{0.0, 0.0} : slip_;
    for (const auto tyre : tyres_) {
      ecm.SetComponentData<gz::sim::components::SlipComplianceCmd>(tyre, slip);
    }
  }

 private:
  void find_tyres(const gz::sim::EntityComponentManager & ecm) {
    for (const char * name : {"left_front_wheel", "left_rear_wheel", "right_front_wheel", "right_rear_wheel"}) {
      const auto link = model_.LinkByName(ecm, name);
      if (link == gz::sim::kNullEntity) {
        continue;
      }
      for (const auto collision : ecm.ChildrenByComponents(link, gz::sim::components::Collision())) {
        tyres_.push_back(collision);
      }
    }
  }

  void on_parked(const gz::msgs::Boolean & message) {
    parked_ = message.data();
  }

  gz::sim::Model model_;
  std::vector<double> slip_;
  std::vector<gz::sim::Entity> tyres_;
  std::atomic<bool> parked_{false};
  gz::transport::Node node_;  // last, so that no callback runs after the other members are gone
};

GZ_ADD_PLUGIN(TyreGrip, gz::sim::System, TyreGrip::ISystemConfigure, TyreGrip::ISystemPreUpdate)
