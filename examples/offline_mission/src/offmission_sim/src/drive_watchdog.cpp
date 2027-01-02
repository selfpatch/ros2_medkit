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

// Takes the torque away from the wheels when the drive of the robot goes silent. Gazebo keeps the last torque of a
// joint until it gets a new one, so a robot whose software crashed would drive on. A real motor controller switches
// off when it hears nothing. The drive reports on /robot/parked twice per second, that is its sign of life here.
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>

#include <atomic>
#include <chrono>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <iostream>
#include <string>
#include <vector>

class DriveWatchdog : public gz::sim::System, public gz::sim::ISystemPreUpdate {
 public:
  DriveWatchdog() {
    for (const char * wheel : {"left_front", "left_rear", "right_front", "right_rear"}) {
      torques_.push_back(node_.Advertise<gz::msgs::Double>("/model/robot/joint/" + std::string(wheel) + "/cmd_force"));
    }
    node_.Subscribe("/robot/parked", &DriveWatchdog::on_sign_of_life, this);
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & /*ecm*/) override {
    if (heard_.exchange(false)) {
      last_heard_ = info.simTime;
      active_ = true;
    }
    if (!active_ || info.simTime - last_heard_ < std::chrono::seconds(1)) {
      return;
    }
    active_ = false;
    std::cerr << "the drive of the robot is silent, no more torque" << std::endl;
    const gz::msgs::Double zero;
    for (auto & torque : torques_) {
      torque.Publish(zero);
    }
  }

 private:
  void on_sign_of_life(const gz::msgs::Boolean & /*message*/) {
    heard_ = true;
  }

  std::vector<gz::transport::Node::Publisher> torques_;
  std::atomic<bool> heard_{false};
  std::chrono::steady_clock::duration last_heard_{0};
  bool active_ = false;
  gz::transport::Node node_;  // last, so that no callback runs after the other members are gone
};

GZ_ADD_PLUGIN(DriveWatchdog, gz::sim::System, DriveWatchdog::ISystemPreUpdate)
