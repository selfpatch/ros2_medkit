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

// The drive of the simulated robot as a ros2_control hardware component. It plays the role of the CAN bus and the two
// motor controllers: it reads the wheel encoders from the simulator, runs one MotorController per side and sends the
// torque back to the wheels. Gazebo never gets a speed, only a torque.
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/model.pb.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <gz/transport/Node.hh>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "motor_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace offmission_drive {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class DriveSystem : public hardware_interface::SystemInterface {
 public:
  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override {
    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    sides_[0].name = "left_motor_controller";
    sides_[1].name = "right_motor_controller";
    for (const auto & joint : info_.joints) {
      Wheel wheel;
      wheel.name = joint.name;
      wheel.side = joint.name.rfind("left", 0) == 0 ? 0 : 1;
      wheels_.push_back(wheel);
    }
    if (wheels_.size() != 4) {
      RCLCPP_ERROR(rclcpp::get_logger("offmission_drive"), "expected 4 wheels, got %zu", wheels_.size());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> interfaces;
    for (auto & wheel : wheels_) {
      interfaces.emplace_back(wheel.name, hardware_interface::HW_IF_POSITION, &wheel.position);
      interfaces.emplace_back(wheel.name, hardware_interface::HW_IF_VELOCITY, &wheel.velocity);
    }
    for (auto & side : sides_) {
      interfaces.emplace_back(side.name, "current", &side.controller.current);
      interfaces.emplace_back(side.name, "voltage", &side.controller.supply_voltage);
      interfaces.emplace_back(side.name, "temperature", &side.controller.temperature);
      interfaces.emplace_back(side.name, "last_command", &side.controller.last_command);
    }
    return interfaces;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> interfaces;
    for (auto & wheel : wheels_) {
      interfaces.emplace_back(wheel.name, hardware_interface::HW_IF_VELOCITY, &wheel.command);
    }
    return interfaces;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & /*previous_state*/) override {
    for (auto & wheel : wheels_) {
      wheel.command = 0.0;
      // Only once: while the first publisher exists, Gazebo returns an invalid one for the same topic.
      if (!wheel.torque) {
        wheel.torque = node_.Advertise<gz::msgs::Double>("/model/robot/joint/" + wheel.name + "/cmd_force");
      }
    }
    for (auto & side : sides_) {
      side.controller.reset();
    }
    if (!parked_) {
      parked_ = node_.Advertise<gz::msgs::Boolean>("/robot/parked");
    }
    cycles_without_encoder_ = kMaxCyclesWithoutEncoder + 1;
    standing_for_ = 0.0;
    if (!node_.Subscribe("/robot/joint_state", &DriveSystem::on_joint_state, this)) {
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) override {
    node_.Unsubscribe("/robot/joint_state");
    const gz::msgs::Double zero;
    for (auto & wheel : wheels_) {
      wheel.torque.Publish(zero);
    }
    return CallbackReturn::SUCCESS;
  }

  return_type read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override {
    const std::lock_guard<std::mutex> lock(encoder_mutex_);
    for (auto & wheel : wheels_) {
      wheel.position = wheel.encoder_position;
      wheel.velocity = wheel.encoder_velocity;
    }
    cycles_without_encoder_ = encoder_count_ == last_encoder_count_ ? cycles_without_encoder_ + 1 : 0;
    last_encoder_count_ = encoder_count_;
    return return_type::OK;
  }

  return_type write(const rclcpp::Time & /*time*/, const rclcpp::Duration & period) override {
    const double dt = std::clamp(period.seconds(), 0.0, 0.02);
    double power = 0.0;
    bool moving = false;
    for (int i = 0; i < 2; ++i) {
      auto & controller = sides_[i].controller;
      const Average average = average_of_side(i);
      moving = moving || std::abs(average.command) > 0.01;
      double torque = 0.0;
      const bool blind = cycles_without_encoder_ > kMaxCyclesWithoutEncoder;
      if (blind) {
        controller.reset();
      } else {
        torque = controller.update(average.command, average.velocity, supply_voltage_, dt);
      }
      power += controller.power;
      for (auto & wheel : wheels_) {
        if (wheel.side != i) {
          continue;
        }
        // A chain couples both wheels of a side, so they turn together.
        const double chain =
            kChainStiffness * (average.position - wheel.position) + kChainDamping * (average.velocity - wheel.velocity);
        gz::msgs::Double message;
        message.set_data(blind ? 0.0 : torque / 2 + chain);
        wheel.torque.Publish(message);
      }
    }
    publish_parked(moving, dt);
    const double load_current = std::max(0.0, power) / kNominalVoltage;
    supply_voltage_ += 0.2 * (kFullVoltage - kBatteryResistance * load_current - supply_voltage_);
    return return_type::OK;
  }

 private:
  struct Wheel {
    std::string name;
    int side = 0;
    double position = 0.0;
    double velocity = 0.0;
    double command = 0.0;
    double encoder_position = 0.0;
    double encoder_velocity = 0.0;
    gz::transport::Node::Publisher torque;
  };
  struct Side {
    std::string name;
    MotorController controller;
  };
  struct Average {
    double command = 0.0;
    double velocity = 0.0;
    double position = 0.0;
  };

  Average average_of_side(int side) const {
    Average average;
    for (const auto & wheel : wheels_) {
      if (wheel.side == side) {
        average.command += wheel.command / 2;
        average.velocity += wheel.velocity / 2;
        average.position += wheel.position / 2;
      }
    }
    if (!std::isfinite(average.command)) {
      average.command = 0.0;
    }
    return average;
  }

  /// Tells the tyres in the simulator that the robot stands (see tyre_grip.cpp): at each change and twice per second.
  void publish_parked(bool moving, double dt) {
    standing_for_ = moving ? 0.0 : standing_for_ + dt;
    since_parked_message_ += dt;
    const bool parked = standing_for_ > 2.0;
    if (parked == was_parked_ && since_parked_message_ < 0.5) {
      return;
    }
    gz::msgs::Boolean message;
    message.set_data(parked);
    parked_.Publish(message);
    was_parked_ = parked;
    since_parked_message_ = 0.0;
  }

  void on_joint_state(const gz::msgs::Model & message) {
    const std::lock_guard<std::mutex> lock(encoder_mutex_);
    for (const auto & joint : message.joint()) {
      for (auto & wheel : wheels_) {
        if (wheel.name == joint.name()) {
          wheel.encoder_position = joint.axis1().position();
          wheel.encoder_velocity = joint.axis1().velocity();
        }
      }
    }
    ++encoder_count_;
  }

  static constexpr double kChainStiffness = 500.0;     // Nm/rad
  static constexpr double kChainDamping = 18.0;        // Nm s/rad
  static constexpr int kMaxCyclesWithoutEncoder = 50;  // 0.2 s at 250 Hz, then the wheels get no torque
  static constexpr double kNominalVoltage = 48.0;      // V
  static constexpr double kFullVoltage = 50.4;         // V
  static constexpr double kBatteryResistance = 0.06;   // ohm

  std::vector<Wheel> wheels_;
  std::array<Side, 2> sides_;
  double supply_voltage_ = kFullVoltage;

  std::mutex encoder_mutex_;  // guards the encoder values and their count
  uint64_t encoder_count_ = 0;
  uint64_t last_encoder_count_ = 0;
  int cycles_without_encoder_ = kMaxCyclesWithoutEncoder + 1;

  double standing_for_ = 0.0;
  double since_parked_message_ = 0.0;
  bool was_parked_ = false;
  gz::transport::Node::Publisher parked_;
  gz::transport::Node node_;  // last, so that no callback runs after the other members are gone
};

}  // namespace offmission_drive

PLUGINLIB_EXPORT_CLASS(offmission_drive::DriveSystem, hardware_interface::SystemInterface)
