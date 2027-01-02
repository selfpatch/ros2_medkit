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

// Model of one motor controller with its motor and gearbox. No ROS and no Gazebo in here.
#pragma once

#include <algorithm>
#include <cmath>

namespace offmission_drive {

struct MotorParams {
  double gear = 40.0;         // motor turns per wheel turn
  double kt = 0.11;           // Nm per A, at the motor
  double efficiency = 0.85;   // of the gearbox
  double resistance = 0.12;   // ohm
  double max_current = 28.0;  // A
  double max_accel = 2.5;     // rad/s^2 at the wheel, the ramp of the controller
  double kp = 14.0;           // A per rad/s
  double ki = 45.0;           // A per rad
  double ambient = 27.0;      // degrees Celsius
  double thermal_resistance = 0.9;
  double thermal_capacity = 420.0;
};

/// Speed controller of the two wheels on one side of the robot.
class MotorController {
 public:
  explicit MotorController(const MotorParams & params = {}) : temperature(params.ambient), params_(params) {
  }

  /// Takes the requested and the measured wheel speed in rad/s, returns the torque for the wheels of this side in Nm.
  double update(double requested, double measured, double supply, double dt) {
    last_command = requested;
    supply_voltage = supply;
    const double step = params_.max_accel * dt;
    ramp_ += std::clamp(requested - ramp_, -step, step);
    const double error = ramp_ - measured;

    // The turning motor works against the supply, so less current is possible at high speed.
    const double back_emf = params_.kt * params_.gear * measured;
    const double possible = std::max(0.0, (supply - std::abs(back_emf)) / params_.resistance);
    const double limit = std::min(params_.max_current, possible);
    const double wanted = params_.kp * error + params_.ki * integral_;
    current = std::clamp(wanted, -limit, limit);
    if (wanted == current || error * wanted < 0) {
      integral_ += error * dt;
    }

    const double heat = current * current * params_.resistance;
    const double cooling = (temperature - params_.ambient) / params_.thermal_resistance;
    temperature += dt * (heat - cooling) / params_.thermal_capacity;
    power = back_emf * current + heat;
    return current * params_.kt * params_.gear * params_.efficiency;
  }

  void reset() {
    ramp_ = integral_ = current = power = 0.0;
  }

  double current = 0.0;
  double supply_voltage = 0.0;
  double temperature;
  double power = 0.0;
  double last_command = 0.0;

 private:
  MotorParams params_;
  double ramp_ = 0.0;
  double integral_ = 0.0;
};

}  // namespace offmission_drive
