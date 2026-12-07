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

#include "ros2_medkit_husarion_ugv/husarion_plugin.hpp"

#include <ros2_medkit_msgs/msg/fault.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <map>
#include <regex>
#include <stdexcept>
#include <utility>

namespace ros2_medkit_husarion_ugv {

using namespace ros2_medkit_gateway;

namespace {

constexpr int kStaleMinMs = 100;
constexpr int kStaleMaxMs = 3600000;
// The upper end keeps WARN and INFO flags and PASSED events inside the 3-reports-in-10-s
// local filter of the fault reporter.
constexpr int kReportMinMs = 100;
constexpr int kReportMaxMs = 3000;
// Added to the stale timeout until the first driver state message: the subscription needs time to match.
constexpr std::chrono::milliseconds kStartupGrace{5000};
// The gateway rejects an entity id longer than this.
constexpr size_t kMaxEntityIdLength = 256;
constexpr const char * kCategory = "currentData";

struct Flag {
  const char * name;
  bool value;
};

std::string upper(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });
  return s;
}

nlohmann::json flags_json(const std::vector<Flag> & flags) {
  nlohmann::json j = nlohmann::json::object();
  for (const auto & f : flags) {
    j[f.name] = f.value;
  }
  return j;
}

std::vector<Flag> fault_flags(const husarion_ugv_msgs::msg::FaultFlag & f) {
  return {{"overheat", f.overheat},
          {"overvoltage", f.overvoltage},
          {"undervoltage", f.undervoltage},
          {"short_circuit", f.short_circuit},
          {"emergency_stop", f.emergency_stop},
          {"motor_or_sensor_setup_fault", f.motor_or_sensor_setup_fault},
          {"mosfet_failure", f.mosfet_failure},
          {"default_config_loaded_at_startup", f.default_config_loaded_at_startup}};
}

std::vector<Flag> script_flags(const husarion_ugv_msgs::msg::ScriptFlag & f) {
  return {
      {"loop_error", f.loop_error}, {"encoder_disconnected", f.encoder_disconnected}, {"amp_limiter", f.amp_limiter}};
}

std::vector<Flag> runtime_errors(const husarion_ugv_msgs::msg::RuntimeError & f) {
  return {{"amps_limit_active", f.amps_limit_active},
          {"motor_stall", f.motor_stall},
          {"loop_error", f.loop_error},
          {"safety_stop_active", f.safety_stop_active},
          {"forward_limit_triggered", f.forward_limit_triggered},
          {"reverse_limit_triggered", f.reverse_limit_triggered},
          {"amps_trigger_activated", f.amps_trigger_activated}};
}

std::vector<Flag> driver_flags(const husarion_ugv_msgs::msg::DriverState & s) {
  return {{"motor_states_data_timed_out", s.motor_states_data_timed_out},
          {"driver_state_data_timed_out", s.driver_state_data_timed_out},
          {"can_error", s.can_error},
          {"heartbeat_timeout", s.heartbeat_timeout}};
}

// Battery health states a fault is raised for, by sensor_msgs/BatteryState value.
struct Health {
  uint8_t value;
  const char * name;
};
constexpr Health kHealthFaults[] = {
    {sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_OVERHEAT, "overheat"},
    {sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_DEAD, "dead"},
    {sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_OVERVOLTAGE, "overvoltage"},
    {sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNSPEC_FAILURE, "unspec_failure"},
    {sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_COLD, "cold"},
    {sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE, "watchdog_timer_expire"},
    {sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE, "safety_timer_expire"},
};

const std::vector<std::string> kDriverItems = {"voltage",
                                               "current",
                                               "temperature",
                                               "heatsink_temperature",
                                               "fault_flag",
                                               "script_flag",
                                               "channel_1_motor_runtime_error",
                                               "channel_2_motor_runtime_error",
                                               "motor_states_data_timed_out",
                                               "driver_state_data_timed_out",
                                               "can_error",
                                               "heartbeat_timeout"};
const std::vector<std::string> kBatteryItems = {"voltage",
                                                "current",
                                                "temperature",
                                                "charge",
                                                "percentage",
                                                "power_supply_status",
                                                "power_supply_health",
                                                "present",
                                                "charging",
                                                "charging_current",
                                                "current_battery_1",
                                                "current_battery_2",
                                                "charger_type"};
const std::vector<std::string> kComputerItems = {"cpu_percent", "cpu_temp", "avg_load_percent", "ram_usage_percent",
                                                 "disc_usage_percent"};
const std::vector<std::string> kPlatformItems = {"e_stop",
                                                 "aux_power",
                                                 "charger_connected",
                                                 "charger_enabled",
                                                 "digital_power",
                                                 "fan",
                                                 "led_control",
                                                 "motor_on",
                                                 "power_button",
                                                 "error",
                                                 "write_pdo_cmds_error",
                                                 "read_pdo_motor_states_error",
                                                 "read_pdo_driver_state_error",
                                                 "driver_state_messages",
                                                 "unknown_driver_messages",
                                                 "unknown_driver_names",
                                                 "fault_report_counts"};

std::string unit_of(const std::string & item) {
  if (item == "voltage") {
    return "V";
  }
  if (item == "current" || item == "charging_current" || item == "current_battery_1" || item == "current_battery_2") {
    return "A";
  }
  if (item == "temperature" || item == "heatsink_temperature" || item == "cpu_temp") {
    return "degC";
  }
  if (item.size() > 8 && item.compare(item.size() - 8, 8, "_percent") == 0) {
    return "%";
  }
  return "";
}

// Readable name of every data item, by id. Ids are what clients address.
const std::map<std::string, std::string> kItemNames = {
    {"voltage", "Voltage"},
    {"current", "Current"},
    {"temperature", "Temperature"},
    {"heatsink_temperature", "Heatsink temperature"},
    {"fault_flag", "Fault flags"},
    {"script_flag", "Script flags"},
    {"channel_1_motor_runtime_error", "Channel 1 runtime errors"},
    {"channel_2_motor_runtime_error", "Channel 2 runtime errors"},
    {"motor_states_data_timed_out", "Motor states data timed out"},
    {"driver_state_data_timed_out", "Driver state data timed out"},
    {"can_error", "CAN error"},
    {"heartbeat_timeout", "Heartbeat timeout"},
    {"charge", "Charge"},
    {"percentage", "Percentage"},
    {"power_supply_status", "Power supply status"},
    {"power_supply_health", "Power supply health"},
    {"present", "Present"},
    {"charging", "Charging"},
    {"charging_current", "Charging current"},
    {"current_battery_1", "Battery 1 current"},
    {"current_battery_2", "Battery 2 current"},
    {"charger_type", "Charger type"},
    {"cpu_percent", "CPU usage per core"},
    {"cpu_temp", "CPU temperature"},
    {"avg_load_percent", "Average load"},
    {"ram_usage_percent", "RAM usage"},
    {"disc_usage_percent", "Disc usage"},
    {"e_stop", "E-stop"},
    {"aux_power", "Auxiliary power"},
    {"charger_connected", "Charger connected"},
    {"charger_enabled", "Charger enabled"},
    {"digital_power", "Digital power"},
    {"fan", "Fan"},
    {"led_control", "LED control"},
    {"motor_on", "Motor on"},
    {"power_button", "Power button"},
    {"error", "Error"},
    {"write_pdo_cmds_error", "Write PDO commands error"},
    {"read_pdo_motor_states_error", "Read PDO motor states error"},
    {"read_pdo_driver_state_error", "Read PDO driver state error"},
    {"driver_state_messages", "Driver state messages"},
    {"unknown_driver_messages", "Unknown driver messages"},
    {"unknown_driver_names", "Unknown driver names"},
    {"fault_report_counts", "Fault report counts"},
};

std::string name_of(const std::string & item) {
  const auto it = kItemNames.find(item);
  return it == kItemNames.end() ? item : it->second;
}

// Receive time of a message, ISO 8601 UTC with milliseconds.
std::string iso_now() {
  const auto now = std::chrono::system_clock::now();
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  gmtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &tm);
  char out[40];
  std::snprintf(out, sizeof(out), "%s.%03dZ", buf, static_cast<int>(ms));
  return out;
}

nlohmann::json make_item(const std::string & item, const nlohmann::json * value, const std::string * received_at) {
  nlohmann::json j;
  j["id"] = item;
  j["name"] = name_of(item);
  j["category"] = kCategory;
  j["writable"] = false;
  const std::string unit = unit_of(item);
  if (!unit.empty()) {
    j["unit"] = unit;
  }
  if (value) {
    j["value"] = *value;
    if (received_at && !received_at->empty()) {
      j["x-medkit"] = {{"received_at", *received_at}};
    }
  } else {
    j["status"] = "no data yet";
  }
  return j;
}

}  // namespace

HusarionPlugin::~HusarionPlugin() {
  shutdown();
}

void HusarionPlugin::configure(const nlohmann::json & config) {
  configured_ = false;
  if (!config.is_object()) {
    throw std::invalid_argument("Invalid plugin configuration: expected an object");
  }
  for (const auto & item : config.items()) {
    const auto & key = item.key();
    if (key != "robot_id" && key != "model" && key != "namespace" && key != "stale_timeout_ms" &&
        key != "report_interval_ms" && key != "catalogue" && key != "path") {
      throw std::invalid_argument("Unknown option: " + key);
    }
  }
  if (config.contains("robot_id")) {
    if (!config["robot_id"].is_string() ||
        !std::regex_match(config["robot_id"].get<std::string>(), std::regex("[A-Za-z0-9_]+"))) {
      throw std::invalid_argument("Invalid robot_id: use letters, digits and underscore");
    }
    robot_id_ = config["robot_id"].get<std::string>();
  }
  if (config.contains("model")) {
    const std::string m = config["model"].is_string() ? config["model"].get<std::string>() : "";
    if (m != "panther" && m != "lynx") {
      throw std::invalid_argument("Invalid model: expected panther or lynx");
    }
    model_ = m;
  }
  drivers_ = model_ == "lynx" ? std::vector<std::string>{"default"} : std::vector<std::string>{"front", "rear"};
  {
    size_t suffix = std::string("_computer").size();
    for (const auto & d : drivers_) {
      suffix = std::max(suffix, std::string("_driver").size() + 1 + d.size());
    }
    const size_t max_len = kMaxEntityIdLength - suffix;
    if (robot_id_.size() > max_len) {
      throw std::invalid_argument("Invalid robot_id: at most " + std::to_string(max_len) + " characters for model " +
                                  model_ + ", so that every entity id stays within " +
                                  std::to_string(kMaxEntityIdLength));
    }
  }
  if (config.contains("namespace")) {
    if (!config["namespace"].is_string()) {
      throw std::invalid_argument("Invalid namespace: expected a string");
    }
    std::string ns = config["namespace"].get<std::string>();
    while (!ns.empty() && ns.front() == '/') {
      ns.erase(0, 1);
    }
    while (!ns.empty() && ns.back() == '/') {
      ns.pop_back();
    }
    if (!ns.empty() && !std::regex_match(ns, std::regex("[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*"))) {
      throw std::invalid_argument(
          "Invalid namespace: use ROS names (letters, digits, underscore, not starting with a digit) separated by '/'");
    }
    topic_prefix_ = ns.empty() ? "/" : "/" + ns + "/";
  }
  if (config.contains("stale_timeout_ms")) {
    const auto & v = config["stale_timeout_ms"];
    if (!v.is_number_integer() || v.get<int64_t>() < kStaleMinMs || v.get<int64_t>() > kStaleMaxMs) {
      throw std::invalid_argument("Invalid stale_timeout_ms: expected an integer from " + std::to_string(kStaleMinMs) +
                                  " to " + std::to_string(kStaleMaxMs));
    }
    stale_timeout_ = std::chrono::milliseconds(v.get<int64_t>());
  }
  if (config.contains("report_interval_ms")) {
    const auto & v = config["report_interval_ms"];
    if (!v.is_number_integer() || v.get<int64_t>() < kReportMinMs || v.get<int64_t>() > kReportMaxMs) {
      throw std::invalid_argument("Invalid report_interval_ms: expected an integer from " +
                                  std::to_string(kReportMinMs) + " to " + std::to_string(kReportMaxMs));
    }
    report_interval_ = std::chrono::milliseconds(v.get<int64_t>());
  }
  if (config.contains("catalogue")) {
    catalogue_.apply(config["catalogue"]);
  }
  configured_ = true;
}

std::string HusarionPlugin::driver_entity(const std::string & driver) const {
  return robot_id_ + "_" + driver + "_driver";
}

std::string HusarionPlugin::entity_id_of(Kind kind) const {
  switch (kind) {
    case Kind::kBattery:
      return robot_id_ + "_battery";
    case Kind::kComputer:
      return robot_id_ + "_computer";
    case Kind::kPlatform:
    case Kind::kDriver:
      return robot_id_;
  }
  return robot_id_;
}

bool HusarionPlugin::kind_of(const std::string & entity_id, Kind & kind) const {
  if (!configured_) {
    return false;
  }
  if (entity_id == robot_id_) {
    kind = Kind::kPlatform;
    return true;
  }
  if (entity_id == entity_id_of(Kind::kBattery)) {
    kind = Kind::kBattery;
    return true;
  }
  if (entity_id == entity_id_of(Kind::kComputer)) {
    kind = Kind::kComputer;
    return true;
  }
  for (const auto & d : drivers_) {
    if (entity_id == driver_entity(d)) {
      kind = Kind::kDriver;
      return true;
    }
  }
  return false;
}

std::vector<std::string> HusarionPlugin::item_names(const std::string & entity_id) const {
  Kind kind;
  if (!kind_of(entity_id, kind)) {
    return {};
  }
  switch (kind) {
    case Kind::kDriver:
      return kDriverItems;
    case Kind::kBattery:
      return kBatteryItems;
    case Kind::kComputer:
      return kComputerItems;
    case Kind::kPlatform:
      return kPlatformItems;
  }
  return {};
}

void HusarionPlugin::set_context(PluginContext & context) {
  ctx_ = as_ros_plugin_context(context);
  if (!configured_) {
    return;
  }
  auto * node = ctx_->node();
  if (!node) {
    log_warn("No ROS node: the plugin reads nothing");
    return;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_driver_state_ = std::chrono::steady_clock::now();
    last_battery_ = last_driver_state_;
    last_system_ = last_driver_state_;
    data_[robot_id_]["driver_state_messages"] = 0;
    data_[robot_id_]["unknown_driver_messages"] = 0;
    data_[robot_id_]["unknown_driver_names"] = nlohmann::json::array();
    data_[robot_id_]["fault_report_counts"] = nlohmann::json::object();
    // One reporter per component, built here: creating node entities is not thread-safe.
    std::vector<std::string> sources = {robot_id_, entity_id_of(Kind::kBattery), entity_id_of(Kind::kComputer)};
    for (const auto & d : drivers_) {
      sources.push_back(driver_entity(d));
    }
    for (const auto & source : sources) {
      reporters_[source] = std::make_unique<ros2_medkit_fault_reporter::FaultReporter>(*node, source);
    }
  }

  // The callbacks of the plugin run in a group of their own, so they never wait
  // for a gateway callback.
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  driver_sub_ = node->create_subscription<husarion_ugv_msgs::msg::RobotDriverState>(
      topic_prefix_ + "hardware/robot_driver_state", rclcpp::QoS(rclcpp::KeepLast(5)),
      [this](const husarion_ugv_msgs::msg::RobotDriverState & m) {
        on_driver_state(m);
      },
      options);
  io_sub_ = node->create_subscription<husarion_ugv_msgs::msg::IOState>(
      topic_prefix_ + "hardware/io_state", latched,
      [this](const husarion_ugv_msgs::msg::IOState & m) {
        on_io_state(m);
      },
      options);
  estop_sub_ = node->create_subscription<std_msgs::msg::Bool>(
      topic_prefix_ + "hardware/e_stop", latched,
      [this](const std_msgs::msg::Bool & m) {
        on_e_stop(m);
      },
      options);
  battery_sub_ = node->create_subscription<sensor_msgs::msg::BatteryState>(
      topic_prefix_ + "battery/battery_status", rclcpp::QoS(rclcpp::KeepLast(5)),
      [this](const sensor_msgs::msg::BatteryState & m) {
        on_battery(m);
      },
      options);
  charging_sub_ = node->create_subscription<husarion_ugv_msgs::msg::ChargingStatus>(
      topic_prefix_ + "battery/charging_status", rclcpp::QoS(rclcpp::KeepLast(5)),
      [this](const husarion_ugv_msgs::msg::ChargingStatus & m) {
        on_charging(m);
      },
      options);
  system_sub_ = node->create_subscription<husarion_ugv_msgs::msg::SystemStatus>(
      topic_prefix_ + "system_status", rclcpp::QoS(rclcpp::KeepLast(10)),
      [this](const husarion_ugv_msgs::msg::SystemStatus & m) {
        on_system(m);
      },
      options);
  // A quarter of the timeout, at least 50 ms: a stale driver is noticed within 1.25 timeouts, within 1.5 at 100 ms.
  const auto period = std::clamp(stale_timeout_ / 4, std::chrono::milliseconds(50), std::chrono::milliseconds(500));
  tick_timer_ = node->create_wall_timer(
      period,
      [this]() {
        on_tick();
      },
      group);
  report_timer_ = node->create_wall_timer(
      report_interval_,
      [this]() {
        on_report_tick();
      },
      group);
  log_info("Husarion plugin for " + model_ + " '" + robot_id_ + "' reads topics under " + topic_prefix_);
}

void HusarionPlugin::shutdown() {
  if (shutdown_requested_.exchange(true)) {
    return;
  }
  tick_timer_.reset();
  report_timer_.reset();
  driver_sub_.reset();
  io_sub_.reset();
  estop_sub_.reset();
  battery_sub_.reset();
  charging_sub_.reset();
  system_sub_.reset();
  std::lock_guard<std::mutex> lock(state_mutex_);
  reporters_.clear();
}

IntrospectionResult HusarionPlugin::introspect(const IntrospectionInput & /*input*/) {
  IntrospectionResult result;
  if (!configured_) {
    return result;
  }
  Area area;
  area.id = robot_id_ + "_area";
  area.name = "Husarion UGV " + robot_id_;
  area.namespace_path = "/" + area.id;
  area.source = "plugin";
  area.description = "Husarion " + model_ + " read from the topics of husarion_ugv_ros";
  result.new_entities.areas.push_back(area);

  auto add = [&](const std::string & id, const std::string & display, const std::string & description, bool child) {
    Component c;
    c.id = id;
    c.name = display;
    c.namespace_path = "/" + area.id;
    c.fqn = "/" + area.id + "/" + id;
    c.area = area.id;
    c.source = "plugin";
    c.description = description;
    if (child) {
      c.parent_component_id = robot_id_;
    }
    // A device has no ROS node: its faults are listed under its own id.
    c.external = true;
    result.new_entities.components.push_back(std::move(c));
  };
  add(robot_id_, "Husarion " + model_, "The robot platform: e-stop, io state and the plugin's counters", false);
  for (const auto & d : drivers_) {
    add(driver_entity(d), "Motor driver " + d, "Motor controller '" + d + "' of the " + model_, true);
  }
  add(entity_id_of(Kind::kBattery), "Battery", "Battery and charging status", true);
  add(entity_id_of(Kind::kComputer), "Computer", "Built-in computer status", true);
  return result;
}

tl::expected<dto::DataListResult, DataProviderErrorInfo> HusarionPlugin::list_data(const std::string & entity_id) {
  const auto names = item_names(entity_id);
  if (names.empty()) {
    return tl::make_unexpected(
        DataProviderErrorInfo{DataProviderError::EntityNotFound, "No Husarion data for entity: " + entity_id, 404});
  }
  nlohmann::json items = nlohmann::json::array();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto entity = data_.find(entity_id);
    const auto times = received_at_.find(entity_id);
    for (const auto & n : names) {
      const nlohmann::json * value = nullptr;
      const std::string * received = nullptr;
      if (entity != data_.end()) {
        const auto it = entity->second.find(n);
        if (it != entity->second.end()) {
          value = &it->second;
        }
      }
      if (times != received_at_.end()) {
        const auto t = times->second.find(n);
        if (t != times->second.end()) {
          received = &t->second;
        }
      }
      items.push_back(make_item(n, value, received));
    }
  }
  nlohmann::json body;
  body["entity_id"] = entity_id;
  body["items"] = std::move(items);
  return dto::DataListResult{std::move(body)};
}

tl::expected<dto::DataValue, DataProviderErrorInfo> HusarionPlugin::read_data(const std::string & entity_id,
                                                                              const std::string & resource_name) {
  const auto names = item_names(entity_id);
  if (names.empty()) {
    return tl::make_unexpected(
        DataProviderErrorInfo{DataProviderError::EntityNotFound, "No Husarion data for entity: " + entity_id, 404});
  }
  if (std::find(names.begin(), names.end(), resource_name) == names.end()) {
    return tl::make_unexpected(DataProviderErrorInfo{
        DataProviderError::ResourceNotFound, "Data point not found: " + resource_name + " on " + entity_id, 404});
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  const auto entity = data_.find(entity_id);
  if (entity != data_.end()) {
    const auto it = entity->second.find(resource_name);
    if (it != entity->second.end()) {
      // The single read is {id, data, ...}; list items carry the value as "value".
      const std::string * received = nullptr;
      const auto times = received_at_.find(entity_id);
      if (times != received_at_.end()) {
        const auto t = times->second.find(resource_name);
        if (t != times->second.end()) {
          received = &t->second;
        }
      }
      auto body = make_item(resource_name, &it->second, received);
      body["data"] = std::move(body["value"]);
      body.erase("value");
      return dto::DataValue{std::move(body)};
    }
  }
  return tl::make_unexpected(
      DataProviderErrorInfo{DataProviderError::Internal,
                            "No data yet for " + resource_name + " on " + entity_id + ": no message received", 503});
}

tl::expected<dto::DataWriteResult, DataProviderErrorInfo> HusarionPlugin::write_data(const std::string & entity_id,
                                                                                     const std::string & resource_name,
                                                                                     const nlohmann::json & /*value*/) {
  return tl::make_unexpected(
      DataProviderErrorInfo{DataProviderError::ReadOnly, resource_name + " on " + entity_id + " is read-only", 405});
}

bool HusarionPlugin::has_data(const std::string & entity_id) const {
  Kind kind;
  return kind_of(entity_id, kind);
}

void HusarionPlugin::set_item(const std::string & entity_id, const std::string & item, nlohmann::json value) {
  data_[entity_id][item] = std::move(value);
  received_at_[entity_id][item] = stamp_;
}

bool HusarionPlugin::suppressed(const FlagState & flag) const {
  switch (flag.group) {
    case Group::kDriverTopic:
      return driver_stale_ || (!flag.driver.empty() && missing_drivers_.count(flag.driver) > 0);
    case Group::kDriverMissing:
      return driver_stale_;
    case Group::kBattery:
      return battery_stale_ || battery_health_unknown_;
    case Group::kMeta:
      return false;
  }
  return false;
}

void HusarionPlugin::observe(const std::string & source_id, const std::string & code, bool active, Severity severity,
                             const std::string & message, Group group, const std::string & driver) {
  if (severity == Severity::kNone) {
    return;
  }
  auto & flag = flags_[code];
  flag.source_id = source_id;
  flag.message = message;
  flag.severity = severity;
  flag.active = active;
  flag.group = group;
  flag.driver = driver;
  // A flag seen for the first time is reported at once when it is true; a false one waits for the next interval.
  const bool changed = flag.reported_known ? flag.reported_active != active : active;
  // One edge per flag and report interval: the latest state wins and goes out with the next tick.
  if (changed && !flag.sent_in_period && !suppressed(flag)) {
    send(code, flag, true);
    flag.sent_in_period = true;
  }
}

void HusarionPlugin::send(const std::string & code, FlagState & flag, bool log_it) {
  flag.reported_known = true;
  flag.reported_active = flag.active;
  const auto reporter = reporters_.find(flag.source_id);
  if (reporter == reporters_.end()) {
    return;
  }
  auto & counts = data_[robot_id_]["fault_report_counts"][code];
  if (!counts.is_object()) {
    counts = nlohmann::json{{"failed", 0}, {"passed", 0}};
  }
  if (flag.active) {
    uint8_t sev = ros2_medkit_msgs::msg::Fault::SEVERITY_INFO;
    switch (flag.severity) {
      case Severity::kCritical:
        sev = ros2_medkit_msgs::msg::Fault::SEVERITY_CRITICAL;
        break;
      case Severity::kError:
        sev = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
        break;
      case Severity::kWarn:
        sev = ros2_medkit_msgs::msg::Fault::SEVERITY_WARN;
        break;
      case Severity::kInfo:
      case Severity::kNone:
        break;
    }
    if (log_it) {
      log_info("report FAILED " + code);
    }
    reporter->second->report(code, sev, flag.message);
    counts["failed"] = counts["failed"].get<int64_t>() + 1;
  } else {
    if (log_it) {
      log_info("report PASSED " + code);
    }
    reporter->second->report_passed(code);
    counts["passed"] = counts["passed"].get<int64_t>() + 1;
  }
}

void HusarionPlugin::on_report_tick() {
  if (shutdown_requested_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  for (auto & entry : flags_) {
    auto & flag = entry.second;
    if (suppressed(flag)) {
      // The report interval of a silenced flag ends too, so the first tick after its source returns sends it.
      flag.sent_in_period = false;
      continue;
    }
    const bool deferred = flag.reported_known ? flag.reported_active != flag.active : flag.active;
    if (flag.sent_in_period) {
      // An edge used this interval's report. A change since then goes out now and counts for the next interval.
      flag.sent_in_period = false;
      if (deferred) {
        send(entry.first, flag, true);
        flag.sent_in_period = true;
      }
      continue;
    }
    send(entry.first, flag, deferred);
    if (deferred) {
      flag.sent_in_period = true;
    }
  }
}

void HusarionPlugin::on_driver_state(const husarion_ugv_msgs::msg::RobotDriverState & msg) {
  if (shutdown_requested_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  const auto now = std::chrono::steady_clock::now();
  stamp_ = iso_now();
  last_driver_state_ = now;
  const bool was_stale = driver_stale_;
  driver_stale_ = false;
  ++driver_state_messages_;
  if (driver_state_messages_ == 1) {
    // A driver missing from the first message counts as missing from this moment.
    for (const auto & d : drivers_) {
      driver_last_seen_[d] = now;
    }
  }
  set_item(robot_id_, "driver_state_messages", driver_state_messages_);
  observe(robot_id_, "PLATFORM_DRIVER_STATE_STALE", false, catalogue_.severity("platform.driver_state_stale"),
          "No robot_driver_state message");

  set_item(robot_id_, "error", msg.error);
  set_item(robot_id_, "write_pdo_cmds_error", msg.write_pdo_cmds_error);
  set_item(robot_id_, "read_pdo_motor_states_error", msg.read_pdo_motor_states_error);
  set_item(robot_id_, "read_pdo_driver_state_error", msg.read_pdo_driver_state_error);
  const std::vector<Flag> platform = {{"write_pdo_cmds_error", msg.write_pdo_cmds_error},
                                      {"read_pdo_motor_states_error", msg.read_pdo_motor_states_error},
                                      {"read_pdo_driver_state_error", msg.read_pdo_driver_state_error}};
  for (const auto & f : platform) {
    observe(robot_id_, "PLATFORM_" + upper(f.name), f.value, catalogue_.severity(std::string("platform.") + f.name),
            std::string("Driver interface: ") + f.name, Group::kDriverTopic);
  }

  bool unknown_in_message = false;
  for (const auto & named : msg.driver_states) {
    if (std::find(drivers_.begin(), drivers_.end(), named.name) == drivers_.end()) {
      unknown_in_message = true;
      if (unknown_drivers_.insert(named.name).second) {
        log_warn("unknown driver name '" + named.name + "' for model " + model_ + ": no entity is created for it");
        set_item(robot_id_, "unknown_driver_names", nlohmann::json(unknown_drivers_));
      }
      continue;
    }
    const std::string entity = driver_entity(named.name);
    const std::string prefix = upper(named.name) + "_DRIVER_";
    const auto & s = named.state;
    driver_last_seen_[named.name] = now;
    drivers_seen_.insert(named.name);
    missing_drivers_.erase(named.name);
    observe(entity, prefix + "STATE_MISSING", false, catalogue_.severity("driver.state_missing"),
            "Driver '" + named.name + "' is not in the robot_driver_state messages");
    set_item(entity, "voltage", s.voltage);
    set_item(entity, "current", s.current);
    set_item(entity, "temperature", s.temperature);
    set_item(entity, "heatsink_temperature", s.heatsink_temperature);
    const auto ff = fault_flags(s.fault_flag);
    const auto sf = script_flags(s.script_flag);
    const auto c1 = runtime_errors(s.channel_1_motor_runtime_error);
    const auto c2 = runtime_errors(s.channel_2_motor_runtime_error);
    const auto df = driver_flags(s);
    set_item(entity, "fault_flag", flags_json(ff));
    set_item(entity, "script_flag", flags_json(sf));
    set_item(entity, "channel_1_motor_runtime_error", flags_json(c1));
    set_item(entity, "channel_2_motor_runtime_error", flags_json(c2));
    for (const auto & f : df) {
      set_item(entity, f.name, f.value);
    }
    const std::string label = named.name + " driver: ";
    for (const auto & f : ff) {
      observe(entity, prefix + upper(f.name), f.value, catalogue_.severity(std::string("fault_flag.") + f.name),
              label + f.name, Group::kDriverTopic, named.name);
    }
    for (const auto & f : sf) {
      observe(entity, prefix + upper(f.name), f.value, catalogue_.severity(std::string("script_flag.") + f.name),
              label + f.name, Group::kDriverTopic, named.name);
    }
    const std::vector<Flag> * channels[2] = {&c1, &c2};
    for (int ch = 0; ch < 2; ++ch) {
      for (const auto & f : *channels[ch]) {
        observe(entity, prefix + "CH" + std::to_string(ch + 1) + "_" + upper(f.name), f.value,
                catalogue_.severity(std::string("runtime_error.") + f.name),
                label + "channel " + std::to_string(ch + 1) + " " + f.name, Group::kDriverTopic, named.name);
      }
    }
    for (const auto & f : df) {
      observe(entity, prefix + upper(f.name), f.value, catalogue_.severity(std::string("driver.") + f.name),
              label + f.name, Group::kDriverTopic, named.name);
    }
  }
  if (unknown_in_message) {
    ++unknown_driver_messages_;
    set_item(robot_id_, "unknown_driver_messages", unknown_driver_messages_);
  }
  if (was_stale) {
    // The first message after a stale period decides which drivers are missing before a report tick can
    // send the state a driver had before the outage.
    update_missing_drivers(now);
  }
}

void HusarionPlugin::on_io_state(const husarion_ugv_msgs::msg::IOState & msg) {
  if (shutdown_requested_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  stamp_ = iso_now();
  set_item(robot_id_, "aux_power", msg.aux_power);
  set_item(robot_id_, "charger_connected", msg.charger_connected);
  set_item(robot_id_, "charger_enabled", msg.charger_enabled);
  set_item(robot_id_, "digital_power", msg.digital_power);
  set_item(robot_id_, "fan", msg.fan);
  set_item(robot_id_, "led_control", msg.led_control);
  set_item(robot_id_, "motor_on", msg.motor_on);
  set_item(robot_id_, "power_button", msg.power_button);
}

void HusarionPlugin::on_e_stop(const std_msgs::msg::Bool & msg) {
  if (shutdown_requested_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  stamp_ = iso_now();
  set_item(robot_id_, "e_stop", msg.data);
}

void HusarionPlugin::on_battery(const sensor_msgs::msg::BatteryState & msg) {
  if (shutdown_requested_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  stamp_ = iso_now();
  last_battery_ = std::chrono::steady_clock::now();
  battery_stale_ = false;
  ++battery_messages_;
  const std::string entity = entity_id_of(Kind::kBattery);
  observe(entity, "BATTERY_STATE_STALE", false, catalogue_.severity("battery.state_stale"),
          "No battery_status message");
  set_item(entity, "voltage", msg.voltage);
  set_item(entity, "current", msg.current);
  set_item(entity, "temperature", msg.temperature);
  set_item(entity, "charge", msg.charge);
  set_item(entity, "percentage", msg.percentage);
  set_item(entity, "power_supply_status", msg.power_supply_status);
  set_item(entity, "power_supply_health", msg.power_supply_health);
  set_item(entity, "present", msg.present);
  // UNKNOWN is no reading: the health flags keep their state and are not reported until a health is known.
  battery_health_unknown_ = msg.power_supply_health == sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
  if (battery_health_unknown_) {
    return;
  }
  for (const auto & h : kHealthFaults) {
    observe(entity, "BATTERY_" + upper(h.name), msg.power_supply_health == h.value,
            catalogue_.severity(std::string("battery.") + h.name), std::string("Battery health: ") + h.name,
            Group::kBattery);
  }
}

void HusarionPlugin::on_charging(const husarion_ugv_msgs::msg::ChargingStatus & msg) {
  if (shutdown_requested_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  stamp_ = iso_now();
  const std::string entity = entity_id_of(Kind::kBattery);
  set_item(entity, "charging", msg.charging);
  set_item(entity, "charging_current", msg.current);
  set_item(entity, "current_battery_1", msg.current_battery_1);
  set_item(entity, "current_battery_2", msg.current_battery_2);
  set_item(entity, "charger_type", msg.charger_type);
}

void HusarionPlugin::on_system(const husarion_ugv_msgs::msg::SystemStatus & msg) {
  if (shutdown_requested_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  stamp_ = iso_now();
  last_system_ = std::chrono::steady_clock::now();
  ++system_messages_;
  const std::string entity = entity_id_of(Kind::kComputer);
  observe(entity, "COMPUTER_STATUS_STALE", false, catalogue_.severity("computer.status_stale"),
          "No system_status message");
  set_item(entity, "cpu_percent", msg.cpu_percent);
  set_item(entity, "cpu_temp", msg.cpu_temp);
  set_item(entity, "avg_load_percent", msg.avg_load_percent);
  set_item(entity, "ram_usage_percent", msg.ram_usage_percent);
  set_item(entity, "disc_usage_percent", msg.disc_usage_percent);
}

void HusarionPlugin::on_tick() {
  if (shutdown_requested_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  const auto now = std::chrono::steady_clock::now();
  const std::string ms = std::to_string(stale_timeout_.count());
  // Until the first message the subscription needs time to match.
  auto is_stale = [&](std::chrono::steady_clock::time_point last, int64_t messages) {
    const auto allowed = messages == 0 ? stale_timeout_ + kStartupGrace : stale_timeout_;
    return now - last > allowed;
  };
  // A check of a source reports only what it has evidence for: PASSED needs a message, FAILED needs
  // the timeout to run out. Before both, the check reports nothing.
  driver_stale_ = is_stale(last_driver_state_, driver_state_messages_);
  if (driver_stale_ || driver_state_messages_ > 0) {
    observe(robot_id_, "PLATFORM_DRIVER_STATE_STALE", driver_stale_, catalogue_.severity("platform.driver_state_stale"),
            "No robot_driver_state message for " + ms + " ms");
  }
  battery_stale_ = is_stale(last_battery_, battery_messages_);
  if (battery_stale_ || battery_messages_ > 0) {
    observe(entity_id_of(Kind::kBattery), "BATTERY_STATE_STALE", battery_stale_,
            catalogue_.severity("battery.state_stale"), "No battery_status message for " + ms + " ms");
  }
  const bool system_stale = is_stale(last_system_, system_messages_);
  if (system_stale || system_messages_ > 0) {
    observe(entity_id_of(Kind::kComputer), "COMPUTER_STATUS_STALE", system_stale,
            catalogue_.severity("computer.status_stale"), "No system_status message for " + ms + " ms");
  }
  update_missing_drivers(now);
}

// A driver that is not in the messages while messages arrive. When the topic itself is stale the stale fault
// speaks for all drivers and the state of each driver stays as it was.
void HusarionPlugin::update_missing_drivers(std::chrono::steady_clock::time_point now) {
  const std::string ms = std::to_string(stale_timeout_.count());
  for (const auto & d : drivers_) {
    bool missing = missing_drivers_.count(d) > 0;
    if (!driver_stale_ && driver_state_messages_ > 0) {
      missing = now - driver_last_seen_[d] > stale_timeout_;
    }
    if (missing) {
      missing_drivers_.insert(d);
    } else {
      missing_drivers_.erase(d);
    }
    std::string message = "Driver '";
    message.append(d).append("' is not in the robot_driver_state messages for ").append(ms).append(" ms");
    // PASSED needs the driver to have appeared in a message.
    if (missing || drivers_seen_.count(d) > 0) {
      observe(driver_entity(d), upper(d) + "_DRIVER_STATE_MISSING", missing,
              catalogue_.severity("driver.state_missing"), message, Group::kDriverMissing);
    }
  }
}

}  // namespace ros2_medkit_husarion_ugv
