// Copyright 2025 mfaferek93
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

#include "ros2_medkit_fault_reporter/fault_reporter.hpp"

#include <algorithm>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <random>
#include <utility>
#include <vector>

#include "rclcpp/node_interfaces/node_timers.hpp"
#include "rclcpp/version.h"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros2_medkit_fault_reporter/core/delivery_queue.hpp"

namespace ros2_medkit_fault_reporter {

namespace {

using Clock = std::chrono::steady_clock;
using ReportFault = ros2_medkit_msgs::srv::ReportFault;
using ros2_medkit::fault_detection::FaultReport;
using ros2_medkit::fault_detection::ReportKind;

/// The longest time a manager that comes or goes stays unnoticed while reports wait.
constexpr double kMaxTimerPeriodSec = 0.5;

/// The requests of one report that may still be answered. An older one is given up for a new one, so a
/// manager that never answers does not grow the client's list.
constexpr size_t kMaxRequestsPerReport = 4;

std::function<double()> random_unit() {
  return [engine = std::mt19937_64(std::random_device{}()),
          unit = std::uniform_real_distribution<double>(0.0, 1.0)]() mutable {
    return unit(engine);
  };
}

std::shared_ptr<ReportFault::Request> to_request(const FaultReport & report) {
  using Request = ReportFault::Request;
  static_assert(static_cast<uint8_t>(ReportKind::kFailed) == Request::EVENT_FAILED,
                "ReportKind::kFailed must match ReportFault EVENT_FAILED");
  static_assert(static_cast<uint8_t>(ReportKind::kPassed) == Request::EVENT_PASSED,
                "ReportKind::kPassed must match ReportFault EVENT_PASSED");
  auto request = std::make_shared<Request>();
  request->fault_code = report.fault_code;
  request->event_type = static_cast<uint8_t>(report.kind);
  request->severity = report.severity;
  request->description = report.description;
  request->source_id = report.source_id;
  return request;
}

}  // namespace

// Confirms delivery: sends the requests that core::DeliveryQueue asks for, hands it the answers and tells
// it whether the FaultManager service is there.
struct FaultReporter::Delivery : std::enable_shared_from_this<FaultReporter::Delivery> {
  // Deliveries whose reporter is destroyed while they hold reports. One per context, owned by it;
  // the context's shutdown drops what is left, with a warning per fault code.
  struct Orphans : std::enable_shared_from_this<Orphans> {
    void watch(rclcpp::Context & owner) {
      std::call_once(watched, [this, &owner]() {
        std::weak_ptr<Orphans> weak = weak_from_this();
        owner.add_on_shutdown_callback([weak]() {
          if (auto self = weak.lock()) {
            self->drop_all();
          }
        });
      });
    }

    // The new delivery keeps what fits its own max_pending together with the reports held already.
    // Those stay, also when they came from a node with a larger max_pending.
    void adopt(const std::shared_ptr<Delivery> & delivery) {
      std::lock_guard<std::mutex> lock(mutex);
      size_t waiting = 0;
      for (const auto & entry : held) {
        waiting += entry.second->pending_count();
      }
      const auto cap = static_cast<size_t>(delivery->config.max_pending);
      delivery->shrink(waiting < cap ? cap - waiting : 0);
      if (delivery->pending_count() > 0) {
        held[delivery.get()] = delivery;
      }
    }

    void forget(const Delivery * delivery) {
      std::shared_ptr<Delivery> last;  // destroyed after the lock is released
      std::lock_guard<std::mutex> lock(mutex);
      auto it = held.find(delivery);
      if (it != held.end()) {
        last = std::move(it->second);
        held.erase(it);
      }
    }

    void drop_all() {
      std::map<const Delivery *, std::shared_ptr<Delivery>> taken;
      {
        std::lock_guard<std::mutex> lock(mutex);
        taken.swap(held);
      }
      for (auto & entry : taken) {
        entry.second->drop_pending();
      }
    }

    std::mutex mutex;
    std::map<const Delivery *, std::shared_ptr<Delivery>> held;
    std::once_flag watched;
  };

  Delivery(rclcpp::Client<ReportFault>::SharedPtr c, const rclcpp::Logger & l, const core::DeliveryConfig & cfg,
           const rclcpp::Context::SharedPtr & ctx)
    : client(std::move(c)), logger(l), config(cfg), context(ctx), queue(cfg, random_unit()) {
  }

  // Returns false when the report was dropped because max_pending reports already wait.
  bool enqueue(const FaultReport & report) {
    std::lock_guard<std::mutex> lock(mutex);
    const auto now = Clock::now();
    look_for_manager_locked(now);
    const auto pushed = queue.push(report);
    if (!pushed.queued) {
      RCLCPP_WARN(logger, "%zu reports wait for the FaultManager, dropping the report for '%s'", queue.size(),
                  report.fault_code.c_str());
      return false;
    }
    if (!pushed.trimmed.empty()) {
      RCLCPP_WARN(logger, "%zu reports wait for the FaultManager, dropping older repeats of '%s'", queue.size(),
                  pushed.trimmed.c_str());
    }
    send_locked(queue.take_due(report.fault_code, now));
    notify_locked();
    arm_timer_locked();
    return true;
  }

  size_t pending_count() {
    std::lock_guard<std::mutex> lock(mutex);
    return queue.size();
  }

  // The reporter is destroyed. Pending reports stay here, held by the context, and are sent until
  // confirmed or dropped like any other.
  void release() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (queue.size() == 0) {
        stop_timer_locked();
        return;
      }
    }
    auto ctx = context.lock();
    if (!ctx || !ctx->is_valid()) {
      drop_pending();
      return;
    }
    auto registry = ctx->get_sub_context<Orphans>();
    registry->watch(*ctx);
    {
      std::lock_guard<std::mutex> lock(mutex);
      orphans = registry;
    }
    registry->adopt(shared_from_this());
    if (!ctx->is_valid()) {
      registry->drop_all();  // the shutdown ran before the adoption
    }
  }

  // Drops reports until at most max wait, with a warning per fault code.
  void shrink(size_t max) {
    std::lock_guard<std::mutex> lock(mutex);
    for (const auto & [code, count] : queue.shrink(max)) {
      RCLCPP_WARN(logger,
                  "Too many reports of destroyed reporters wait for the FaultManager, dropping %zu report(s) for '%s'",
                  count, code.c_str());
      if (!queue.holds(code)) {
        forget_requests_locked(code);
      }
    }
  }

  // Drops every pending report, with a warning per fault code.
  void drop_pending() {
    std::lock_guard<std::mutex> lock(mutex);
    for (const auto & [code, count] : queue.shrink(0)) {
      RCLCPP_WARN(logger, "Shut down before the FaultManager answered, dropping %zu report(s) for '%s'", count,
                  code.c_str());
      forget_requests_locked(code);
    }
    stop_timer_locked();
  }

  void on_response(const std::string & code, uint64_t report_id, bool accepted) {
    std::shared_ptr<Orphans> done;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!queue.answered(code, report_id)) {
        return;  // the report left the queue before its answer came
      }
      forget_requests_locked(code);
      if (!accepted) {
        RCLCPP_WARN(logger, "The FaultManager refused the report for '%s', see the FaultManager log", code.c_str());
      }
      send_locked(queue.take_due(code, Clock::now()));
      done = drained_orphans_locked();
    }
    if (done) {
      done->forget(this);
    }
  }

  void on_timer() {
    std::shared_ptr<Orphans> done;
    {
      std::lock_guard<std::mutex> lock(mutex);
      const auto now = Clock::now();
      look_for_manager_locked(now);
      send_locked(queue.take_due(now));
      notify_locked();
      if (queue.size() == 0 && timer) {
        timer->cancel();
      }
      done = drained_orphans_locked();
    }
    if (done) {
      done->forget(this);
    }
  }

  std::mutex mutex;
  rclcpp::TimerBase::SharedPtr timer;

 private:
  void arm_timer_locked() {
    if (timer && timer->is_canceled()) {
      timer->reset();
    }
  }

  void stop_timer_locked() {
    if (timer) {
      timer->cancel();
      timer.reset();
    }
  }

  // The registry that holds this delivery once it has nothing left to send, else null.
  std::shared_ptr<Orphans> drained_orphans_locked() {
    return queue.size() == 0 ? orphans.lock() : nullptr;
  }

  void look_for_manager_locked(Clock::time_point now) {
    for (const auto & code : queue.set_visible(client->service_is_ready(), now)) {
      forget_requests_locked(code);
    }
  }

  void notify_locked() {
    switch (queue.take_notice()) {
      case core::DeliveryQueue::Notice::kWaiting:
        RCLCPP_WARN(logger, "The FaultManager service is not available, reports wait for it");
        break;
      case core::DeliveryQueue::Notice::kBack:
        RCLCPP_INFO(logger, "The FaultManager service is available, sending the reports that waited");
        break;
      case core::DeliveryQueue::Notice::kNone:
        break;
    }
  }

  // The front report of code leaves the queue, or the manager is gone: no answer to it is awaited.
  void forget_requests_locked(const std::string & code) {
    const auto it = requests.find(code);
    if (it == requests.end()) {
      return;
    }
    for (const int64_t request_id : it->second) {
      client->remove_pending_request(request_id);
    }
    requests.erase(it);
  }

  void send_locked(const core::DeliveryQueue::Due & due) {
    for (const auto & code : due.gave_up) {
      RCLCPP_WARN(logger, "No response from the FaultManager after %d attempts, dropping the report for '%s'",
                  config.max_attempts, code.c_str());
      forget_requests_locked(code);
    }
    for (const auto & send : due.send) {
      const std::string & code = send.report.fault_code;
      if (send.unanswered_for) {
        RCLCPP_DEBUG(logger, "No response for the report for '%s' after %.3f s, sending attempt %d", code.c_str(),
                     send.unanswered_for->count(), send.attempt);
      }
      // The requests before this one stay: the first answer to any of them counts.
      auto & sent = requests[code];
      if (sent.size() == kMaxRequestsPerReport) {
        client->remove_pending_request(sent.front());
        sent.pop_front();
      }
      std::weak_ptr<Delivery> weak = weak_from_this();
      sent.push_back(
          client
              ->async_send_request(to_request(send.report),
                                   [weak, code,
                                    id = send.id](rclcpp::Client<ReportFault>::SharedFuture
                                                      answer) {  // NOLINT(performance-unnecessary-value-param)
                                     if (auto self = weak.lock()) {
                                       self->on_response(code, id, answer.get()->accepted);
                                     }
                                   })
              .request_id);
    }
  }

  rclcpp::Client<ReportFault>::SharedPtr client;
  rclcpp::Logger logger;
  core::DeliveryConfig config;
  std::weak_ptr<rclcpp::Context> context;
  std::weak_ptr<Orphans> orphans;
  core::DeliveryQueue queue;
  std::map<std::string, std::deque<int64_t>> requests;  // the client's ids of the front report's requests
};

FaultReporter::FaultReporter(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_base,
                             const rclcpp::node_interfaces::NodeGraphInterface::SharedPtr & node_graph,
                             const rclcpp::node_interfaces::NodeServicesInterface::SharedPtr & node_services,
                             const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & node_params,
                             const rclcpp::Logger & logger, const std::string & source_id,
                             const std::string & service_name)
  : FaultReporter(node_base, node_graph, node_services, node_params, nullptr, logger, source_id, service_name) {
}

FaultReporter::FaultReporter(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_base,
                             const rclcpp::node_interfaces::NodeGraphInterface::SharedPtr & node_graph,
                             const rclcpp::node_interfaces::NodeServicesInterface::SharedPtr & node_services,
                             const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & node_params,
                             const rclcpp::node_interfaces::NodeTimersInterface::SharedPtr & node_timers,
                             const rclcpp::Logger & logger, const std::string & source_id,
                             const std::string & service_name)
  : source_id_(source_id)
  , logger_(logger)
  , delivery_config_(load_delivery_config(node_params, logger))
  , core_(source_id, load_parameters(node_params, logger),
          [this](const ros2_medkit::fault_detection::FaultReport & report) {
            return send_report(report);
          }) {
  // Validate source_id
  if (source_id_.empty()) {
    RCLCPP_WARN(logger_, "FaultReporter created with empty source_id, fault origins will be difficult to trace");
  }

  // Create service client. It outlives the node handle used to construct it, but still relies on the
  // ROS context and the node interfaces staying valid - reporting after node teardown / rclcpp shutdown
  // is not safe.
#if RCLCPP_VERSION_GTE(29, 0, 0)  // Kilted and later
  client_ = rclcpp::create_client<ros2_medkit_msgs::srv::ReportFault>(
      node_base, node_graph, node_services, service_name,
      rclcpp::ServicesQoS().keep_last(static_cast<size_t>(delivery_config_.reply_queue_depth)));
#else  // Humble, Jazzy
  rmw_qos_profile_t qos = rmw_qos_profile_services_default;
  qos.depth = static_cast<size_t>(delivery_config_.reply_queue_depth);
  client_ = rclcpp::create_client<ros2_medkit_msgs::srv::ReportFault>(node_base, node_graph, node_services,
                                                                      service_name, qos, nullptr);
#endif

  delivery_ = std::make_shared<Delivery>(client_, logger_, delivery_config_, node_base->get_context());
  std::weak_ptr<Delivery> weak = delivery_;
  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(std::min(delivery_config_.ack_timeout_sec / 2.0, kMaxTimerPeriodSec)));
  delivery_->timer = std::make_shared<rclcpp::WallTimer<std::function<void()>>>(
      period,
      [weak]() {
        if (auto self = weak.lock()) {
          self->on_timer();
        }
      },
      node_base->get_context());
  // Without a timers interface the timer goes to the node's default callback group all the same.
  if (node_timers) {
    node_timers->add_timer(delivery_->timer, nullptr);
  } else {
    rclcpp::node_interfaces::NodeTimers(node_base.get()).add_timer(delivery_->timer, nullptr);
  }
  delivery_->timer->cancel();

  RCLCPP_DEBUG(logger_, "FaultReporter initialized for source: %s", source_id_.c_str());
}

FaultReporter::~FaultReporter() {
  try {
    delivery_->release();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "Could not keep the pending reports of a destroyed reporter: %s", e.what());
  }
}

size_t FaultReporter::pending_reports() const {
  return delivery_->pending_count();
}

FaultReporter::FaultReporter(const rclcpp::Node::SharedPtr & node, const std::string & source_id,
                             const std::string & service_name)
  : FaultReporter(node->get_node_base_interface(), node->get_node_graph_interface(),
                  node->get_node_services_interface(), node->get_node_parameters_interface(),
                  node->get_node_timers_interface(), node->get_logger(), source_id, service_name) {
}

FaultReporter::FaultReporter(rclcpp::Node & node, const std::string & source_id, const std::string & service_name)
  : FaultReporter(node.get_node_base_interface(), node.get_node_graph_interface(), node.get_node_services_interface(),
                  node.get_node_parameters_interface(), node.get_node_timers_interface(), node.get_logger(), source_id,
                  service_name) {
}

FaultReporter::FaultReporter(rclcpp_lifecycle::LifecycleNode & node, const std::string & source_id,
                             const std::string & service_name)
  : FaultReporter(node.get_node_base_interface(), node.get_node_graph_interface(), node.get_node_services_interface(),
                  node.get_node_parameters_interface(), node.get_node_timers_interface(), node.get_logger(), source_id,
                  service_name) {
}

FaultReporter::FaultReporter(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & source_id,
                             const std::string & service_name)
  : FaultReporter(node->get_node_base_interface(), node->get_node_graph_interface(),
                  node->get_node_services_interface(), node->get_node_parameters_interface(),
                  node->get_node_timers_interface(), node->get_logger(), source_id, service_name) {
}

FilterConfig
FaultReporter::load_parameters(const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & node_params,
                               const rclcpp::Logger & logger) {
  const FilterConfig defaults;

  // Declare parameters with defaults if not already declared
  if (!node_params->has_parameter("fault_reporter.local_filtering.enabled")) {
    node_params->declare_parameter("fault_reporter.local_filtering.enabled", rclcpp::ParameterValue(defaults.enabled));
  }
  if (!node_params->has_parameter("fault_reporter.local_filtering.default_threshold")) {
    node_params->declare_parameter("fault_reporter.local_filtering.default_threshold",
                                   rclcpp::ParameterValue(defaults.default_threshold));
  }
  if (!node_params->has_parameter("fault_reporter.local_filtering.default_window_sec")) {
    node_params->declare_parameter("fault_reporter.local_filtering.default_window_sec",
                                   rclcpp::ParameterValue(defaults.default_window_sec));
  }
  if (!node_params->has_parameter("fault_reporter.local_filtering.bypass_severity")) {
    node_params->declare_parameter("fault_reporter.local_filtering.bypass_severity",
                                   rclcpp::ParameterValue(static_cast<int>(defaults.bypass_severity)));
  }

  // Parameters are int64: core::validate_filter_params checks the range before narrowing.
  std::vector<std::string> warnings;
  const FilterConfig config = core::validate_filter_params(
      node_params->get_parameter("fault_reporter.local_filtering.enabled").as_bool(),
      node_params->get_parameter("fault_reporter.local_filtering.default_threshold").as_int(),
      node_params->get_parameter("fault_reporter.local_filtering.default_window_sec").as_double(),
      node_params->get_parameter("fault_reporter.local_filtering.bypass_severity").as_int(), &warnings);
  for (const auto & warning : warnings) {
    RCLCPP_WARN(logger, "%s", warning.c_str());
  }

  RCLCPP_DEBUG(logger, "Filter config: enabled=%d, threshold=%d, window=%.1fs, bypass_severity=%d", config.enabled,
               config.default_threshold, config.default_window_sec, config.bypass_severity);
  return config;
}

core::DeliveryConfig
FaultReporter::load_delivery_config(const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & node_params,
                                    const rclcpp::Logger & logger) {
  const core::DeliveryConfig defaults;
  if (!node_params->has_parameter("fault_reporter.delivery.ack_timeout_sec")) {
    node_params->declare_parameter("fault_reporter.delivery.ack_timeout_sec",
                                   rclcpp::ParameterValue(defaults.ack_timeout_sec));
  }
  if (!node_params->has_parameter("fault_reporter.delivery.max_backoff_sec")) {
    node_params->declare_parameter("fault_reporter.delivery.max_backoff_sec",
                                   rclcpp::ParameterValue(defaults.max_backoff_sec));
  }
  if (!node_params->has_parameter("fault_reporter.delivery.max_attempts")) {
    node_params->declare_parameter("fault_reporter.delivery.max_attempts",
                                   rclcpp::ParameterValue(static_cast<int64_t>(defaults.max_attempts)));
  }
  if (!node_params->has_parameter("fault_reporter.delivery.max_pending")) {
    node_params->declare_parameter("fault_reporter.delivery.max_pending",
                                   rclcpp::ParameterValue(static_cast<int64_t>(defaults.max_pending)));
  }
  if (!node_params->has_parameter("fault_reporter.delivery.reply_queue_depth")) {
    node_params->declare_parameter("fault_reporter.delivery.reply_queue_depth",
                                   rclcpp::ParameterValue(static_cast<int64_t>(defaults.reply_queue_depth)));
  }

  // Parameters are int64: the range is checked before narrowing.
  std::vector<std::string> warnings;
  const auto config = core::validate_delivery_params(
      node_params->get_parameter("fault_reporter.delivery.ack_timeout_sec").as_double(),
      node_params->get_parameter("fault_reporter.delivery.max_backoff_sec").as_double(),
      node_params->get_parameter("fault_reporter.delivery.max_attempts").as_int(),
      node_params->get_parameter("fault_reporter.delivery.max_pending").as_int(),
      node_params->get_parameter("fault_reporter.delivery.reply_queue_depth").as_int(), &warnings);
  for (const auto & warning : warnings) {
    RCLCPP_WARN(logger, "%s", warning.c_str());
  }
  return config;
}

void FaultReporter::report(const std::string & fault_code, uint8_t severity, const std::string & description) {
  // Validate fault_code
  if (fault_code.empty()) {
    RCLCPP_WARN(logger_, "Attempted to report fault with empty fault_code, ignoring");
    return;
  }

  if (!core_.report(fault_code, severity, description)) {
    RCLCPP_DEBUG(logger_, "Fault '%s' filtered (threshold not met)", fault_code.c_str());
  }
}

void FaultReporter::report_passed(const std::string & fault_code) {
  if (fault_code.empty()) {
    RCLCPP_WARN(logger_, "Attempted to report PASSED with empty fault_code, ignoring");
    return;
  }

  if (!core_.report_passed(fault_code)) {
    RCLCPP_DEBUG(logger_, "PASSED for '%s' filtered (threshold not met)", fault_code.c_str());
  }
}

bool FaultReporter::report_passed_unfiltered(const std::string & fault_code) {
  if (fault_code.empty()) {
    RCLCPP_WARN(logger_, "Attempted to report PASSED with empty fault_code, ignoring");
    return false;
  }
  return core_.report_passed_unfiltered(fault_code);
}

bool FaultReporter::is_service_ready() const {
  return client_->service_is_ready();
}

bool FaultReporter::send_report(const FaultReport & report) {
  if (!delivery_->enqueue(report)) {
    return false;
  }
  if (report.kind == ReportKind::kFailed) {
    RCLCPP_DEBUG(logger_, "Reported FAILED: %s (severity=%d)", report.fault_code.c_str(), report.severity);
  } else {
    RCLCPP_DEBUG(logger_, "Reported PASSED: %s", report.fault_code.c_str());
  }
  return true;
}

}  // namespace ros2_medkit_fault_reporter
