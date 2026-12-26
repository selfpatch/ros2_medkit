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

#include "ros2_medkit_opcua/opcua_poller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <open62541/types.h>
#include <rclcpp/logging.hpp>
#include <rcutils/logging.h>

namespace ros2_medkit_gateway {

namespace {
// Set while this thread delivers the data changes of one iterate, so they are
// evaluated in one pass after it and not one by one.
thread_local bool t_collecting_changes = false;
thread_local bool t_changes_collected = false;
inline rclcpp::Logger opcua_poller_logger() {
  static auto logger = rclcpp::get_logger("opcua.poller");
  return logger;
}
}  // namespace

namespace {

// EventType NodeIds for ConditionRefresh bracketing per OPC-UA Part 9 §5.5.7
// (RefreshStartEventType i=2787, RefreshEndEventType i=2788).
constexpr uint32_t kRefreshStartEventTypeId = 2787;
constexpr uint32_t kRefreshEndEventTypeId = 2788;

// ShelvingState.CurrentState.Id NodeId for "Unshelved" state per §5.8.16.
// Anything other than this (TimedShelved=2930, OneShotShelved=2932) means
// the alarm is operator-suppressed.
constexpr uint32_t kShelvedStateUnshelved = 2929;

// EventFilter select-clause indices used by the AlarmCondition trampoline.
// Order MUST match build_alarm_event_select_specs() below; the trampoline
// reads positionally because OPC-UA does not return field names with the
// notification. ``ConditionId`` is delivered to the EventCallback as a
// separate parameter (auto-prepended by add_event_monitored_item per
// Part 9 §5.5.2.13), so it is not in the user_values vector.
constexpr size_t kFieldEventId = 0;
constexpr size_t kFieldSeverity = 1;
constexpr size_t kFieldMessage = 2;
constexpr size_t kFieldEnabledState = 3;
constexpr size_t kFieldActiveState = 4;
constexpr size_t kFieldAckedState = 5;
constexpr size_t kFieldConfirmedState = 6;
constexpr size_t kFieldShelvingState = 7;
constexpr size_t kFieldBranchId = 8;
constexpr size_t kFieldConditionName = 9;  // issue #389 (multi-alarm identity)
// SourceName: BaseEventType human-readable event source, used as the tier-2
// auto_alarms fault_code fallback when ConditionName is empty (zero-config
// native A&C - see NodeMap::derive_auto_fault_code).
constexpr size_t kFieldSourceName = 10;
constexpr size_t kAlarmFieldCount = 9;  // count of fixed alarm-state fields (indices 0-8)
// ConditionName / SourceName are always appended at their fixed indices;
// configured associated values follow from kFieldSourceName + 1 onward.
constexpr size_t kFirstAssociatedValueField = kFieldSourceName + 1;

// Standard NodeIds for the types that *directly* define each field (open62541
// servers reject SAOs whose BrowsePath is inherited rather than direct).
constexpr uint32_t kBaseEventType = 2041;
constexpr uint32_t kConditionType = 2782;
constexpr uint32_t kAcknowledgeableConditionType = 2881;
constexpr uint32_t kAlarmConditionType = 2915;

std::vector<OpcuaClient::EventFieldSpec> build_alarm_event_select_specs(const AlarmEventConfig & cfg) {
  // Each clause carries the type that *directly* defines its first browse
  // segment - inheritance traversal is not honored by the open62541 server
  // validator (verified against 1.4.6 with FULL ns0).
  std::vector<OpcuaClient::EventFieldSpec> specs = {
      {opcua::NodeId(0, kBaseEventType), {{0, "EventId"}}, UA_ATTRIBUTEID_VALUE},
      {opcua::NodeId(0, kBaseEventType), {{0, "Severity"}}, UA_ATTRIBUTEID_VALUE},
      {opcua::NodeId(0, kBaseEventType), {{0, "Message"}}, UA_ATTRIBUTEID_VALUE},
      {opcua::NodeId(0, kConditionType), {{0, "EnabledState"}, {0, "Id"}}, UA_ATTRIBUTEID_VALUE},
      {opcua::NodeId(0, kAlarmConditionType), {{0, "ActiveState"}, {0, "Id"}}, UA_ATTRIBUTEID_VALUE},
      {opcua::NodeId(0, kAcknowledgeableConditionType), {{0, "AckedState"}, {0, "Id"}}, UA_ATTRIBUTEID_VALUE},
      {opcua::NodeId(0, kAcknowledgeableConditionType), {{0, "ConfirmedState"}, {0, "Id"}}, UA_ATTRIBUTEID_VALUE},
      {opcua::NodeId(0, kAlarmConditionType),
       {{0, "ShelvingState"}, {0, "CurrentState"}, {0, "Id"}},
       UA_ATTRIBUTEID_VALUE},
      {opcua::NodeId(0, kConditionType), {{0, "BranchId"}}, UA_ATTRIBUTEID_VALUE},
      // Issue #389: ConditionName, used to route distinct conditions from one
      // source to distinct faults.
      {opcua::NodeId(0, kConditionType), {{0, "ConditionName"}}, UA_ATTRIBUTEID_VALUE},
      // auto_alarms tier-2 fault_code fallback (see kFieldSourceName above).
      {opcua::NodeId(0, kBaseEventType), {{0, "SourceName"}}, UA_ATTRIBUTEID_VALUE},
  };
  // Issue #389: configured associated values (e.g. Siemens SD_1..SD_n) as
  // BaseEventType properties.
  for (const auto & av : cfg.associated_values) {
    specs.push_back({opcua::NodeId(0, kBaseEventType), {{av.namespace_index, av.name}}, UA_ATTRIBUTEID_VALUE});
  }
  return specs;
}

// Render an arbitrary scalar event field value to a short string for inclusion
// in a fault description (associated values can be of any builtin type).
std::string variant_to_display(const opcua::Variant & v) {
  if (v.isEmpty()) {
    return "";
  }
  if (v.isScalar() && v.isType<opcua::LocalizedText>()) {
    return std::string(v.getScalarCopy<opcua::LocalizedText>().getText());
  }
  if (v.isScalar() && v.isType<opcua::String>()) {
    return std::string(v.getScalarCopy<opcua::String>());
  }
  if (v.isScalar() && v.isType<bool>()) {
    return v.getScalarCopy<bool>() ? "true" : "false";
  }
  if (v.isScalar() && v.isType<int16_t>()) {
    return std::to_string(v.getScalarCopy<int16_t>());
  }
  if (v.isScalar() && v.isType<uint16_t>()) {
    return std::to_string(v.getScalarCopy<uint16_t>());
  }
  if (v.isScalar() && v.isType<int32_t>()) {
    return std::to_string(v.getScalarCopy<int32_t>());
  }
  if (v.isScalar() && v.isType<uint32_t>()) {
    return std::to_string(v.getScalarCopy<uint32_t>());
  }
  if (v.isScalar() && v.isType<int64_t>()) {
    return std::to_string(v.getScalarCopy<int64_t>());
  }
  if (v.isScalar() && v.isType<float>()) {
    return std::to_string(v.getScalarCopy<float>());
  }
  if (v.isScalar() && v.isType<double>()) {
    return std::to_string(v.getScalarCopy<double>());
  }
  return "";
}

std::string variant_to_string_scalar(const opcua::Variant & v) {
  if (v.isScalar() && v.isType<opcua::String>()) {
    return std::string(v.getScalarCopy<opcua::String>());
  }
  if (v.isScalar() && v.isType<opcua::LocalizedText>()) {
    return std::string(v.getScalarCopy<opcua::LocalizedText>().getText());
  }
  return "";
}

// Extract a scalar of type T from a Variant, returning the default if absent.
template <class T>
T variant_or(const opcua::Variant & v, T fallback) {
  if (v.isScalar() && v.isType<T>()) {
    return v.getScalarCopy<T>();
  }
  return fallback;
}

// Decode a LocalizedText event field to plain UTF-8 (Message uses LT).
std::string variant_to_localized_text(const opcua::Variant & v) {
  if (v.isScalar() && v.isType<opcua::LocalizedText>()) {
    auto lt = v.getScalarCopy<opcua::LocalizedText>();
    return std::string(lt.getText());
  }
  if (v.isScalar() && v.isType<opcua::String>()) {
    return std::string(v.getScalarCopy<opcua::String>());
  }
  return "";
}

}  // namespace

OpcuaPoller::OpcuaPoller(OpcuaClient & client, const NodeMap & node_map) : client_(client), node_map_(node_map) {
}

OpcuaPoller::~OpcuaPoller() {
  stop();
}

void OpcuaPoller::refresh_alarm_routing() {
  auto routing = std::make_shared<AlarmRouting>();
  routing->event_alarms = node_map_.event_alarms();
  routing->auto_alarms = node_map_.auto_alarms();
  for (const auto & entry : node_map_.entries()) {
    routing->entity_by_node_id.emplace(entry.node_id_str, entry.entity_id);
  }
  std::lock_guard<std::mutex> lock(alarm_routing_mutex_);
  alarm_routing_ = std::move(routing);
}

std::shared_ptr<const OpcuaPoller::AlarmRouting> OpcuaPoller::alarm_routing() const {
  std::lock_guard<std::mutex> lock(alarm_routing_mutex_);
  return alarm_routing_;
}

void OpcuaPoller::repin_auto_alarms_entity(const std::string & old_entity_id, const std::string & new_entity_id) {
  if (old_entity_id.empty() || new_entity_id.empty() || old_entity_id == new_entity_id) {
    return;
  }
  std::unique_lock lock(conditions_mutex_);
  for (auto & [condition_id, runtime] : conditions_) {
    (void)condition_id;
    if (runtime.entity_id == old_entity_id) {
      runtime.entity_id = new_entity_id;
    }
  }
}

void OpcuaPoller::start(const PollerConfig & config) {
  if (running_.load()) {
    return;
  }

  config_ = config;
  {
    // Under a subscription raise_after_samples waits as long as that many polls.
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    detection_.set_poll_interval(config_.poll_interval);
  }
  running_ = true;

  // Same position as the reconnect arm's: whatever the owner must settle before
  // the link-state edge and before the server replays a condition happens here.
  // Only meaningful with a session already up - start() on a disconnected
  // client subscribes nothing, and the reconnect arm fires the hook when one
  // appears. A hook that rejects the session leaves the poll loop to its
  // reconnect arm.
  const bool session_accepted = !client_.is_connected() || !config_.on_connected || config_.on_connected();

  if (session_accepted) {
    // Try subscription mode first
    if (config_.prefer_subscriptions) {
      read_and_subscribe();
    }

    // Issue #386: subscribe to native AlarmConditionType events. Independent
    // of data-change subscriptions; runs whenever event_alarms and/or
    // auto_alarms are configured.
    if (has_alarm_sources()) {
      setup_event_subscriptions();
    }

    sync_connectivity_check();
  }

  // Start poll/reconnect thread regardless (handles reconnection and poll fallback)
  poll_thread_ = std::thread(&OpcuaPoller::poll_loop, this);
  if (has_alarm_sources()) {
    event_pump_thread_ = std::thread(&OpcuaPoller::event_pump_loop, this);
  }
}

void OpcuaPoller::event_pump_loop() {
  // See event_pump_thread_ in the header for why this exists. The iterate is
  // deliberately short (20 ms) so each critical section on the client is tiny;
  // the 100 ms cadence keeps worst-case publish servicing two orders of
  // magnitude below the client requestTimeout.
  while (running_.load()) {
    if (client_.is_connected() && event_subscription_id_ != 0) {
      iterate(20);
    }
    std::unique_lock<std::mutex> lock(stop_mutex_);
    stop_cv_.wait_for(lock, std::chrono::milliseconds(100), [this] {
      return !running_.load();
    });
  }
}

void OpcuaPoller::stop() {
  running_ = false;
  stop_cv_.notify_all();
  if (poll_thread_.joinable()) {
    poll_thread_.join();
  }
  if (event_pump_thread_.joinable()) {
    event_pump_thread_.join();
  }
  client_.remove_subscriptions();
}

PollSnapshot OpcuaPoller::snapshot() const {
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  return snapshot_;
}

std::vector<const NodeMapEntry *> OpcuaPoller::readable_entries() const {
  const uint64_t session = client_.connection_generation();
  std::vector<const NodeMapEntry *> out;
  out.reserve(node_map_.entries().size());
  for (const auto & entry : node_map_.entries()) {
    if (entry.resolved_on(session)) {
      out.push_back(&entry);
    }
  }
  return out;
}

void OpcuaPoller::forget_values(const std::vector<std::string> & node_ids) {
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  for (const auto & node_id : node_ids) {
    snapshot_.values.erase(node_id);
  }
}

std::optional<OpcuaValue> OpcuaPoller::get_value(const std::string & node_id_str) const {
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  auto it = snapshot_.values.find(node_id_str);
  if (it != snapshot_.values.end()) {
    return it->second;
  }
  return std::nullopt;
}

void OpcuaPoller::set_alarm_callback(AlarmChangeCallback callback) {
  std::lock_guard<std::mutex> lock(alarm_mutex_);
  alarm_callback_ = std::move(callback);
}

void OpcuaPoller::set_event_alarm_callback(EventAlarmCallback callback) {
  if (running_.load()) {
    throw std::logic_error("set_event_alarm_callback must be called before start()");
  }
  std::lock_guard<std::mutex> lock(event_alarm_callback_mutex_);
  event_alarm_callback_ = std::move(callback);
}

std::optional<ConditionRuntime> OpcuaPoller::lookup_condition(const std::string & entity_id,
                                                              const std::string & fault_code) const {
  std::shared_lock lock(conditions_mutex_);
  for (const auto & [cid_str, runtime] : conditions_) {
    if (runtime.entity_id == entity_id && runtime.fault_code == fault_code) {
      return runtime;
    }
  }
  return std::nullopt;
}

void OpcuaPoller::set_poll_callback(PollCallback callback) {
  if (running_.load()) {
    throw std::logic_error("set_poll_callback must be called before start()");
  }
  poll_callback_ = std::move(callback);
}

void OpcuaPoller::read_and_subscribe() {
  // A subscription publishes its first values up to one subscription_interval_ms
  // after it is created. The read fills the cache before the subscription exists,
  // so no publish can carry a newer value than the read.
  if (client_.is_connected()) {
    // Set first, so detection takes the read as a data change.
    // setup_subscriptions() clears it when subscribing fails.
    using_subscriptions_ = true;
    do_poll();
  }
  setup_subscriptions();
}

void OpcuaPoller::setup_subscriptions() {
  auto sub_id = client_.create_subscription(config_.subscription_interval_ms,
                                            [this](const std::string & nid, const OpcuaValue & val) {
                                              on_data_change(nid, val);
                                            });

  if (sub_id == 0) {
    using_subscriptions_ = false;
    return;
  }

  bool all_ok = true;
  for (const auto * entry : readable_entries()) {
    if (!client_.add_monitored_item(sub_id, entry->node_id)) {
      all_ok = false;
      break;
    }
  }

  if (all_ok) {
    using_subscriptions_ = true;
  } else {
    client_.remove_subscriptions();
    using_subscriptions_ = false;
  }
}

void OpcuaPoller::sync_connectivity_check() {
  const bool pumped = using_subscriptions_.load() || event_subscription_id_ != 0;
  client_.set_connectivity_check_interval(pumped ? config_.connectivity_check_interval : std::chrono::milliseconds{0});
}

bool OpcuaPoller::node_ids_equivalent(const std::string & a, const std::string & b) {
  if (a == b) {
    return true;
  }
  const opcua::NodeId na = NodeMap::parse_node_id(a);
  const opcua::NodeId nb = NodeMap::parse_node_id(b);
  // An unparseable spelling has no canonical form; only the raw match above
  // can equate it, so two distinct raw strings stay distinct.
  if (na.isNull() || nb.isNull()) {
    return false;
  }
  return na.toString() == nb.toString();
}

std::vector<AlarmEventConfig>
OpcuaPoller::effective_alarm_sources(const std::vector<AlarmEventConfig> & explicit_sources,
                                     const AutoAlarmsConfig & auto_cfg) {
  std::vector<AlarmEventConfig> sources = explicit_sources;
  if (!auto_cfg.enabled) {
    return sources;
  }
  // Compare CANONICAL node ids: an explicit event_alarms source spelled
  // ``ns=0;i=2253`` targets the same physical node as the auto default
  // ``i=2253``, so a raw string compare would miss the overlap and add a
  // second monitored item on one node - every event would then fire twice
  // (one mapped fault + one auto fault).
  const bool already_covered = std::any_of(sources.begin(), sources.end(), [&](const AlarmEventConfig & c) {
    return node_ids_equivalent(c.source_node_id_str, auto_cfg.source_node_id_str);
  });
  if (already_covered) {
    // An explicit event_alarms entry already targets this source; on_event()
    // falls through to auto-derivation for whatever that entry's own
    // mappings/fault_code do not match, so a second monitored item on the
    // same source would be redundant (and would double-fire).
    return sources;
  }
  AlarmEventConfig synth;
  synth.source_node_id_str = auto_cfg.source_node_id_str;
  synth.source_node_id = auto_cfg.source_node_id;
  synth.entity_id = auto_cfg.entity_id;
  // fault_code/mappings intentionally left empty: NodeMap::resolve_alarm()
  // then always reports this source unmatched, which routes every event on
  // it through on_event()'s auto-derivation branch.
  sources.push_back(std::move(synth));
  return sources;
}

bool OpcuaPoller::is_condition_event(const opcua::NodeId & condition_id) {
  return !condition_id.isNull();
}

void OpcuaPoller::setup_event_subscriptions() {
  // Issue #386: one dedicated subscription for AlarmCondition events; uses
  // a default no-op data callback because we wire MIs of EVENTNOTIFIER
  // attribute, not data-change MIs. The EventCallback bound below is what
  // actually receives notifications. Caller (start() and the poll_loop
  // reconnect arm) is responsible for zeroing event_subscription_id_ before
  // calling - both currently do.
  event_subscription_id_ = client_.create_subscription(config_.subscription_interval_ms,
                                                       [](const std::string &, const OpcuaValue &) { /* no-op */ });
  if (event_subscription_id_ == 0) {
    return;
  }

  event_monitored_item_ids_.clear();

  // Subscribe time is when the event path's copy of the alarm configuration is
  // taken, so the monitored items and the routing ``on_event`` will use come
  // from one state of the node map. Anything the owner renames must therefore
  // be renamed before here - which is what PollerConfig::on_connected is for.
  refresh_alarm_routing();
  const auto routing = alarm_routing();

  for (const auto & cfg : effective_alarm_sources(routing->event_alarms, routing->auto_alarms)) {
    // Per-source select specs so each source can carry its own associated
    // values (issue #389) in addition to the fixed alarm-state fields.
    const auto select_specs = build_alarm_event_select_specs(cfg);
    // Capture cfg BY VALUE: even though range-for ``const auto & cfg`` binds
    // to a vector element that outlives the loop, an `&cfg`-by-reference
    // capture would chain through a local reference variable whose name
    // goes out of scope after each iteration. Defensible per current C++
    // semantics (the captured reference resolves to the underlying vector
    // element), but value capture is unambiguous and matches Copilot's
    // review feedback. AlarmEventConfig is a small struct of strings, so
    // copying is cheap.
    auto callback = [this, cfg](const std::vector<opcua::Variant> & values, const opcua::NodeId & source_node,
                                const opcua::NodeId & event_type, const opcua::NodeId & condition_id) {
      on_event(cfg, values, source_node, event_type, condition_id);
    };
    uint32_t mi_id =
        client_.add_event_monitored_item(event_subscription_id_, cfg.source_node_id, select_specs, std::move(callback));
    if (mi_id != 0) {
      event_monitored_item_ids_.push_back(mi_id);
    }
  }

  // Replay conditions that were already active before this (re)subscribe so a
  // reconnect / restart does not drop the live fault set. Strategy-driven:
  // ConditionRefresh (Part 9 §5.5.7) and/or a read-based fallback (issue
  // #389) for servers that reject the method.
  if (!event_monitored_item_ids_.empty()) {
    replay_active_conditions();
  }
}

ConditionReplayStrategy OpcuaPoller::parse_replay_strategy(const std::string & name) {
  std::string n = name;
  std::transform(n.begin(), n.end(), n.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  if (n == "method") {
    return ConditionReplayStrategy::Method;
  }
  if (n == "read" || n == "read_fallback" || n == "readfallback") {
    return ConditionReplayStrategy::Read;
  }
  if (n == "off" || n == "none" || n == "disabled") {
    return ConditionReplayStrategy::Off;
  }
  return ConditionReplayStrategy::Auto;
}

void OpcuaPoller::warn_operator(const std::string & msg) {
  if (config_.log_warn) {
    config_.log_warn(msg);
  } else {
    RCLCPP_WARN(opcua_poller_logger(), "%s", msg.c_str());
  }
}

void OpcuaPoller::replay_active_conditions() {
  switch (config_.condition_replay_strategy) {
    case ConditionReplayStrategy::Off:
      return;
    case ConditionReplayStrategy::Method:
      if (!try_condition_refresh() && !condition_refresh_warned_) {
        warn_operator(
            "OPC-UA ConditionRefresh rejected and replay strategy is 'method'; active conditions "
            "will NOT be replayed on reconnect with this server. Live transitions still flow. See issue #389.");
        condition_refresh_warned_ = true;
      } else if (condition_refresh_warned_) {
        condition_refresh_warned_ = false;
      }
      return;
    case ConditionReplayStrategy::Read:
      read_fallback_replay();
      return;
    case ConditionReplayStrategy::Auto:
      if (try_condition_refresh()) {
        condition_refresh_warned_ = false;
        return;
      }
      if (!condition_refresh_warned_) {
        warn_operator(
            "OPC-UA ConditionRefresh rejected; using read-based active-condition replay fallback (issue #389).");
        condition_refresh_warned_ = true;
      }
      read_fallback_replay();
      return;
  }
}

bool OpcuaPoller::try_condition_refresh() {
  // Per Part 9 §5.5.7 ConditionRefresh is a Method of the ConditionType, so the
  // Call's ObjectId MUST be the well-known ConditionType node (i=2782), NOT the
  // Server object (i=2253). Calling it on the Server object is the root cause of
  // BadNodeIdUnknown / BadMethodInvalid rejections on conformant servers
  // (including Siemens S7-1500, which documents ConditionRefresh as supported -
  // only ConditionRefresh2 is unsupported). The method itself is i=3875
  // (ConditionType.ConditionRefresh) and takes the SubscriptionId argument.
  static constexpr uint32_t kConditionTypeId = 2782;
  static constexpr uint32_t kConditionRefreshMethodId = 3875;
  std::vector<opcua::Variant> args;
  args.push_back(opcua::Variant::fromScalar(static_cast<uint32_t>(event_subscription_id_)));
  auto result =
      client_.call_method(opcua::NodeId(0, kConditionTypeId), opcua::NodeId(0, kConditionRefreshMethodId), args);
  return result.has_value();
}

OpcuaPoller::ReadReplayDisposition
OpcuaPoller::classify_read_snapshot(const OpcuaClient::ConditionStateSnapshot & snap) {
  // Transient read/browse failure: present but unreliable. Keep it (so reconcile
  // does not clear) but do not feed an untrustworthy state into the machine.
  if (snap.state_read_failed) {
    return ReadReplayDisposition::KeepOnly;
  }
  // EnabledState=false: a Disabled condition is never active and is never
  // replayed by ConditionRefresh (Part 9 §5.7.2). Exclude it entirely so a
  // stale tracked fault can reconcile away.
  if (!snap.enabled_state) {
    return ReadReplayDisposition::Skip;
  }
  // A reliably-read ActiveState=true condition is always interesting and must
  // never be Skipped on the Retain check below (issue #478). Retain is an
  // optional node that can read false by default when it is unreadable this
  // scan; Skipping a live, reliably-active condition on that basis would drop
  // it from ``seen`` and let reconcile clear a still-active fault on a modeled
  // source. ConditionRefresh always replays an active condition, so mirror it.
  if (snap.active_state) {
    return ReadReplayDisposition::Feed;
  }
  // Retain mirrors ConditionRefresh's interesting-state filter (Part 9
  // §5.5.2): only Retain==true conditions are replayed. An inactive condition
  // that has gone quiet (Retain==false) is no longer of interest.
  if (!snap.retain) {
    return ReadReplayDisposition::Skip;
  }
  return ReadReplayDisposition::Feed;
}

void OpcuaPoller::read_fallback_replay() {
  // Browse each configured alarm source, read its conditions' current state,
  // and drive the same state machine as live events. Conditions that are no
  // longer active/interesting are reconciled (cleared) afterwards - but only
  // for sources whose scan succeeded AND that positively expose Condition
  // instance nodes, so neither a transient disconnect nor an EventNotifier-only
  // server (S7-1500) can falsely clear live alarms (issue #478).
  //
  // This fallback assumes each AlarmCondition instance is browseable from its
  // alarm source (hierarchical child or via HasCondition). Validated against
  // the open62541 reference server; NOT yet validated against a real Siemens
  // S7-1500, whose condition-instance address-space layout must be confirmed
  // before this path can be relied on there (use ConditionRefresh on Siemens).
  std::set<std::string> seen;
  std::set<std::string> failed_sources;
  // The same copy the live event path reads, so a replayed condition and a live
  // one are routed identically. Taken by setup_event_subscriptions() just above
  // this call, on this thread.
  const auto routing = alarm_routing();
  if (!routing) {
    return;
  }
  const AutoAlarmsConfig & auto_cfg = routing->auto_alarms;
  for (const auto & cfg : effective_alarm_sources(routing->event_alarms, routing->auto_alarms)) {
    bool scan_ok = false;
    auto conditions = client_.read_source_conditions(cfg.source_node_id, &scan_ok);
    if (!scan_ok) {
      // Browse failed (disconnect / Bad status). Record the source so reconcile
      // does not clear its still-tracked conditions on an empty/partial scan.
      failed_sources.insert(cfg.source_node_id_str);
      continue;
    }
    const bool has_reliable_condition =
        std::any_of(conditions.begin(), conditions.end(), [](const OpcuaClient::ConditionStateSnapshot & s) {
          return !s.state_read_failed;
        });
    if (has_reliable_condition) {
      // The source positively exposes at least one RELIABLY-read Condition
      // instance node -> read-fallback is viable here and reconcile may clear
      // stale faults for it.
      read_modeled_sources_.insert(cfg.source_node_id_str);
      read_unsupported_warned_sources_.erase(cfg.source_node_id_str);
    } else if (read_modeled_sources_.find(cfg.source_node_id_str) == read_modeled_sources_.end()) {
      // Either zero Condition instance nodes, or every node this scan was a
      // transient (unreliable) read - and this source has never yielded a
      // reliably-read condition. Treat an all-transient scan exactly like an
      // empty/unsupported scan: an EventNotifier-only server (e.g. S7-1500)
      // yields zero condition nodes, and a lone transient browse error on a
      // non-condition child must NOT flip the source into 'modeled' (which
      // would let reconcile wipe the live event-fault set, whose ConditionIds
      // are never in ``seen``). Do NOT clear its tracked faults; warn once.
      if (read_unsupported_warned_sources_.insert(cfg.source_node_id_str).second) {
        warn_operator(
            "OPC-UA read-based active-condition replay found no Condition instance nodes under source '" +
            cfg.source_node_id_str +
            "'. This server appears to expose alarms via EventNotifier only (e.g. Siemens S7-1500), so the "
            "read fallback cannot recover the active set; tracked faults are preserved (not cleared) and live "
            "transitions still flow. Prefer ConditionRefresh ('method' or 'auto'). See issue #478.");
      }
    }
    for (const auto & snap : conditions) {
      const std::string cid = snap.condition_id.toString();
      const ReadReplayDisposition disp = classify_read_snapshot(snap);
      if (disp == ReadReplayDisposition::Skip) {
        // Not interesting (Disabled or Retain=false): leave out of ``seen`` so
        // any stale tracked fault reconciles away.
        continue;
      }
      // Mark every interesting/observed condition as seen, even if it matches
      // no mapping below. Otherwise reconcile_after_read would treat a live (but
      // unmapped) condition as "cleared while offline" and wrongly clear it.
      seen.insert(cid);
      if (disp == ReadReplayDisposition::KeepOnly) {
        // Present but unreliable (transient read failure): kept, not fed.
        continue;
      }

      AlarmEventInput input;
      input.enabled_state = snap.enabled_state;
      input.active_state = snap.active_state;
      input.acked_state = snap.acked_state;
      input.confirmed_state = snap.confirmed_state;
      // Read-based replay never observes a historical branch (we read the
      // current branch state directly) and shelving is folded into the live
      // event path; treat read snapshots as live, non-shelved state.
      input.shelved = false;
      input.branch_id_present = false;

      // Resolve identity to a specific fault. EventType is not available from
      // a state read, so event_type-only mappings will not match here; routing
      // by condition_name / source_node / message still works.
      ResolvedAlarm resolved =
          NodeMap::resolve_alarm(cfg, snap.condition_name, cfg.source_node_id_str, /*event_type=*/"", snap.message);
      AlarmEventConfig eff = cfg;
      bool require_confirm = config_.require_confirm_for_clear;
      if (resolved.matched) {
        eff.fault_code = resolved.fault_code;
        eff.severity_override = resolved.severity_override;
        eff.message_override = resolved.message_override;
      } else {
        // auto_alarms fallback (zero-config native A&C): only applies when
        // this source is the one auto_alarms covers (see
        // effective_alarm_sources()). A read-scan snapshot has no
        // SourceName/SourceNode-per-condition of its own (it is implicitly
        // the source we just browsed), so the derivation uses cfg's source id.
        if (!auto_cfg.enabled || !node_ids_equivalent(cfg.source_node_id_str, auto_cfg.source_node_id_str)) {
          continue;
        }
        if (!NodeMap::auto_alarm_passes_filters(snap.condition_name, /*source_name=*/"", snap.message,
                                                auto_cfg.include_patterns, auto_cfg.exclude_patterns)) {
          continue;
        }
        eff.fault_code = NodeMap::derive_auto_fault_code(snap.condition_name, /*source_name=*/"",
                                                         cfg.source_node_id_str, /*event_type_str=*/"", snap.message);
        const auto known_entry = routing->entity_by_node_id.find(cfg.source_node_id_str);
        eff.entity_id = known_entry != routing->entity_by_node_id.end() ? known_entry->second : auto_cfg.entity_id;
        eff.severity_override = NodeMap::map_auto_severity(snap.severity, auto_cfg.severity_bands);
        eff.message_override.clear();
        if (auto_cfg.auto_clear) {
          // AlarmStateMachine's clear rule is `acked && (confirmed ||
          // !require_confirm_for_clear)` - require_confirm_for_clear=false
          // alone only drops the CONFIRMED half; ACKED is still required, and
          // a zero-config alarm has no operator (or SOVD acknowledge_fault
          // operation - that is only auto-registered for entities with an
          // event_alarms entry) to ever set it. Without also forcing acked
          // here, auto_clear alarms would latch in HEALED forever, defeating
          // the "just works" zero-config promise. Force both gates open.
          input.acked_state = true;
          require_confirm = false;
        } else {
          require_confirm = config_.require_confirm_for_clear;
        }
      }

      apply_condition_state(eff, snap.condition_id, input, snap.severity, snap.message, /*event_id=*/nullptr,
                            require_confirm);
    }
  }
  reconcile_after_read(seen, failed_sources, read_modeled_sources_);
}

bool OpcuaPoller::should_clear_condition(SovdAlarmStatus last_status, const std::string & condition_id,
                                         const std::string & source_id, const std::set<std::string> & seen,
                                         const std::set<std::string> & failed_sources,
                                         const std::set<std::string> & modeled_sources) {
  const bool was_active = (last_status == SovdAlarmStatus::Confirmed || last_status == SovdAlarmStatus::Healed);
  if (!was_active) {
    return false;
  }
  // Never clear a condition whose source scan failed this cycle: its absence
  // from ``seen`` means "not scanned", not "no longer active".
  if (failed_sources.find(source_id) != failed_sources.end()) {
    return false;
  }
  // Safety gate (issue #478): only clear when the source is positively known to
  // model Condition instances as address-space nodes. An EventNotifier-only
  // server (S7-1500) yields zero condition nodes, so an empty read scan must
  // never wipe its tracked faults - this is the single most important guard.
  if (modeled_sources.find(source_id) == modeled_sources.end()) {
    return false;
  }
  return seen.find(condition_id) == seen.end();
}

bool OpcuaPoller::should_clear_after_refresh(SovdAlarmStatus last_status, const std::string & condition_id,
                                             const std::set<std::string> & seen) {
  const bool was_active = (last_status == SovdAlarmStatus::Confirmed || last_status == SovdAlarmStatus::Healed);
  if (!was_active) {
    return false;
  }
  return seen.find(condition_id) == seen.end();
}

// True when ANOTHER tracked condition instance carries the same fault_code and
// is currently Confirmed. A server may mint a fresh ConditionId (GUID) for
// every activation of the same alarm, so a stale instance's heal or
// reconcile-clear races the new instance's raise. Both instances report under
// the entity that owns the code (the node map keeps every code on one entity),
// so they address one fault record, and letting the stale clear through would
// clear the record the live instance just raised (seen on a real controller:
// CONFIRMED then HEALED 170 us apart, the alarm ending invisible). Caller must
// hold conditions_mutex_.
bool OpcuaPoller::same_code_active_elsewhere_locked(const std::string & fault_code,
                                                    const std::string & condition_id_str) const {
  for (const auto & [cid, runtime] : conditions_) {
    if (cid != condition_id_str && runtime.fault_code == fault_code &&
        runtime.last_status == SovdAlarmStatus::Confirmed) {
      return true;
    }
  }
  return false;
}

void OpcuaPoller::reconcile_after_read(const std::set<std::string> & seen, const std::set<std::string> & failed_sources,
                                       const std::set<std::string> & modeled_sources) {
  std::vector<AlarmEventDelivery> clears;
  {
    std::unique_lock lock(conditions_mutex_);
    for (auto & [cid, runtime] : conditions_) {
      if (should_clear_condition(runtime.last_status, cid, runtime.source_id, seen, failed_sources, modeled_sources)) {
        if (same_code_active_elsewhere_locked(runtime.fault_code, cid)) {
          runtime.last_status = SovdAlarmStatus::Cleared;  // retire the stale instance quietly
          continue;
        }
        // Tracked as active but absent from a successful read scan -> the alarm
        // cleared while we were offline. Clear the SOVD fault.
        runtime.last_status = SovdAlarmStatus::Cleared;
        AlarmEventDelivery d;
        d.fault_code = runtime.fault_code;
        d.entity_id = runtime.entity_id;
        d.next_status = SovdAlarmStatus::Cleared;
        d.action = AlarmAction::ClearFault;
        d.condition_id = cid;
        clears.push_back(std::move(d));
      }
    }
  }
  dispatch_condition_clears(clears);
}

void OpcuaPoller::reconcile_after_refresh(const std::string & source_id, const std::set<std::string> & seen) {
  std::vector<AlarmEventDelivery> clears;
  {
    std::unique_lock lock(conditions_mutex_);
    for (auto & [cid, runtime] : conditions_) {
      if (runtime.source_id != source_id || !should_clear_after_refresh(runtime.last_status, cid, seen)) {
        continue;
      }
      if (same_code_active_elsewhere_locked(runtime.fault_code, cid)) {
        runtime.last_status = SovdAlarmStatus::Cleared;  // retire the stale instance quietly
        continue;
      }
      // Tracked as active but the completed ConditionRefresh burst did not
      // replay it -> the alarm cleared while we were offline. Clear the fault.
      runtime.last_status = SovdAlarmStatus::Cleared;
      AlarmEventDelivery d;
      d.fault_code = runtime.fault_code;
      d.entity_id = runtime.entity_id;
      d.next_status = SovdAlarmStatus::Cleared;
      d.action = AlarmAction::ClearFault;
      d.condition_id = cid;
      clears.push_back(std::move(d));
    }
  }
  dispatch_condition_clears(clears);
}

void OpcuaPoller::dispatch_condition_clears(const std::vector<AlarmEventDelivery> & clears) {
  if (clears.empty()) {
    return;
  }
  EventAlarmCallback cb_copy;
  {
    std::lock_guard cb_lock(event_alarm_callback_mutex_);
    cb_copy = event_alarm_callback_;
  }
  if (cb_copy) {
    for (const auto & d : clears) {
      cb_copy(d);
    }
  }
}

void OpcuaPoller::on_event(const AlarmEventConfig & cfg, const std::vector<opcua::Variant> & values,
                           const opcua::NodeId & source_node, const opcua::NodeId & event_type,
                           const opcua::NodeId & condition_id) {
  RCLCPP_DEBUG_STREAM(opcua_poller_logger(), "on_event source_fault=" << cfg.fault_code
                                                                      << " event_type=" << event_type.toString()
                                                                      << " condition=" << condition_id.toString()
                                                                      << " values=" << values.size());
  // Detect ConditionRefresh bracketing per Part 9 §5.5.7. RefreshStart /
  // RefreshEnd carry no condition payload. Between them the server replays its
  // active (Retain=true) condition set; we accumulate every replayed
  // ConditionId in ``refresh_seen_`` so RefreshEnd can reconcile away tracked
  // conditions that were NOT replayed - they cleared while we were offline and
  // would otherwise stay latched Confirmed (issue #480).
  if (event_type.getNamespaceIndex() == 0 && event_type.getIdentifierType() == opcua::NodeIdType::Numeric) {
    auto numeric = event_type.getIdentifierAs<uint32_t>();
    if (numeric == kRefreshStartEventTypeId) {
      refresh_seen_[cfg.source_node_id_str].clear();
      return;
    }
    if (numeric == kRefreshEndEventTypeId) {
      auto burst = refresh_seen_.find(cfg.source_node_id_str);
      if (burst != refresh_seen_.end()) {  // an End without its Start reconciles nothing
        const std::set<std::string> seen = std::move(burst->second);
        refresh_seen_.erase(burst);
        reconcile_after_refresh(cfg.source_node_id_str, seen);
      }
      return;
    }
  }

  // Drop non-condition events for EVERY alarm source, explicit or auto, before
  // the explicit/auto split below. The server-wide EventNotifier (ns=0;i=2253)
  // also emits BaseEventType / AuditEventType housekeeping (e.g. "Session state
  // changed to Created ...") that is not an A&C Condition and carries a null
  // ConditionId (Part 9 §5.5.2.13: only a Condition resolves the ConditionId
  // select clause). Such an event does NOT itself surface a fault: every
  // alarm-state select clause resolves to null, so apply_condition_state feeds
  // ActiveState=false from a fresh Suppressed entry into AlarmStateMachine,
  // which returns ReportHealed - and on_event_alarm treats ReportHealed as a
  // no-op. The harm is the latched null-ConditionId entry that reaching
  // apply_condition_state leaves behind in conditions_ (keyed by the null
  // NodeId string, pinned at the resolved fault_code - e.g. a catch-all
  // event_alarms i=2253 -> PLC_ALARM), latched at Healed:
  //   (a) should_clear_after_refresh counts Healed as active, and the null cid
  //       is never replayed inside a ConditionRefresh burst, so the next
  //       RefreshEnd emits a spurious ClearFault carrying that fault_code -
  //       clearing a genuine alarm that shares the code;
  //   (b) that null entry can win lookup_condition's linear (entity_id,
  //       fault_code) scan, so a later Acknowledge / Confirm is misrouted to a
  //       null ConditionId (call_method on runtime->condition_id).
  // Dropping the event up front stops the entry from ever being created.
  if (!is_condition_event(condition_id)) {
    // On an EXPLICIT source (operator supplied a fault_code and/or mappings) a
    // real alarm can legitimately arrive with a null ConditionId - an edge
    // open62541 server built without UA_ENABLE_SUBSCRIPTIONS_ALARMS_CONDITIONS,
    // or an AlarmConditionType fired via UA_Server_triggerEvent rather than
    // createCondition. Dropping it with only the DEBUG line below would regress
    // that path silently (pre-PR it still raised), so warn the operator once per
    // source. The synthetic auto source carries no fault_code/mappings
    // (effective_alarm_sources leaves them empty), so this predicate excludes
    // it and the auto/synthetic path keeps only the DEBUG line.
    if ((!cfg.fault_code.empty() || !cfg.mappings.empty()) &&
        noncondition_drop_warned_sources_.insert(cfg.source_node_id_str).second) {
      const std::string code_desc =
          cfg.fault_code.empty() ? std::string("its mapped fault codes") : "fault_code '" + cfg.fault_code + "'";
      warn_operator("OPC-UA non-condition event on configured alarm source '" + cfg.source_node_id_str + "' (" +
                    code_desc +
                    ") carries a null ConditionId and was dropped; if this source's alarms carry no ConditionId they "
                    "will not surface as faults.");
    }
    RCLCPP_DEBUG_STREAM(opcua_poller_logger(), "on_event: non-condition event (null ConditionId, type="
                                                   << event_type.toString() << ") - ignoring");
    return;
  }

  // A condition (re)reported inside a refresh burst is still active; remember it
  // so RefreshEnd does not clear it. Recorded before the field-count bail below
  // so even a partial-field replay counts as "seen".
  if (auto burst = refresh_seen_.find(cfg.source_node_id_str); burst != refresh_seen_.end()) {
    burst->second.insert(condition_id.toString());
  }

  if (values.size() < kAlarmFieldCount) {
    // Server returned fewer fields than our filter requested - typical when
    // BadAttributeIdInvalid was returned for one or more select clauses.
    // We need at minimum the state fields to make a decision; bail to
    // avoid garbage transitions.
    return;
  }

  AlarmEventInput input;
  input.enabled_state = variant_or<bool>(values[kFieldEnabledState], true);
  input.active_state = variant_or<bool>(values[kFieldActiveState], false);
  input.active_state_present = values[kFieldActiveState].isScalar() && values[kFieldActiveState].isType<bool>();
  input.acked_state = variant_or<bool>(values[kFieldAckedState], false);
  input.confirmed_state = variant_or<bool>(values[kFieldConfirmedState], false);

  // ShelvingState.CurrentState.Id is itself a NodeId (one of i=2929/2930/
  // 2932). Anything other than Unshelved => alarm is operator-suppressed.
  if (values[kFieldShelvingState].isScalar() && values[kFieldShelvingState].isType<opcua::NodeId>()) {
    auto shelv_state = values[kFieldShelvingState].getScalarCopy<opcua::NodeId>();
    // Treat as shelved only when ShelvingState/CurrentState/Id explicitly
    // points at TimedShelved (i=2930) or OneShotShelved (i=2932). A null /
    // unset / unknown Id is interpreted as Unshelved - some servers do not
    // initialize the Id property when the optional ShelvingState field is
    // attached, and we should not treat that as suppression.
    bool is_known_shelved =
        (shelv_state.getNamespaceIndex() == 0 && shelv_state.getIdentifierType() == opcua::NodeIdType::Numeric) &&
        (shelv_state.getIdentifierAs<uint32_t>() == 2930u || shelv_state.getIdentifierAs<uint32_t>() == 2932u);
    input.shelved = is_known_shelved;
  } else {
    input.shelved = false;
  }

  // BranchId is a NodeId; null branch maps to identifier i=0 in namespace
  // 0. Either an empty NodeId (server omitted) or the canonical null
  // counts as "live state" for the bridge.
  if (values[kFieldBranchId].isScalar() && values[kFieldBranchId].isType<opcua::NodeId>()) {
    auto branch = values[kFieldBranchId].getScalarCopy<opcua::NodeId>();
    bool is_null = branch.getNamespaceIndex() == 0 && branch.getIdentifierType() == opcua::NodeIdType::Numeric &&
                   branch.getIdentifierAs<uint32_t>() == 0u;
    input.branch_id_present = !is_null;
  } else {
    input.branch_id_present = false;
  }

  uint16_t severity = variant_or<uint16_t>(values[kFieldSeverity], 0);
  std::string message = variant_to_localized_text(values[kFieldMessage]);

  // Issue #389: resolve this event's identity (ConditionName / SourceNode /
  // EventType) to a specific fault via the config's mappings. This lets one
  // OPC-UA source emit many distinct conditions that surface as distinct
  // SOVD faults with their own text.
  std::string condition_name;
  if (values.size() > kFieldConditionName) {
    condition_name = variant_to_string_scalar(values[kFieldConditionName]);
  }
  std::string source_name;
  if (values.size() > kFieldSourceName) {
    source_name = variant_to_string_scalar(values[kFieldSourceName]);
  }
  ResolvedAlarm resolved =
      NodeMap::resolve_alarm(cfg, condition_name, source_node.toString(), event_type.toString(), message);

  AlarmEventConfig eff = cfg;
  bool require_confirm = config_.require_confirm_for_clear;
  // The event path reads the poller's own copy, never node_map_: this runs on
  // the event pump thread, and the poll thread rewrites the map's alarm config
  // and entity_defs on a config-less rename. See AlarmRouting.
  const auto routing = alarm_routing();
  if (!routing) {
    return;  // an event delivered before the first subscribe took a copy
  }
  const AutoAlarmsConfig & auto_cfg = routing->auto_alarms;
  if (resolved.matched) {
    // Build the effective config for this specific event (resolved
    // fault_code + overrides) so apply_condition_state tracks the right
    // fault_code / entity. Explicit event_alarms mappings always win over
    // auto_alarms (precedence, see effective_alarm_sources()).
    eff.fault_code = resolved.fault_code;
    eff.severity_override = resolved.severity_override;
    eff.message_override = resolved.message_override;
  } else {
    // Zero-config native A&C (auto_alarms). Only covers events on the
    // source auto_alarms actually subscribed (either this cfg's own source,
    // when explicit event_alarms shares it, or the synthetic source
    // effective_alarm_sources() adds); an unmatched event on any other
    // explicit event_alarms source is ignored exactly as before.
    if (!auto_cfg.enabled || !node_ids_equivalent(cfg.source_node_id_str, auto_cfg.source_node_id_str)) {
      RCLCPP_DEBUG_STREAM(opcua_poller_logger(),
                          "on_event: no fault mapping for condition_name='" << condition_name << "' - ignoring");
      return;
    }
    // Notifier hierarchy: the auto source can be a root notifier (e.g. the
    // Server object i=2253) that ALSO receives events whose real SourceNode has
    // its own explicit event_alarms subscription. That explicit monitored item
    // already delivered - and mapped - this event, so auto-deriving it here
    // would double-fire (explicit fault + auto fault) and defeat the documented
    // "explicit event_alarms take precedence". Drop the event when its real
    // SourceNode matches an explicit event_alarms source OTHER than this
    // monitored item's own (the shared-source fall-through, where cfg IS that
    // explicit source, must still auto-derive its own unmatched events).
    const std::string source_node_str = source_node.toString();
    for (const auto & explicit_cfg : routing->event_alarms) {
      if (node_ids_equivalent(explicit_cfg.source_node_id_str, cfg.source_node_id_str)) {
        continue;  // this monitored item's own source (shared-source case)
      }
      if (node_ids_equivalent(explicit_cfg.source_node_id_str, source_node_str)) {
        RCLCPP_DEBUG_STREAM(opcua_poller_logger(),
                            "on_event: dropping auto event already handled by explicit event_alarms source '"
                                << explicit_cfg.source_node_id_str << "'");
        return;
      }
    }
    // Non-condition system messages (e.g. "CPU not in RUN") are already
    // rejected for every source by the is_condition_event() guard at the top
    // of on_event, so by here condition_id is guaranteed non-null.
    if (!NodeMap::auto_alarm_passes_filters(condition_name, source_name, message, auto_cfg.include_patterns,
                                            auto_cfg.exclude_patterns)) {
      return;
    }
    eff.fault_code =
        NodeMap::derive_auto_fault_code(condition_name, source_name, source_node_str, event_type.toString(), message);
    // Host the fault on a known node-map entity when SourceNode resolves to
    // one; otherwise fall back to auto_alarms.entity_id (default:
    // "<component_id>_alarms" - a separate App, not the PLC root Component;
    // see AutoAlarmsConfig::entity_id).
    const auto known_entry = routing->entity_by_node_id.find(source_node_str);
    eff.entity_id = known_entry != routing->entity_by_node_id.end() ? known_entry->second : auto_cfg.entity_id;
    eff.severity_override = NodeMap::map_auto_severity(severity, auto_cfg.severity_bands);
    eff.message_override.clear();  // description = the raw event Message, verbatim
    if (auto_cfg.auto_clear) {
      // AlarmStateMachine's clear rule is `acked && (confirmed ||
      // !require_confirm_for_clear)` - require_confirm_for_clear=false alone
      // only drops the CONFIRMED half; ACKED is still required, and a
      // zero-config alarm has no operator (or SOVD acknowledge_fault
      // operation - that is only auto-registered for entities with an
      // event_alarms entry) to ever set it. Without also forcing acked here,
      // auto_clear alarms would latch in HEALED forever, defeating the "just
      // works" zero-config promise (found via real-HW E2E: a Siemens
      // Program_Alarm going inactive stayed latched until this fix). Force
      // both gates open.
      input.acked_state = true;
      require_confirm = false;
    } else {
      // Explicit event_alarms keep the poller-wide setting.
      require_confirm = config_.require_confirm_for_clear;
    }
  }

  // Append configured associated values (e.g. SD_1..SD_n) to the description.
  for (size_t i = 0; i < cfg.associated_values.size(); ++i) {
    const size_t idx = kFirstAssociatedValueField + i;
    if (idx >= values.size()) {
      break;
    }
    const std::string rendered = variant_to_display(values[idx]);
    if (rendered.empty()) {
      continue;
    }
    if (!message.empty()) {
      message += "; ";
    }
    message += cfg.associated_values[i].label + "=" + rendered;
  }

  // Capture the live EventId for spec-compliant Acknowledge / Confirm.
  opcua::ByteString event_id;
  bool have_event_id = false;
  if (values[kFieldEventId].isScalar() && values[kFieldEventId].isType<opcua::ByteString>()) {
    event_id = values[kFieldEventId].getScalarCopy<opcua::ByteString>();
    have_event_id = true;
  }

  apply_condition_state(eff, condition_id, input, severity, message, have_event_id ? &event_id : nullptr,
                        require_confirm);
}

void OpcuaPoller::apply_condition_state(const AlarmEventConfig & cfg, const opcua::NodeId & condition_id,
                                        const AlarmEventInput & input, uint16_t severity, const std::string & message,
                                        const opcua::ByteString * event_id, bool require_confirm_for_clear) {
  // A branch notification describes a past state. It must not touch the live
  // one: neither its EventId, which Acknowledge and Confirm send back, nor the
  // fault_code and entity_id pinned at the first observation.
  if (input.branch_id_present) {
    return;
  }

  // Key the runtime map on the ConditionId string form so distinct condition
  // instances within the same event source remain separate (Part 9
  // §5.5.2.13). Shared by the live event path and the read-based replay.
  const std::string condition_id_str = condition_id.toString();

  AlarmEventDelivery delivery;
  bool dispatch = false;
  {
    std::unique_lock lock(conditions_mutex_);
    auto it = conditions_.find(condition_id_str);
    if (it == conditions_.end()) {
      ConditionRuntime fresh;
      fresh.condition_id = condition_id;
      fresh.entity_id = cfg.entity_id;
      fresh.fault_code = cfg.fault_code;
      fresh.source_id = cfg.source_node_id_str;
      fresh.last_status = SovdAlarmStatus::Suppressed;
      it = conditions_.emplace(condition_id_str, std::move(fresh)).first;
    }
    // Pin the fault_code / entity_id derived at the FIRST observation of this
    // ConditionId and reuse them for every subsequent event. The per-event
    // ``cfg`` re-derives the auto fault_code (opcua_poller.cpp on_event, and
    // the read-replay path with different SourceName/EventType inputs), so a
    // raise and the matching clear of one condition could otherwise carry
    // different codes - e.g. a Siemens Program_Alarm whose Message changes
    // between the active and inactive notifications, or a condition replayed
    // on connect and then cleared live. Because fault_manager keys/clears by
    // code alone, that divergence would latch the original fault forever. The
    // reconcile clears already deliver the stored code (runtime.fault_code);
    // this makes the live delivery agree with them.
    const SovdAlarmStatus prev_status = it->second.last_status;

    AlarmEventInput effective_input = input;
    if (!input.active_state_present) {
      // Notification without a readable ActiveState (secondary ack-state
      // notifications on Siemens): keep the instance's previous activity
      // instead of defaulting to inactive - a phantom heal here wipes the
      // fault the primary notification just confirmed. Healed is inactive too:
      // it only waits for the operator to acknowledge or confirm.
      effective_input.active_state = prev_status == SovdAlarmStatus::Confirmed;
    }

    if (event_id != nullptr) {
      it->second.latest_event_id = *event_id;
    }

    auto outcome = AlarmStateMachine::compute(prev_status, effective_input, require_confirm_for_clear);
    RCLCPP_DEBUG_STREAM(opcua_poller_logger(),
                        "state machine: enabled="
                            << input.enabled_state << " active=" << input.active_state << " acked=" << input.acked_state
                            << " confirmed=" << input.confirmed_state << " shelved=" << input.shelved << " prev="
                            << static_cast<int>(prev_status) << " action=" << static_cast<int>(outcome.action));
    it->second.last_status = outcome.next_status;

    if (outcome.action == AlarmAction::NoOp) {
      // Redundant observation (same as last status) - drop while still holding
      // the lock to avoid a needless callback round-trip.
      return;
    }

    if ((outcome.action == AlarmAction::ReportHealed || outcome.action == AlarmAction::ClearFault) &&
        same_code_active_elsewhere_locked(it->second.fault_code, condition_id_str)) {
      // A newer condition instance of the same fault is Confirmed - this
      // instance is a stale GUID from a previous activation cycle. Track its
      // own state but never let it heal/clear the live fault.
      RCLCPP_DEBUG_STREAM(opcua_poller_logger(), "suppressing stale-instance heal/clear for fault_code='"
                                                     << it->second.fault_code << "' (condition " << condition_id_str
                                                     << ")");
      return;
    }

    delivery.fault_code = it->second.fault_code;
    delivery.entity_id = it->second.entity_id;
    delivery.next_status = outcome.next_status;
    delivery.action = outcome.action;
    delivery.severity = severity;
    delivery.severity_override = cfg.severity_override;
    delivery.message = cfg.message_override.empty() ? message : cfg.message_override;
    delivery.condition_id = condition_id_str;
    dispatch = true;
  }  // conditions_mutex_ released before invoking the user callback

  if (!dispatch) {
    return;
  }
  EventAlarmCallback cb_copy;
  {
    std::lock_guard cb_lock(event_alarm_callback_mutex_);
    cb_copy = event_alarm_callback_;
  }
  if (cb_copy) {
    cb_copy(delivery);
  }
}

void OpcuaPoller::on_data_change(const std::string & node_id, const OpcuaValue & value) {
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    snapshot_.values[node_id] = value;
    detection_.record_sample(node_id);
    snapshot_.timestamp = std::chrono::system_clock::now();
    snapshot_.connected = true;
    snapshot_.poll_count++;
  }
  if (t_collecting_changes) {
    t_changes_collected = true;
    return;
  }
  evaluate_alarms(DetectionPipeline::Pass::kValues);
}

void OpcuaPoller::in_one_pass(const std::function<void()> & deliver) {
  t_collecting_changes = true;
  t_changes_collected = false;
  try {
    deliver();
  } catch (...) {
    t_collecting_changes = false;
    throw;
  }
  t_collecting_changes = false;
  if (t_changes_collected) {
    evaluate_alarms(DetectionPipeline::Pass::kValues);
  }
}

void OpcuaPoller::iterate(uint16_t timeout_ms) {
  in_one_pass([this, timeout_ms] {
    client_.run_iterate(timeout_ms);
  });
}

bool OpcuaPoller::comms_lost_should_raise(bool enabled, bool already_raised,
                                          std::chrono::steady_clock::time_point down_since,
                                          std::chrono::steady_clock::time_point now,
                                          std::chrono::milliseconds debounce) {
  if (!enabled || already_raised) {
    return false;
  }
  return (now - down_since) >= debounce;
}

std::optional<std::string>
OpcuaPoller::adopt_rediscovered_endpoint(const std::string & current,
                                         const std::function<std::optional<std::string>()> & rediscover) {
  if (!rediscover) {
    return std::nullopt;
  }
  std::optional<std::string> found = rediscover();
  if (!found || found->empty() || *found == current) {
    return std::nullopt;
  }
  return found;
}

std::chrono::milliseconds OpcuaPoller::next_reconnect_wait(std::chrono::milliseconds current,
                                                           std::chrono::milliseconds max_wait) {
  return std::min(current * 2, max_wait);
}

std::chrono::milliseconds OpcuaPoller::subscription_pump_interval(double subscription_interval_ms,
                                                                  std::chrono::milliseconds poll_interval) {
  // subscription_interval_ms is taken from the config as is, so guard it here:
  // a value that is not a positive number keeps the old once-per-poll cadence,
  // and a tiny one is floored so the poll thread does not spin.
  if (!std::isfinite(subscription_interval_ms) || subscription_interval_ms <= 0.0) {
    return poll_interval;
  }
  const auto floor = std::min(kMinSubscriptionPumpInterval, poll_interval);
  if (subscription_interval_ms >= static_cast<double>(poll_interval.count())) {
    return poll_interval;
  }
  const auto step = std::chrono::milliseconds(static_cast<int64_t>(std::llround(subscription_interval_ms)));
  return std::clamp(step, floor, poll_interval);
}

void OpcuaPoller::emit_comms_lost(bool active) {
  ros2_medkit::fault_detection::FaultSignal signal;
  signal.fault_code = kCommsLostFaultCode;
  signal.severity = config_.comms_lost_severity;
  signal.message = active ? ("OPC-UA connection lost to " + client_.endpoint_url())
                          : ("OPC-UA connection restored to " + client_.endpoint_url());
  signal.active = active;
  std::lock_guard<std::mutex> alarm_lock(alarm_mutex_);
  if (alarm_callback_) {
    alarm_callback_(node_map_.component_id(), signal);
  }
}

void OpcuaPoller::poll_loop() {
  auto reconnect_wait = config_.reconnect_interval;

  while (running_.load()) {
    // Handle reconnection
    if (!client_.is_connected()) {
      {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        snapshot_.connected = false;
        // Nothing is observed while the link is down, so a point waiting on
        // raise_after_* starts over after reconnect instead of raising at once
        // on time it never saw. Raised faults are untouched.
        detection_.link_lost();
      }

      // Issue #496: remember when the connection first went down so the
      // comms-lost fault only fires after a continuous debounce window.
      if (!comms_down_since_) {
        comms_down_since_ = std::chrono::steady_clock::now();
      }

      // Reconnect with the original config (preserves timeout, security, ...).
      // The endpoint is the one exception: when a rediscovery callback is bound
      // and offers a different server, adopt it for this attempt. connect()
      // stores the config it is given, so current_config() carries the adopted
      // endpoint from here on and every later retry targets the new server.
      OpcuaClientConfig reconnect_config = client_.current_config();
      if (auto adopted = adopt_rediscovered_endpoint(reconnect_config.endpoint_url, config_.rediscover_endpoint)) {
        reconnect_config.endpoint_url = *adopted;
        // A freshly discovered server deserves a prompt attempt: without this
        // reset the backoff (up to 60 s) would keep the newly found PLC waiting
        // for as long as the old dead endpoint had earned.
        reconnect_wait = config_.reconnect_interval;
      }

      if (client_.connect(reconnect_config) && (!config_.on_connected || config_.on_connected())) {
        // The hook runs before the link-state edge and before anything is
        // (re)subscribed: the adopted session is the one that can finally name
        // the device, the owner's decision about the standing PLC_COMMS_LOST is
        // taken against the ids it settles on, and the ConditionRefresh burst
        // that follows the event subscribe pins every replayed condition's
        // entity at first sight. A hook that rejects the session has dropped it
        // already, so this arm falls through to the backoff with the outage
        // untouched. See PollerConfig::on_connected.
        reconnect_wait = config_.reconnect_interval;  // reset on success
        // Issue #496: connection restored - hand the link-state edge to the
        // owner on EVERY successful reconnect, whatever this process remembers
        // raising. The fault manager keys faults by fault_code and persists
        // them, so a fault raised before a restart is standing in the store with
        // nothing in memory to remember it. What is standing and who reported it
        // is a question for the owner's callback (see PollerConfig and
        // OpcuaPlugin's link-state decision), which is where the clear is
        // decided.
        if (config_.comms_lost_fault_enabled) {
          emit_comms_lost(/*active=*/false);
        }
        comms_lost_raised_ = false;
        comms_down_since_.reset();
        if (config_.prefer_subscriptions) {
          read_and_subscribe();
        }
        // Re-subscribe to AlarmCondition events on the new session and re-fire
        // ConditionRefresh so conditions that changed state while the link was
        // down are recovered. The client closed the previous session when it
        // marked itself disconnected, and again inside connect(), so nothing of
        // the old subscriptions is left to publish into this one.
        event_subscription_id_ = 0;
        event_monitored_item_ids_.clear();
        if (has_alarm_sources()) {
          setup_event_subscriptions();
        }
        sync_connectivity_check();
      } else {
        // Issue #496: still down - raise the component-scoped comms-lost fault
        // once the debounce window has elapsed (idempotent via the raised flag).
        if (comms_lost_should_raise(config_.comms_lost_fault_enabled, comms_lost_raised_, *comms_down_since_,
                                    std::chrono::steady_clock::now(), config_.comms_lost_debounce)) {
          // Issue #496: only latch once the fault sink can actually receive the
          // report. ReportFault is fire-and-forget, so a report sent before the
          // service is matched is dropped; latching regardless would then
          // suppress every retry and lose the fault. Leaving it unlatched re-runs
          // this arm on the next poll until the sink is discovered.
          if (!config_.report_sink_ready || config_.report_sink_ready()) {
            emit_comms_lost(/*active=*/true);
            comms_lost_raised_ = true;
          }
        }
        // Exponential backoff, capped at config_.max_reconnect_interval (60 s by
        // default, the rescan cadence while the reconnect arm also rescans).
        // condition_variable so stop() wakes immediately.
        {
          std::unique_lock<std::mutex> lock(stop_mutex_);
          stop_cv_.wait_for(lock, reconnect_wait, [this] {
            return !running_.load();
          });
        }
        reconnect_wait = next_reconnect_wait(reconnect_wait, config_.max_reconnect_interval);
        continue;
      }
    }

    // Poll if not using subscriptions, or as a health check
    if (!using_subscriptions_.load() || !client_.is_connected()) {
      do_poll();
    } else {
      // A subscription is silent while a value holds, so a point waiting on
      // raise_after_* would never be looked at again. While something waits,
      // each cycle rechecks it, so the wait can end (see DetectionPipeline). A
      // data change between this check and the pass is fine: evaluate() reads
      // the state again under the lock.
      bool waiting = false;
      {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        waiting = detection_.has_pending();
      }
      if (waiting) {
        evaluate_alarms(DetectionPipeline::Pass::kRecheck);
      }
    }

    // Issue #386: dispatch incoming AlarmCondition notifications. open62541's
    // client only delivers subscription callbacks during a runIterate (or
    // any sync API call). When the YAML has only event_alarms (no scalar
    // ``nodes:``) do_poll() does nothing, so we explicitly pump iterate
    // here to keep events flowing. Cheap when there are no pending
    // notifications; bounded by the timeout.
    //
    // Data-change subscriptions need the same pump: in subscription mode
    // do_poll() is skipped, so without it no value would ever arrive.
    if (event_subscription_id_ != 0 || using_subscriptions_.load()) {
      iterate(50);
    }

    // Fire poll callback for value bridging.
    // Called every cycle regardless of transport mode (poll or subscription)
    // so that ROS 2 publishers always receive updates.
    if (poll_callback_) {
      poll_callback_(snapshot());
    }

    // Sleep for poll interval. condition_variable so stop() wakes immediately.
    // In subscription mode the wait is cut into steps of the subscription
    // interval with an iterate after each one, so a data change reaches the
    // plugin within about one publishing interval and not once per poll. The
    // iterate stays on this thread, with the rechecks that read the same
    // state.
    const bool pump_subscriptions = using_subscriptions_.load();
    auto step = pump_subscriptions ? subscription_pump_interval(config_.subscription_interval_ms, config_.poll_interval)
                                   : config_.poll_interval;
    if ((pump_subscriptions || event_subscription_id_ != 0) && config_.connectivity_check_interval.count() > 0) {
      const auto check_step = std::max(kMinSubscriptionPumpInterval, config_.connectivity_check_interval);
      step = std::min(step, check_step);
    }
    const auto deadline = std::chrono::steady_clock::now() + config_.poll_interval;
    while (running_.load()) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        break;
      }
      {
        std::unique_lock<std::mutex> lock(stop_mutex_);
        const auto wait = std::min<std::chrono::steady_clock::duration>(step, deadline - now);
        if (stop_cv_.wait_for(lock, wait, [this] {
              return !running_.load();
            })) {
          break;
        }
      }
      // A link that dropped during the wait (e.g. via event_pump_thread_) goes back to reconnect.
      if (!client_.is_connected()) {
        break;
      }
      if (!pump_subscriptions || std::chrono::steady_clock::now() >= deadline) {
        continue;
      }
      iterate(50);
      // The iterate can find the link closed. The cached values are then no
      // longer observed, and a wait that ended on them would raise a fault the
      // reconnect keeps, so go back to the reconnect arm first.
      if (!client_.is_connected()) {
        break;
      }
      // While a fault waits, check it on every step, so the wait ends on time
      // and not at the next poll.
      bool waiting = false;
      {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        waiting = detection_.has_pending();
      }
      if (waiting) {
        evaluate_alarms(DetectionPipeline::Pass::kRecheck);
      }
    }
  }
}

void OpcuaPoller::do_poll() {
  std::vector<opcua::NodeId> node_ids;
  for (const auto * entry : readable_entries()) {
    node_ids.push_back(entry->node_id);
  }

  auto results = client_.read_values(node_ids);

  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    snapshot_.timestamp = std::chrono::system_clock::now();
    snapshot_.connected = client_.is_connected();
    snapshot_.poll_count++;

    for (const auto & r : results) {
      if (r.good) {
        snapshot_.values[r.node_id] = r.value;
        detection_.record_sample(r.node_id);
      } else {
        snapshot_.error_count++;
      }
    }
  }

  // A read that ended with the link closed can have waited the whole timeout,
  // so a value read before that would end a wait at a time nobody saw it.
  // Restart the waits first; points without a qualifier still raise and clear.
  if (!client_.is_connected()) {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    detection_.link_lost();
  }
  evaluate_alarms(DetectionPipeline::Pass::kValues);
}

void OpcuaPoller::evaluate_alarms(DetectionPipeline::Pass pass) {
  auto detection_entries = node_map_.detection_entries();
  if (detection_entries.empty()) {
    return;
  }

  // The poll thread and, with native alarms on, the event pump thread both get
  // here (the pump's iterate runs data-change callbacks too). Working out the
  // edges and sending them is one step under detection_mutex_, so a clear
  // worked out later can never be sent before a raise worked out earlier.
  std::lock_guard<std::mutex> detection_lock(detection_mutex_);

  // Collect raise/clear edges while holding the snapshot mutex.
  std::vector<DetectionPipeline::Change> changes;
  {
    std::lock_guard<std::mutex> snap_lock(snapshot_mutex_);
    changes = detection_.evaluate(detection_entries, snapshot_.values, using_subscriptions_.load(), pass,
                                  DetectionPipeline::Clock::now(), snapshot_.alarms);
  }  // snapshot_mutex_ released

  if (const auto delay = handover_delay_for_test_us_.load(); delay > 0) {
    std::this_thread::sleep_for(std::chrono::microseconds(delay));
  }

  // The callbacks run outside snapshot_mutex_ but under detection_mutex_, and
  // on a data change also under the OPC UA client's lock, so they must not call
  // the OPC UA client.
  if (!changes.empty()) {
    std::lock_guard<std::mutex> alarm_lock(alarm_mutex_);
    if (alarm_callback_) {
      for (const auto & c : changes) {
        alarm_callback_(c.entity_id, c.signal);
      }
    }
  }
}

}  // namespace ros2_medkit_gateway
