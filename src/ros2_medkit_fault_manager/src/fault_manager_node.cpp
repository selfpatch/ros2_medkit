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

#include "ros2_medkit_fault_manager/fault_manager_node.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cinttypes>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <nlohmann/json.hpp>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <vector>

#include "rclcpp/parameter_map.hpp"
#include "rclcpp/version.h"
#include "rcl/arguments.h"
#include "rcl/context.h"
#include "rcl/node.h"
#include "rcl_yaml_param_parser/parser.h"
#include "ros2_medkit_fault_manager/core/fault_manager_startup.hpp"
#include "ros2_medkit_fault_manager/core/params_file_scan.hpp"
#include "ros2_medkit_fault_manager/core/rosbag_served_size.hpp"
#include "ros2_medkit_fault_manager/ros2/fault_msg_conversions.hpp"
#include "ros2_medkit_fault_manager/sqlite_fault_storage.hpp"
#include "ros2_medkit_fault_manager/time_utils.hpp"
#include "ros2_medkit_msgs/msg/cluster_info.hpp"
#include "ros2_medkit_msgs/msg/environment_data.hpp"
#include "ros2_medkit_msgs/msg/extended_data_records.hpp"
#include "ros2_medkit_msgs/msg/muted_fault_info.hpp"
#include "ros2_medkit_msgs/msg/snapshot.hpp"

namespace ros2_medkit_fault_manager {

namespace {

using core::storage_unavailable;
using core::validate_fault_code;

constexpr const char * kRetentionParamPrefix = "snapshots.rosbag.retention.";
constexpr const char * kRetentionConfigFaultCode = "ROSBAG_RETENTION_CONFIG_INVALID";
constexpr const char * kStorageUnavailableFaultCode = "ROSBAG_STORAGE_UNAVAILABLE";
/// Read by the startup storage check also with rosbag capture off, where it is not declared.
constexpr const char * kStoragePathParam = "snapshots.rosbag.storage_path";

std::string join(const std::vector<std::string> & items, const char * separator) {
  std::string text;
  for (const auto & item : items) {
    text += (text.empty() ? "" : separator) + item;
  }
  return text;
}

/// Parameters files named in @p args, as rcl listed them.
void add_param_files(const rcl_arguments_t & args, std::vector<std::string> & files) {
  if (rcl_arguments_get_param_files_count(&args) <= 0) {
    return;
  }
  rcl_allocator_t allocator = rcl_get_default_allocator();
  char ** names = nullptr;
  if (rcl_arguments_get_param_files(&args, allocator, &names) != RCL_RET_OK || names == nullptr) {
    return;
  }
  const int count = rcl_arguments_get_param_files_count(&args);
  for (int i = 0; i < count; ++i) {
    if (std::find(files.begin(), files.end(), names[i]) == files.end()) {
      files.emplace_back(names[i]);
    }
    allocator.deallocate(names[i], allocator.state);
  }
  allocator.deallocate(names, allocator.state);
}

/// The parameter names per node section as the rcl loader reads @p file, and the sections rclcpp applies to
/// @p node_fqn. Each section is offered to rclcpp::parameter_map_from alone, so a section is mapped back exactly.
bool read_with_rcl(const std::string & file, const std::string & node_fqn, core::RclSections & names,
                   std::set<std::string> & applying) {
  rcl_params_t * params = rcl_yaml_node_struct_init(rcutils_get_default_allocator());
  if (params == nullptr) {
    return false;
  }
  const bool ok = rcl_parse_yaml_file(file.c_str(), params);
  if (ok) {
    for (size_t i = 0; i < params->num_nodes; ++i) {
      auto & section = names[params->node_names[i]];
      for (size_t j = 0; j < params->params[i].num_params; ++j) {
        section.push_back(params->params[i].parameter_names[j]);
      }
      rcl_params_t single = *params;
      single.num_nodes = 1;
      single.node_names = &params->node_names[i];
      single.params = &params->params[i];
      try {
        if (!rclcpp::parameter_map_from(&single, node_fqn.c_str()).empty()) {
          applying.insert(params->node_names[i]);
        }
      } catch (const std::exception &) {
        // The value conversion runs only for a section that applies.
        applying.insert(params->node_names[i]);
      }
    }
  }
  rcl_yaml_node_struct_fini(params);
  return ok;
}

core::ParamValue to_param_value(const rclcpp::ParameterValue & value) {
  switch (value.get_type()) {
    case rclcpp::PARAMETER_BOOL:
      return value.get<bool>();
    case rclcpp::PARAMETER_INTEGER:
      return value.get<int64_t>();
    case rclcpp::PARAMETER_DOUBLE:
      return value.get<double>();
    case rclcpp::PARAMETER_STRING:
      return value.get<std::string>();
    case rclcpp::PARAMETER_BYTE_ARRAY:
      return value.get<std::vector<uint8_t>>();
    case rclcpp::PARAMETER_BOOL_ARRAY:
      return value.get<std::vector<bool>>();
    case rclcpp::PARAMETER_INTEGER_ARRAY:
      return value.get<std::vector<int64_t>>();
    case rclcpp::PARAMETER_DOUBLE_ARRAY:
      return value.get<std::vector<double>>();
    case rclcpp::PARAMETER_STRING_ARRAY:
      return value.get<std::vector<std::string>>();
    case rclcpp::PARAMETER_NOT_SET:
      break;
  }
  return std::string{};
}

/// Validate a recording id (the bag directory basename, `fault_<CODE>_<millis>`).
///
/// Same alphabet and the same no-`..` rule as a fault code, because the id ends up
/// as a path segment and a filesystem lookup. The LENGTH bound is different: a
/// recording id is `fault_` + a fault code + `_` + a millisecond stamp, so a
/// maximal fault code produces ~148 characters and would be rejected by the
/// fault-code validator it is derived from.
std::string validate_recording_id(const std::string & recording_id) {
  constexpr size_t kMaxRecordingIdLength = core::kMaxFaultCodeLength + 32;

  if (recording_id.empty()) {
    return "recording_id cannot be empty";
  }
  if (recording_id.length() > kMaxRecordingIdLength) {
    return "recording_id exceeds maximum length of " + std::to_string(kMaxRecordingIdLength);
  }
  for (char c : recording_id) {
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '_' && c != '-' && c != '.') {
      return "recording_id contains invalid character '" + std::string(1, c) +
             "'. Only alphanumeric, underscore, hyphen, and dot are allowed";
    }
  }
  if (recording_id.find("..") != std::string::npos) {
    return "recording_id cannot contain '..'";
  }
  return "";  // Valid
}

/// A lookup of a recorded directory. kFailed (EACCES, EIO, ELOOP) proves neither that it exists nor that it is gone.
enum class DirectoryLookup { kFound, kMissing, kFailed };

DirectoryLookup look_up_directory(const std::string & path, std::string & error) {
  std::error_code ec;
  const bool found = std::filesystem::exists(path, ec);
  if (ec) {
    error = ec.message();
    return DirectoryLookup::kFailed;
  }
  return found ? DirectoryLookup::kFound : DirectoryLookup::kMissing;
}

bool published_live_directory(const RosbagFileInfo & row, const RetentionWorker & worker) {
  if (!row.publication_verified) {
    return false;
  }
  const auto identity = row.directory_identity.empty() ? worker.remembered_directory_id(row.file_path)
                                                       : std::optional<std::string>(row.directory_identity);
  return identity && RetentionWorker::live_directory_matches(row.file_path, *identity) == true;
}

/// The store marker is an empty file in storage_path named this prefix plus the store id. Empty, so it takes no
/// bytes from the free space the floor measures.
constexpr const char * kStoreMarkerPrefix = ".ros2_medkit_rosbag_store.";

std::string store_marker_name(const std::string & store_id) {
  return kStoreMarkerPrefix + store_id;
}

std::string store_marker_path(const std::string & storage_path, const std::string & store_id) {
  return (std::filesystem::path(storage_path) / store_marker_name(store_id)).string();
}

/// The ids of the store markers in @p storage_path other than the one of @p store_id.
std::vector<std::string> other_store_ids(const std::string & storage_path, const std::string & store_id) {
  const std::string prefix = kStoreMarkerPrefix;
  std::vector<std::string> ids;
  std::error_code ec;
  for (auto it = std::filesystem::directory_iterator(storage_path, ec);
       !ec && it != std::filesystem::directory_iterator(); it.increment(ec)) {
    const auto name = it->path().filename().string();
    if (name.size() > prefix.size() && name.compare(0, prefix.size(), prefix) == 0 &&
        name.substr(prefix.size()) != store_id) {
      ids.push_back(name.substr(prefix.size()));
    }
  }
  return ids;
}

/// Create the marker of @p store_id, and @p storage_path when it does not exist, and remove the markers of other
/// stores. An error message, or empty.
std::string create_store_marker(const std::string & storage_path, const std::string & store_id) {
  std::error_code ec;
  std::filesystem::create_directories(storage_path, ec);
  if (ec) {
    return ec.message();
  }
  const auto path = store_marker_path(storage_path, store_id);
  std::ofstream marker(path);
  if (!marker) {
    return "cannot create " + path;
  }
  for (const auto & other : other_store_ids(storage_path, store_id)) {
    std::filesystem::remove(store_marker_path(storage_path, other), ec);
  }
  return "";
}

/// A new store id: 128 random bits as 32 hex digits.
std::string new_store_id() {
  std::random_device random;
  std::ostringstream id;
  id << std::hex << std::setfill('0');
  for (int part = 0; part < 4; ++part) {
    id << std::setw(8) << random();
  }
  return id.str();
}

/// Service QoS for ~/report_fault, in the type the linked rclcpp takes. Not KEEP_ALL: the response
/// writer shares this QoS, and a client that stops acknowledging would fill its history.
auto report_fault_qos(size_t depth) {
#if defined(RCLCPP_VERSION_MAJOR) && RCLCPP_VERSION_MAJOR >= 28
  return rclcpp::ServicesQoS().keep_last(depth);
#else
  rmw_qos_profile_t qos = rmw_qos_profile_services_default;
  qos.depth = depth;
  return qos;
#endif
}

/// Service callback that runs @p handler. An exception from it is logged and the request is
/// answered by @p fail on a fresh response. AuditFailClosedError passes and ends the process.
template <typename ServiceT, typename Handler, typename Fail>
auto guarded_service(const rclcpp::Logger & logger, const char * name, Handler handler, Fail fail) {
  using Request = typename ServiceT::Request;
  using Response = typename ServiceT::Response;
  return [logger, name, handler = std::move(handler), fail = std::move(fail)](
             const std::shared_ptr<Request> & request, const std::shared_ptr<Response> & response) {
    try {
      handler(request, response);
    } catch (const core::AuditFailClosedError &) {
      throw;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger, "%s failed: %s", name, e.what());
      *response = Response();
      fail(*response, storage_unavailable(e));
    } catch (...) {
      RCLCPP_ERROR(logger, "%s failed: unknown exception", name);
      *response = Response();
      fail(*response, storage_unavailable(std::runtime_error("unknown exception")));
    }
  };
}

/// Timer callback that runs @p tick. An exception from it is logged; the timer keeps running and
/// its next tick retries. AuditFailClosedError passes and ends the process.
template <typename Tick>
auto guarded_timer(const rclcpp::Logger & logger, const char * name, Tick tick) {
  return [logger, name, tick = std::move(tick)]() {
    try {
      tick();
    } catch (const core::AuditFailClosedError &) {
      throw;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger, "%s timer failed, the next tick retries: %s", name, e.what());
    } catch (...) {
      RCLCPP_ERROR(logger, "%s timer failed, the next tick retries: unknown exception", name);
    }
  };
}

/// Set-parameters callback that runs @p callback. An exception from it is logged and refuses the set
/// with its reason. AuditFailClosedError passes and ends the process.
template <typename Callback>
auto guarded_parameters(const rclcpp::Logger & logger, Callback callback) {
  return [logger, callback = std::move(callback)](const std::vector<rclcpp::Parameter> & parameters) {
    rcl_interfaces::msg::SetParametersResult refused;
    refused.successful = false;
    try {
      return callback(parameters);
    } catch (const core::AuditFailClosedError &) {
      throw;
    } catch (const std::exception & e) {
      refused.reason = std::string("the parameter change failed: ") + e.what();
    } catch (...) {
      refused.reason = "the parameter change failed: unknown exception";
    }
    RCLCPP_ERROR(logger, "Set parameters refused: %s", refused.reason.c_str());
    return refused;
  };
}

/// Failure answer of a service whose response has success and error_message.
template <typename Response>
void fail_with_error_message(Response & response, const std::string & message) {
  response.success = false;
  response.error_message = message;
}

}  // namespace

FaultManagerNode::FaultManagerNode(const rclcpp::NodeOptions & options) : Node("fault_manager", options) {
  reject_moved_keys();
  config_ = declare_config();
  config_.logger_name = get_logger().get_name();
  const core::FlatParams retention_params = declare_retention_params();
  warn_on_unused_overrides();
  configure_retention(retention_params);
  for (const auto & notice : config_.validate()) {
    log_sink_.log(notice.level, notice.logger, notice.text);
  }

  storage_type_ = config_.storage_type;
  confirmation_threshold_ = static_cast<int32_t>(config_.confirmation_threshold);
  healing_enabled_ = config_.healing_enabled;
  healing_threshold_ = static_cast<int32_t>(config_.healing_threshold);
  auto_confirm_after_sec_ = config_.auto_confirm_after_sec;
  snapshot_recapture_cooldown_sec_ = config_.snapshots_recapture_cooldown_sec;
  capture_pool_size_ = static_cast<int>(config_.snapshots_capture_pool_size);
  capture_queue_depth_ = static_cast<int>(config_.snapshots_capture_queue_depth);
  capture_queue_full_policy_ = config_.snapshots_capture_queue_full_policy == "drop_oldest"
                                   ? QueueFullPolicy::kDropOldest
                                   : QueueFullPolicy::kRejectNewest;

  RCLCPP_INFO(get_logger(), "Capture concurrency: pool_size=%d, queue_depth=%d, policy=%s", capture_pool_size_,
              capture_queue_depth_,
              capture_queue_full_policy_ == QueueFullPolicy::kRejectNewest ? "reject_newest" : "drop_oldest");

  auto parts = core::build_core_parts(config_, log_sink_);

  // Create event publisher for SSE streaming
  event_publisher_ = create_publisher<ros2_medkit_msgs::msg::FaultEvent>("~/events", rclcpp::QoS(100).reliable());
  event_sink_ = std::make_unique<ros2::RosEventSink>(event_publisher_);
  capture_hooks_ = std::make_unique<ros2::RosCaptureHooks>(
      [this](const std::string & code, uint8_t severity) {
        return enqueue_capture(code, severity);
      },
      [this](const std::string & code) {
        if (rosbag_capture_) {
          rosbag_capture_->on_fault_prefailed(code);
        }
      },
      [this](const std::string & code) {
        if (rosbag_capture_) {
          rosbag_capture_->on_fault_cleared(code);
        }
      },
      [this](const std::string & code, std::chrono::steady_clock::time_point committed_at) {
        on_confirmed(code, committed_at);
      },
      [this](const std::string & code) {
        on_confirm_candidate(code);
      },
      [this](const std::string & code, const std::vector<std::string> & auto_cleared,
             std::chrono::steady_clock::time_point cleared_at) {
        if (clear_covers(kRetentionConfigFaultCode, code, auto_cleared)) {
          retention_config_fault_cleared(cleared_at);
        }
        if (clear_covers(kStorageUnavailableFaultCode, code, auto_cleared)) {
          storage_fault_cleared();
        }
      },
      [this](const std::string & code) {
        return rosbag_capture_ && rosbag_capture_->on_fault_healed(code);
      },
      [this](const std::string & code, uint8_t severity) {
        if (capture_pool_) {
          capture_pool_->update_severity(code, severity);
        }
      });
  core_ = std::make_unique<core::FaultManagerCore>(config_, std::move(parts), *event_sink_, *capture_hooks_,
                                                   wall_clock_, log_sink_);
  storage_ = &core_->storage();

  retention_worker_ =
      std::make_shared<RetentionWorker>(log_sink_, config_.logger_name, RetentionWorker::Mode::kThread, storage_);
  // A failed constructor does not run ~FaultManagerNode. Join the worker before
  // member cleanup destroys core_ and its storage.
  struct DrainOnFailure {
    RetentionWorker * worker;
    ~DrainOnFailure() noexcept {
      if (worker != nullptr) {
        try {
          worker->drain_and_stop();
        } catch (...) {
        }
      }
    }
  };
  DrainOnFailure stop_worker_on_failure{retention_worker_.get()};
  core::RosbagRetentionLimits retention_limits;
  retention_limits.max_bags_per_fault = static_cast<size_t>(config_.snapshots_rosbag_max_bags_per_fault);
  retention_limits.max_total_bytes = static_cast<size_t>(config_.snapshots_rosbag_max_total_storage_mb) * 1024 * 1024;
  retention_limits.auto_cleanup = config_.snapshots_rosbag_auto_cleanup;
  rosbag_retention_ =
      std::make_shared<core::RosbagRetention>(*storage_, retention_limits, log_sink_, config_.logger_name);
  rosbag_retention_->set_removal_binding([worker = retention_worker_](const std::string & path) {
    return worker->remembered_directory_id(path);
  });
  rosbag_retention_->set_uncertain_removal_hook([worker = retention_worker_](std::vector<core::FreedRecording> jobs) {
    worker->post_removals("uncertain removal", std::move(jobs));
  });
  rosbag_retention_->set_policy(retention_degraded_            ? core::RetentionMode::kDegraded
                                : retention_policy_ != nullptr ? core::RetentionMode::kConfigured
                                                               : core::RetentionMode::kUnconfigured,
                                retention_policy_);
  applied_retention_ = rosbag_retention_->policy_state();
  // Before any rule removes a row: an unavailable storage protects every recorded row.
  check_rosbag_storage_at_startup();

  // Runs after the override files are loaded, so a code with its own healing_enabled: true keeps
  // its HEALED status. Each flipped fault is audited, or the audit log's verify() would not see it.
  const auto reclassified = core::reclassify_stale_healed(
      *storage_, core_->fault_code_resolver(), core_->global_debounce(), core_->audit_log() != nullptr, log_sink_,
      config_.logger_name, [this](const fd::FaultRecord & fault, int64_t reclassified_at_ns) {
        audit_transition(kTransitionCleared, fault, "startup_reclassify", reclassified_at_ns);
      });
  // Only an explicit on_cleared: delete removes the recordings of a reclassified fault.
  for (const auto & code : reclassified) {
    try {
      auto removal = rosbag_retention_->on_startup_reclassified(code);
      if (!removal.deletes) {
        RCLCPP_DEBUG(get_logger(), "Fault '%s' reclassified as CLEARED at startup; keeping its recordings",
                     code.c_str());
        continue;
      }
      retention_worker_->post_removals("startup reclassify", std::move(removal.unlink_paths));
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Removing the recordings of fault '%s' reclassified at startup failed: %s",
                  code.c_str(), e.what());
    }
  }

  // Create service servers. A storage error fails the one request, never the process.
  using ros2_medkit_msgs::srv::ClearFault;
  using ros2_medkit_msgs::srv::DeleteRosbag;
  using ros2_medkit_msgs::srv::GetFault;
  using ros2_medkit_msgs::srv::GetRosbag;
  using ros2_medkit_msgs::srv::GetSnapshots;
  using ros2_medkit_msgs::srv::ListFaults;
  using ros2_medkit_msgs::srv::ListFaultsForEntity;
  using ros2_medkit_msgs::srv::ListRosbags;
  using ros2_medkit_msgs::srv::ReportFault;
  report_fault_srv_ =
      create_service<ReportFault>("~/report_fault",
                                  guarded_service<ReportFault>(
                                      get_logger(), "ReportFault",
                                      [this](const std::shared_ptr<ReportFault::Request> & request,
                                             const std::shared_ptr<ReportFault::Response> & response) {
                                        handle_report_fault(request, response);
                                      },
                                      [](ReportFault::Response & response, const std::string & /*message*/) {
                                        response.accepted = false;
                                      }),
                                  report_fault_qos(static_cast<size_t>(config_.report_fault_queue_depth)));
  RCLCPP_INFO(get_logger(), "Report queue depth: %" PRId64, config_.report_fault_queue_depth);

  // ListFaults has no failure field: a refused request answers an empty list.
  list_faults_srv_ = create_service<ListFaults>(
      "~/list_faults", guarded_service<ListFaults>(
                           get_logger(), "ListFaults",
                           [this](const std::shared_ptr<ListFaults::Request> & request,
                                  const std::shared_ptr<ListFaults::Response> & response) {
                             handle_list_faults(request, response);
                           },
                           [](ListFaults::Response & /*response*/, const std::string & /*message*/) {}));

  get_fault_srv_ =
      create_service<GetFault>("~/get_fault", guarded_service<GetFault>(
                                                  get_logger(), "GetFault",
                                                  [this](const std::shared_ptr<GetFault::Request> & request,
                                                         const std::shared_ptr<GetFault::Response> & response) {
                                                    handle_get_fault(request, response);
                                                  },
                                                  fail_with_error_message<GetFault::Response>));

  clear_fault_srv_ =
      create_service<ClearFault>("~/clear_fault", guarded_service<ClearFault>(
                                                      get_logger(), "ClearFault",
                                                      [this](const std::shared_ptr<ClearFault::Request> & request,
                                                             const std::shared_ptr<ClearFault::Response> & response) {
                                                        handle_clear_fault(request, response);
                                                      },
                                                      [](ClearFault::Response & response, const std::string & message) {
                                                        response.success = false;
                                                        response.message = message;
                                                      }));

  get_snapshots_srv_ = create_service<GetSnapshots>(
      "~/get_snapshots", guarded_service<GetSnapshots>(
                             get_logger(), "GetSnapshots",
                             [this](const std::shared_ptr<GetSnapshots::Request> & request,
                                    const std::shared_ptr<GetSnapshots::Response> & response) {
                               handle_get_snapshots(request, response);
                             },
                             fail_with_error_message<GetSnapshots::Response>));

  get_rosbag_srv_ =
      create_service<GetRosbag>("~/get_rosbag", guarded_service<GetRosbag>(
                                                    get_logger(), "GetRosbag",
                                                    [this](const std::shared_ptr<GetRosbag::Request> & request,
                                                           const std::shared_ptr<GetRosbag::Response> & response) {
                                                      handle_get_rosbag(request, response);
                                                    },
                                                    fail_with_error_message<GetRosbag::Response>));

  list_rosbags_srv_ = create_service<ListRosbags>("~/list_rosbags",
                                                  guarded_service<ListRosbags>(
                                                      get_logger(), "ListRosbags",
                                                      [this](const std::shared_ptr<ListRosbags::Request> & request,
                                                             const std::shared_ptr<ListRosbags::Response> & response) {
                                                        handle_list_rosbags(request, response);
                                                      },
                                                      fail_with_error_message<ListRosbags::Response>));

  // The code storage_unavailable tells a refused delete from a recording that is not there.
  delete_rosbag_srv_ = create_service<DeleteRosbag>(
      "~/delete_rosbag", guarded_service<DeleteRosbag>(
                             get_logger(), "DeleteRosbag",
                             [this](const std::shared_ptr<DeleteRosbag::Request> & request,
                                    const std::shared_ptr<DeleteRosbag::Response> & response) {
                               handle_delete_rosbag(request, response);
                             },
                             [](DeleteRosbag::Response & response, const std::string & message) {
                               response.success = false;
                               response.error_code = "storage_unavailable";
                               response.error_message = message;
                             }));

  list_faults_for_entity_srv_ = create_service<ListFaultsForEntity>(
      "~/list_faults_for_entity", guarded_service<ListFaultsForEntity>(
                                      get_logger(), "ListFaultsForEntity",
                                      [this](const std::shared_ptr<ListFaultsForEntity::Request> & request,
                                             const std::shared_ptr<ListFaultsForEntity::Response> & response) {
                                        handle_list_faults_for_entity(request, response);
                                      },
                                      fail_with_error_message<ListFaultsForEntity::Response>));

  // Initialize snapshot capture
  auto snapshot_config = create_snapshot_config();
  if (snapshot_config.enabled) {
    snapshot_capture_ = std::make_shared<SnapshotCapture>(this, storage_, snapshot_config);
  }

  // Initialize rosbag capture if enabled
  if (snapshot_config.rosbag.enabled) {
    rosbag_capture_ = std::make_shared<RosbagCapture>(this, storage_, snapshot_config.rosbag, snapshot_config,
                                                      rosbag_retention_, retention_worker_);
    rosbag_capture_->set_publication_retry_hook([this](const std::optional<RosbagFileInfo> & uncertain) {
      if (uncertain) {
        std::lock_guard<std::mutex> lock(publication_floor_uncertain_mutex_);
        publication_floor_uncertain_.emplace(uncertain->recording_id, uncertain->created_at_ns, uncertain->file_path);
      }
      publication_retry_requested_.store(true);
      arm_retention_timer();
    });
    post_publication_floor_passes();

    // The recapture cooldown gates the capture job as a whole, bags included, so it
    // puts a floor under how often a history can actually grow: a fault that
    // re-confirms faster than the cooldown keeps ONE recording however high the cap
    // is. That is the flapping fault the cap exists for, so say it out loud at
    // startup rather than leaving an operator to infer it from a short history.
    // A rule's max_bags raises the cap for its faults just like max_bags_per_fault.
    const auto rule_cap = retention_policy_ ? retention_policy_->max_bags_other_than(1) : std::nullopt;
    if (snapshot_config.rosbag.max_bags_per_fault != 1 && snapshot_recapture_cooldown_sec_ > 0.0) {
      RCLCPP_WARN(get_logger(),
                  "snapshots.rosbag.max_bags_per_fault is %zu but snapshots.recapture_cooldown_sec is %.1fs, so a "
                  "fault that returns sooner than that still keeps one recording. Lower the cooldown to collect a "
                  "history of fast-repeating faults.",
                  snapshot_config.rosbag.max_bags_per_fault, snapshot_recapture_cooldown_sec_);
    } else if (rule_cap && snapshot_recapture_cooldown_sec_ > 0.0) {
      RCLCPP_WARN(get_logger(),
                  "%s%s is %lld but snapshots.recapture_cooldown_sec is %.1fs, so a fault that returns sooner than "
                  "that still keeps one recording. Lower the cooldown to collect a history of fast-repeating faults.",
                  kRetentionParamPrefix, rule_cap->first.c_str(), static_cast<long long>(rule_cap->second),
                  snapshot_recapture_cooldown_sec_);
    }
  }

  // Drive captures through a bounded pool instead of one thread per fault.
  if (snapshot_capture_ || rosbag_capture_) {
    auto snap = snapshot_capture_;
    auto bag = rosbag_capture_;
    // RosbagCapture is single-writer (one shared ring buffer + one active writer +
    // one recording state machine), so on_fault_confirmed() is not safe for the
    // pool_size concurrent calls the pool contract allows. Serialize just the rosbag
    // leg under this mutex; snapshot capture is independent and stays parallel.
    auto rosbag_mutex = std::make_shared<std::mutex>();
    auto retention = rosbag_retention_;
    capture_pool_ = std::make_unique<CaptureThreadPool>(
        static_cast<std::size_t>(capture_pool_size_), static_cast<std::size_t>(capture_queue_depth_),
        capture_queue_full_policy_, log_sink_,
        [snap, bag, rosbag_mutex](const std::string & fault_code) {
          if (snap) {
            snap->capture(fault_code);
          }
          if (bag) {
            std::lock_guard<std::mutex> bag_lock(*rosbag_mutex);
            bag->on_fault_confirmed(fault_code);
          }
        },
        config_.logger_name,
        [retention](const std::vector<std::string> & fault_codes, const std::vector<uint8_t> & severities) {
          return retention->capture_priorities(fault_codes, severities);
        });
  }

  // Created cancelled: it runs only while queued writes wait to be announced. It runs no tick job.
  announce_timer_ = create_wall_timer(std::chrono::seconds(1), guarded_timer(get_logger(), "announce_writes", [this]() {
                                        if (!core_->announce_queued_writes()) {
                                          announce_timer_->cancel();
                                        }
                                      }));
  announce_timer_->cancel();

  // One pass, here and on every tick. A pass the storage refuses is logged and the timer retries it.
  const auto run_retention_pass = [this]() {
    try {
      return retention_pass();
    } catch (const core::AuditFailClosedError &) {
      throw;
    } catch (const std::exception & e) {
      // What was pending stays pending: the timer stays armed and the next pass retries it.
      RCLCPP_WARN(get_logger(), "Retention config fault pass failed, retrying: %s", e.what());
      return true;
    }
  };

  // Created cancelled: it runs only while an own-fault action is pending.
  retention_timer_ = create_wall_timer(std::chrono::seconds(1),
                                       guarded_timer(get_logger(), "retention_config", [this, run_retention_pass]() {
                                         if (!run_retention_pass()) {
                                           std::lock_guard<std::mutex> lock(retention_timer_mutex_);
                                           retention_timer_->cancel();
                                           if (publication_retry_requested_.load()) {
                                             retention_timer_->reset();
                                           } else {
                                             RCLCPP_DEBUG(get_logger(), "Retention config fault timer cancelled");
                                           }
                                         }
                                       }));
  retention_timer_->cancel();
  if (run_retention_pass()) {
    retention_timer_->reset();
    RCLCPP_DEBUG(get_logger(), "Retention config fault timer armed");
  }

  // Both jobs run inside the core; the timers only deliver the wall clock. A tick the storage
  // refuses is logged, and the timer keeps running.
  if (core_->correlation()) {
    const auto cleanup_interval_ms = static_cast<int64_t>(config_.correlation_cleanup_interval_sec * 1000);
    correlation_cleanup_timer_ = create_wall_timer(std::chrono::milliseconds(cleanup_interval_ms),
                                                   guarded_timer(get_logger(), "correlation_cleanup", [this]() {
                                                     core_->tick(get_wall_clock_ns());
                                                   }));
  }

  if (auto_confirm_after_sec_ > 0.0) {
    auto_confirm_timer_ =
        create_wall_timer(std::chrono::seconds(1), guarded_timer(get_logger(), "auto_confirm", [this]() {
                            core_->tick(get_wall_clock_ns());
                          }));
    RCLCPP_INFO(get_logger(),
                "FaultManager node started (storage=%s, confirmation_threshold=%d, "
                "healing=%s, healing_threshold=%d, auto_confirm_after=%.1fs)",
                storage_type_.c_str(), core_->global_debounce().confirmation_threshold,
                core_->global_debounce().healing_enabled ? "enabled" : "disabled",
                core_->global_debounce().healing_threshold, auto_confirm_after_sec_);
  } else {
    RCLCPP_INFO(get_logger(),
                "FaultManager node started (storage=%s, confirmation_threshold=%d, healing=%s, "
                "healing_threshold=%d)",
                storage_type_.c_str(), core_->global_debounce().confirmation_threshold,
                core_->global_debounce().healing_enabled ? "enabled" : "disabled",
                core_->global_debounce().healing_threshold);
  }

  // Last, so a constructor that throws leaves no job running on members being destroyed. Only a
  // valid policy with a max age or a floor runs it.
  if (retention_policy_ && retention_policy_->runs_periodic()) {
    retention_worker_->set_periodic(std::chrono::seconds(retention_policy_->sweep_interval_sec()), [this]() {
      run_retention_passes();
    });
    periodic_interval_sec_ = retention_policy_->sweep_interval_sec();
  }
  // After the last declaration: a change applies to every member built above.
  retention_params_handle_ = add_on_set_parameters_callback(
      guarded_parameters(get_logger(), [this](const std::vector<rclcpp::Parameter> & parameters) {
        return on_retention_params_set(parameters);
      }));
  stop_worker_on_failure.worker = nullptr;
}

FaultManagerNode::~FaultManagerNode() {
  // Join capture workers FIRST so no worker is mid-capture when rosbag tears
  // down. RosbagCapture::stop() is not a barrier against an in-flight
  // on_fault_confirmed() (it clears subscriptions/buffers without serializing
  // against the capture path). See issue #441.
  if (capture_pool_) {
    capture_pool_->shutdown();
  }
  if (rosbag_capture_) {
    rosbag_capture_->stop();
  }
  // Last: runs the directory removals the clear and stale-row paths posted before exit.
  if (retention_worker_) {
    retention_worker_->drain_and_stop();
  }

  // Close the chain with a "logging deactivated" marker. Best-effort and appended
  // directly (recorded even in confirmed_only mode); a failure here must not throw
  // out of the destructor.
  if (auto * audit = core_ ? core_->audit_log() : nullptr) {
    try {
      AuditEvent marker;
      marker.fault_code = "__audit__";
      marker.transition = kTransitionLoggingDeactivated;
      marker.status = "INACTIVE";
      marker.source_id = "fault_manager";
      marker.description = "audit logging deactivated";
      marker.occurred_at_ns = get_wall_clock_ns();
      audit->append(marker);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Failed to append audit 'logging_deactivated' marker: %s", e.what());
    }
  }
}

core::CaptureResult FaultManagerNode::enqueue_capture(const std::string & fault_code, uint8_t severity) {
  // The own faults record nothing.
  if (fault_code == kRetentionConfigFaultCode || fault_code == kStorageUnavailableFaultCode) {
    return {};
  }
  if (!capture_pool_) {
    return {};
  }
  const EnqueueOutcome outcome = capture_pool_->enqueue(fault_code, severity);
  // Every drop is a lost recording: one WARN each, not throttled.
  const char * policy = capture_queue_full_policy_ == QueueFullPolicy::kRejectNewest ? "reject_newest" : "drop_oldest";
  switch (outcome.result) {
    case EnqueueResult::kAccepted:
      return {core::CaptureEnqueue::kAccepted, {}};
    case EnqueueResult::kEvictedOldest:
      RCLCPP_WARN(get_logger(),
                  "Capture queue full (%s): dropped the pending capture of '%s' (priority %lld) for '%s' "
                  "(pool=%d, queue=%d, total_dropped=%llu)",
                  policy, outcome.evicted_code ? outcome.evicted_code->c_str() : "?",
                  static_cast<long long>(outcome.dropped_priority), fault_code.c_str(), capture_pool_size_,
                  capture_queue_depth_, static_cast<unsigned long long>(capture_pool_->dropped_captures()));
      return {core::CaptureEnqueue::kEvictedOldest, outcome.evicted_code.value_or(std::string{})};
    case EnqueueResult::kDroppedNewest:
      RCLCPP_WARN(get_logger(),
                  "Capture queue full (%s): dropped the capture of '%s' (priority %lld) "
                  "(pool=%d, queue=%d, total_dropped=%llu)",
                  policy, fault_code.c_str(), static_cast<long long>(outcome.dropped_priority), capture_pool_size_,
                  capture_queue_depth_, static_cast<unsigned long long>(capture_pool_->dropped_captures()));
      return {core::CaptureEnqueue::kDroppedNewest, {}};
    case EnqueueResult::kRejectedShuttingDown:
      RCLCPP_DEBUG(get_logger(), "Capture pool shutting down; skipped capture for '%s'", fault_code.c_str());
      return {core::CaptureEnqueue::kShuttingDown, {}};
  }
  return {};
}

void FaultManagerNode::handle_report_fault(
    const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Response> & response) {
  fd::FaultReport report;
  report.fault_code = request->fault_code;
  report.kind = static_cast<fd::ReportKind>(request->event_type);
  report.severity = request->severity;
  report.description = request->description;
  report.source_id = request->source_id;
  response->accepted = core_->report(report).accepted;
  arm_announce_timer();
}

void FaultManagerNode::arm_announce_timer() {
  if (announce_timer_->is_canceled() && core_->has_queued_writes()) {
    announce_timer_->reset();
  }
}

void FaultManagerNode::handle_list_faults(
    const std::shared_ptr<ros2_medkit_msgs::srv::ListFaults::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::ListFaults::Response> & response) {
  core::ListQuery query;
  query.filter_by_severity = request->filter_by_severity;
  query.severity = request->severity;
  query.statuses = request->statuses;
  query.include_muted = request->include_muted;
  query.include_clusters = request->include_clusters;
  const auto outcome = core_->list(query);

  response->faults.reserve(outcome.faults.size());
  for (const auto & record : outcome.faults) {
    response->faults.push_back(ros2::to_msg(record));
  }
  response->muted_count = outcome.muted_count;
  response->cluster_count = outcome.cluster_count;
  response->muted_faults.reserve(outcome.muted_faults.size());
  for (const auto & muted : outcome.muted_faults) {
    ros2_medkit_msgs::msg::MutedFaultInfo info;
    info.fault_code = muted.fault_code;
    info.root_cause_code = muted.root_cause_code;
    info.rule_id = muted.rule_id;
    info.delay_ms = muted.delay_ms;
    response->muted_faults.push_back(info);
  }
  response->clusters.reserve(outcome.clusters.size());
  for (const auto & cluster : outcome.clusters) {
    ros2_medkit_msgs::msg::ClusterInfo info;
    info.cluster_id = cluster.cluster_id;
    info.rule_id = cluster.rule_id;
    info.rule_name = cluster.rule_name;
    info.label = cluster.label;
    info.representative_code = cluster.representative_code;
    info.representative_severity = cluster.representative_severity;
    info.fault_codes = cluster.fault_codes;
    info.count = cluster.count;
    info.first_at = ros2::ns_to_time_msg(cluster.first_at_ns);
    info.last_at = ros2::ns_to_time_msg(cluster.last_at_ns);
    response->clusters.push_back(info);
  }
}

void FaultManagerNode::handle_clear_fault(
    const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Response> & response) {
  auto outcome = core_->clear(request->fault_code, request->skip_correlation_auto_clear);
  // A confirmation before a successful clear of the own fault, or of a root cause that auto-clears it, must not bring
  // it back. A clear announced late does the same through CaptureHooks::on_cleared_late.
  if (outcome.success && clear_covers(kRetentionConfigFaultCode, request->fault_code, outcome.auto_cleared_codes)) {
    retention_config_fault_cleared(std::chrono::steady_clock::now());
  }
  if (outcome.success && clear_covers(kStorageUnavailableFaultCode, request->fault_code, outcome.auto_cleared_codes)) {
    storage_fault_cleared();
  }
  response->success = outcome.success;
  response->message = std::move(outcome.message);
  response->auto_cleared_codes = std::move(outcome.auto_cleared_codes);
  arm_announce_timer();
}

void FaultManagerNode::handle_get_fault(const std::shared_ptr<ros2_medkit_msgs::srv::GetFault::Request> & request,
                                        const std::shared_ptr<ros2_medkit_msgs::srv::GetFault::Response> & response) {
  recheck_store_marker();
  recover_legacy_rosbag_on_request();
  const auto revision = rosbag_retention_->removal_revision();
  const auto detail = core_->get(request->fault_code, [this](const RosbagFileInfo & row) {
    return published_live_directory(row, *retention_worker_);
  });
  if (get_fault_after_read_hook_for_test_) {
    get_fault_after_read_hook_for_test_(*rosbag_retention_);
  }
  response->success = detail.success;
  response->error_message = detail.error_message;
  if (detail.fault.fault_code.empty()) {
    return;
  }
  response->fault = ros2::to_msg(detail.fault);
  response->environment_data.extended_data_records.first_occurrence_ns = detail.first_occurrence_ns;
  response->environment_data.extended_data_records.last_occurrence_ns = detail.last_occurrence_ns;
  // get() has read metadata.yaml outside the core lock. Do not advertise a
  // bulk-data ID that retention released during that read.
  const bool recheck = revision != rosbag_retention_->removal_revision();
  std::set<std::tuple<std::string, std::string, std::string>> live;
  if (recheck) {
    try {
      for (const auto & row : storage_->get_rosbag_files(request->fault_code)) {
        if (published_live_directory(row, *retention_worker_)) {
          live.emplace(row.recording_id, row.file_path, row.directory_identity);
        }
      }
    } catch (const std::exception & e) {
      response->success = false;
      response->error_message = storage_unavailable(e);
      return;
    }
  }
  // The gateway addresses a rosbag snapshot by recording ID. A reused ID can
  // name another directory outside this fault's entity, so only a globally
  // unique path may become a download link.
  std::unordered_map<std::string, std::string> addressable_paths;
  try {
    std::set<std::string> requested_ids;
    for (const auto & entry : detail.snapshots) {
      if (entry.type == core::kSnapshotRosbag && !entry.bulk_data_id.empty()) {
        requested_ids.insert(entry.bulk_data_id);
      }
    }
    if (!requested_ids.empty()) {
      std::unordered_map<std::string, std::string> first_path;
      std::set<std::string> ambiguous;
      for (const auto & row : storage_->get_all_rosbag_files()) {
        const auto & id = row.recording_id;
        if (requested_ids.count(id) == 0) {
          continue;
        }
        const auto [it, inserted] = first_path.emplace(id, row.file_path);
        if (!inserted && it->second != row.file_path) {
          ambiguous.insert(id);
        }
      }
      for (const auto & id : requested_ids) {
        const auto first = first_path.find(id);
        addressable_paths.emplace(id, first != first_path.end() && ambiguous.count(id) == 0 ? first->second : "");
      }
    }
  } catch (const std::exception & e) {
    response->success = false;
    response->error_message = storage_unavailable(e);
    return;
  }
  for (const auto & entry : detail.snapshots) {
    if (recheck && entry.type == core::kSnapshotRosbag &&
        live.count({entry.bulk_data_id, entry.rosbag_file_path, entry.rosbag_directory_identity}) == 0) {
      continue;
    }
    if (entry.type == core::kSnapshotRosbag &&
        (entry.bulk_data_id.empty() || addressable_paths.at(entry.bulk_data_id) != entry.rosbag_file_path)) {
      continue;
    }
    ros2_medkit_msgs::msg::Snapshot snapshot;
    snapshot.type = entry.type;
    snapshot.name = entry.name;
    snapshot.data = entry.data;
    snapshot.topic = entry.topic;
    snapshot.message_type = entry.message_type;
    snapshot.bulk_data_id = entry.bulk_data_id;
    snapshot.size_bytes = entry.size_bytes;
    snapshot.duration_sec = entry.duration_sec;
    snapshot.format = entry.format;
    snapshot.captured_at_ns = entry.captured_at_ns;
    response->environment_data.snapshots.push_back(snapshot);
  }
}

void FaultManagerNode::publish_fault_event(const std::string & event_type, const fd::FaultRecord & fault) {
  fd::FaultEventRecord event;
  event.event_type = event_type;
  event.fault = fault;
  event.timestamp_ns = wall_clock_.now_ns();
  event_sink_->publish(event);

  RCLCPP_DEBUG(get_logger(), "Published fault event: %s for fault_code=%s", event_type.c_str(),
               fault.fault_code.c_str());
}

void FaultManagerNode::audit_transition(const char * transition, const fd::FaultRecord & fault,
                                        const std::string & source_id, int64_t occurred_at_ns) {
  core_->record_transition(transition, fault, source_id, occurred_at_ns);
}

core::FaultManagerConfig FaultManagerNode::declare_config() {
  core::FaultManagerConfig c;
  c.storage_type = declare_parameter<std::string>("storage_type", c.storage_type);
  c.database_path = declare_parameter<std::string>("database_path", c.database_path);
  c.database_url = declare_parameter<std::string>("database_url", c.database_url);
  c.confirmation_threshold = declare_parameter<int64_t>("confirmation_threshold", c.confirmation_threshold);
  c.healing_enabled = declare_parameter<bool>("healing_enabled", c.healing_enabled);
  c.healing_threshold = declare_parameter<int64_t>("healing_threshold", c.healing_threshold);
  c.auto_confirm_after_sec = declare_parameter<double>("auto_confirm_after_sec", c.auto_confirm_after_sec);
  // Read once, when the service is created.
  rcl_interfaces::msg::ParameterDescriptor read_only;
  read_only.read_only = true;
  c.report_fault_queue_depth =
      declare_parameter<int64_t>("report_fault_queue_depth", c.report_fault_queue_depth, read_only);
  c.snapshots_recapture_cooldown_sec =
      declare_parameter<double>("snapshots.recapture_cooldown_sec", c.snapshots_recapture_cooldown_sec);
  c.snapshots_capture_pool_size =
      declare_parameter<int64_t>("snapshots.capture_pool_size", c.snapshots_capture_pool_size);
  c.snapshots_capture_queue_depth =
      declare_parameter<int64_t>("snapshots.capture_queue_depth", c.snapshots_capture_queue_depth);
  c.snapshots_capture_queue_full_policy =
      declare_parameter<std::string>("snapshots.capture_queue_full_policy", c.snapshots_capture_queue_full_policy);
  c.snapshots_retain_on_clear = declare_parameter<bool>("snapshots.retain_on_clear", c.snapshots_retain_on_clear);
  c.snapshots_max_per_fault = declare_parameter<int64_t>("snapshots.max_per_fault", c.snapshots_max_per_fault);
  c.near_miss_max_per_fault = declare_parameter<int64_t>("near_miss.max_per_fault", c.near_miss_max_per_fault);
  c.entity_thresholds_config_file =
      declare_parameter<std::string>("entity_thresholds.config_file", c.entity_thresholds_config_file);
  c.fault_thresholds_config_file =
      declare_parameter<std::string>("fault_thresholds.config_file", c.fault_thresholds_config_file);
  c.audit_log_enabled = declare_parameter<bool>("audit_log.enabled", c.audit_log_enabled);
  c.audit_log_transitions = declare_parameter<std::string>("audit_log.transitions", c.audit_log_transitions);
  c.audit_log_retention_max_records =
      declare_parameter<int64_t>("audit_log.retention_max_records", c.audit_log_retention_max_records);
  c.audit_log_fail_closed = declare_parameter<bool>("audit_log.fail_closed", c.audit_log_fail_closed);
  c.audit_log_database_path = declare_parameter<std::string>("audit_log.database_path", c.audit_log_database_path);
  c.correlation_config_file = declare_parameter<std::string>("correlation.config_file", c.correlation_config_file);
  c.correlation_cleanup_interval_sec =
      declare_parameter<double>("correlation.cleanup_interval_sec", c.correlation_cleanup_interval_sec);

  c.snapshots_enabled = declare_parameter<bool>("snapshots.enabled", c.snapshots_enabled);
  c.snapshots_background_capture =
      declare_parameter<bool>("snapshots.background_capture", c.snapshots_background_capture);
  c.snapshots_timeout_sec = declare_parameter<double>("snapshots.timeout_sec", c.snapshots_timeout_sec);
  c.snapshots_max_message_size = declare_parameter<int64_t>("snapshots.max_message_size", c.snapshots_max_message_size);
  c.snapshots_default_topics =
      declare_parameter<std::vector<std::string>>("snapshots.default_topics", c.snapshots_default_topics);
  c.snapshots_entity_default = declare_parameter<bool>("snapshots.entity_default", c.snapshots_entity_default);
  c.snapshots_config_file = declare_parameter<std::string>("snapshots.config_file", c.snapshots_config_file);

  // The rosbag parameters are declared only when rosbag capture is on.
  c.snapshots_rosbag_enabled = declare_parameter<bool>("snapshots.rosbag.enabled", c.snapshots_rosbag_enabled);
  if (c.snapshots_rosbag_enabled) {
    c.snapshots_rosbag_duration_sec =
        declare_parameter<double>("snapshots.rosbag.duration_sec", c.snapshots_rosbag_duration_sec);
    c.snapshots_rosbag_duration_after_sec =
        declare_parameter<double>("snapshots.rosbag.duration_after_sec", c.snapshots_rosbag_duration_after_sec);
    c.snapshots_rosbag_topics = declare_parameter<std::string>("snapshots.rosbag.topics", c.snapshots_rosbag_topics);
    c.snapshots_rosbag_include_topics = declare_parameter<std::vector<std::string>>("snapshots.rosbag.include_topics",
                                                                                    c.snapshots_rosbag_include_topics);
    c.snapshots_rosbag_exclude_topics = declare_parameter<std::vector<std::string>>("snapshots.rosbag.exclude_topics",
                                                                                    c.snapshots_rosbag_exclude_topics);
    c.snapshots_rosbag_exclude_sensor_topics =
        declare_parameter<bool>("snapshots.rosbag.exclude_sensor_topics", c.snapshots_rosbag_exclude_sensor_topics);
    c.snapshots_rosbag_qos_match = declare_parameter<bool>("snapshots.rosbag.qos_match", c.snapshots_rosbag_qos_match);
    c.snapshots_rosbag_lazy_start =
        declare_parameter<bool>("snapshots.rosbag.lazy_start", c.snapshots_rosbag_lazy_start);
    c.snapshots_rosbag_format = declare_parameter<std::string>("snapshots.rosbag.format", c.snapshots_rosbag_format);
    c.snapshots_rosbag_storage_path =
        declare_parameter<std::string>(kStoragePathParam, c.snapshots_rosbag_storage_path);
    c.snapshots_rosbag_max_bag_size_mb =
        declare_parameter<int64_t>("snapshots.rosbag.max_bag_size_mb", c.snapshots_rosbag_max_bag_size_mb);
    c.snapshots_rosbag_max_total_storage_mb =
        declare_parameter<int64_t>("snapshots.rosbag.max_total_storage_mb", c.snapshots_rosbag_max_total_storage_mb);
    c.snapshots_rosbag_max_buffer_mb =
        declare_parameter<int64_t>("snapshots.rosbag.max_buffer_mb", c.snapshots_rosbag_max_buffer_mb);
    c.snapshots_rosbag_max_bags_per_fault =
        declare_parameter<int64_t>("snapshots.rosbag.max_bags_per_fault", c.snapshots_rosbag_max_bags_per_fault);
    c.snapshots_rosbag_auto_cleanup =
        declare_parameter<bool>("snapshots.rosbag.auto_cleanup", c.snapshots_rosbag_auto_cleanup);
  } else {
    // Not declared, but the storage check reads it: another type stops the start as the declaration does.
    const auto & overrides = get_node_parameters_interface()->get_parameter_overrides();
    const auto path = overrides.find(kStoragePathParam);
    if (path != overrides.end() && path->second.get_type() != rclcpp::PARAMETER_STRING &&
        path->second.get_type() != rclcpp::PARAMETER_NOT_SET) {
      throw rclcpp::exceptions::InvalidParameterTypeException(
          kStoragePathParam, "expected [string] got [" + rclcpp::to_string(path->second.get_type()) + "]");
    }
  }
  return c;
}

core::FlatParams FaultManagerNode::declare_retention_params() {
  core::FlatParams flat;
  // Any type: the parser checks it, so a wrong type is a reason, not an rclcpp type error.
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  const std::string prefix = kRetentionParamPrefix;
  for (const auto & [name, value] : get_node_parameters_interface()->get_parameter_overrides()) {
    if (name.compare(0, prefix.size(), prefix) != 0 || value.get_type() == rclcpp::PARAMETER_NOT_SET) {
      continue;
    }
    declare_parameter(name, value, descriptor);
    flat[name.substr(prefix.size())] = to_param_value(value);
    retention_given_.insert(name.substr(prefix.size()));
  }
  // Declared also when not given, so they can be set while the node runs. A default does not reach the parser.
  const core::RetentionPolicy defaults;
  const std::pair<const char *, int64_t> scalars[] = {{"min_free_disk_mb", defaults.min_free_disk_mb()},
                                                      {"sweep_interval_sec", defaults.sweep_interval_sec()}};
  for (const auto & [key, value] : scalars) {
    if (!has_parameter(prefix + key)) {
      declare_parameter(prefix + key, rclcpp::ParameterValue(value), descriptor);
    }
  }
  return flat;
}

rcl_interfaces::msg::SetParametersResult
FaultManagerNode::on_retention_params_set(const std::vector<rclcpp::Parameter> & parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  const std::string prefix = kRetentionParamPrefix;
  core::FlatParams changed;
  std::vector<std::string> refused;
  std::vector<std::string> others;
  for (const auto & parameter : parameters) {
    const std::string & name = parameter.get_name();
    if (name.compare(0, prefix.size(), prefix) != 0) {
      others.push_back(name);
      continue;
    }
    // rclcpp undeclares a dynamically typed parameter set to PARAMETER_NOT_SET.
    if (parameter.get_type() == rclcpp::PARAMETER_NOT_SET) {
      refused.push_back(name + ": a retention parameter cannot be unset; set a value");
      continue;
    }
    changed[name.substr(prefix.size())] = to_param_value(parameter.get_parameter_value());
  }
  if (!refused.empty()) {
    result.successful = false;
    result.reason = join(refused, "; ");
    return result;
  }
  if (changed.empty()) {
    return result;
  }
  // A later callback (rclcpp's use_sim_time check) can still refuse the other names after this one published.
  if (!others.empty()) {
    result.successful = false;
    result.reason = "set the retention parameters on their own, not with " + join(others, ", ");
    return result;
  }

  // Only the errors the change adds refuse it: in degrade each invalid key can be repaired on its own.
  core::FlatParams current;
  for (const auto & key : retention_given_) {
    current[key] = to_param_value(get_parameter(prefix + key).get_parameter_value());
  }
  core::FlatParams candidate = current;
  for (const auto & [key, value] : changed) {
    candidate[key] = value;
  }
  const auto now = core::RetentionPolicy::parse(current);
  auto next = core::RetentionPolicy::parse(candidate);
  std::vector<std::string> added;
  for (const auto & error : next.errors) {
    if (std::find(now.errors.begin(), now.errors.end(), error) == now.errors.end()) {
      added.push_back(prefix + error);
    }
  }
  if (!added.empty()) {
    result.successful = false;
    result.reason = join(added, "; ");
    return result;
  }

  std::vector<std::string> names;
  for (const auto & entry : changed) {
    retention_given_.insert(entry.first);
    names.push_back(prefix + entry.first);
  }
  if (!config_.snapshots_rosbag_enabled) {
    RCLCPP_INFO(get_logger(),
                "Rosbag retention parameter %s changed, but snapshots.rosbag.enabled is false. The rules "
                "are not used.",
                join(names, ", ").c_str());
    return result;
  }
  if (!next.policy) {
    retention_fault_description_ =
        "Invalid rosbag retention configuration, the rules are not used: " + join(next.errors, "; ");
    RCLCPP_INFO(get_logger(),
                "Rosbag retention rules changed (degraded): %s changed, the configuration is still "
                "invalid: %s",
                join(names, ", ").c_str(), join(next.errors, "; ").c_str());
    return result;
  }

  // rclcpp stores the value after this callback returns, and Humble has no post-set callback: every check passed.
  retention_policy_ = std::make_shared<const core::RetentionPolicy>(std::move(*next.policy));
  rosbag_retention_->set_policy(core::RetentionMode::kConfigured, retention_policy_);
  RCLCPP_INFO(get_logger(), "Rosbag retention rules changed (configured): %s", retention_policy_->describe().c_str());
  if (retention_degraded_) {
    // The own fault is cleared by the retention timer, on the executor: no storage call here.
    retention_degraded_ = false;
    retention_fault_description_.clear();
    retention_candidates_.clear();
    retention_reraise_ = false;
    retention_startup_pending_ = true;
    arm_retention_timer();
  }
  auto state = std::make_shared<core::RetentionPolicyState>();
  state->mode = core::RetentionMode::kConfigured;
  state->policy = retention_policy_;
  // The worker is drained in the destructor, before the members this job reads.
  retention_worker_->post("retention change",
                          [this, next_state = std::shared_ptr<const core::RetentionPolicyState>(std::move(state))]() {
                            apply_retention_change(next_state);
                          });
  return result;
}

void FaultManagerNode::apply_retention_change(const std::shared_ptr<const core::RetentionPolicyState> & next) {
  using StatusChange = core::RosbagRetention::StatusChange;
  // Null: no state applied in full, so no cap and no delete action counts as applied.
  const auto previous = applied_retention_;
  // Read before the rows: a release after this read posts its job behind this one.
  const bool protecting = rosbag_retention_->holds_protection();
  std::vector<std::string> failed;
  std::string error;
  size_t capped_codes = 0;
  size_t cap_removed = 0;
  size_t acted_faults = 0;
  size_t action_removed = 0;

  // One read of the rows and one of the faults serve the caps and the status actions.
  std::vector<RosbagFileInfo> rows;
  std::vector<fd::FaultRecord> faults;
  try {
    rows = storage_->get_all_rosbag_files();
    faults = storage_->get_all_faults();
  } catch (const std::exception & e) {
    failed = {"caps", "status actions"};
    error = e.what();
  }
  if (failed.empty()) {
    std::set<std::string> codes;
    for (const auto & row : rows) {
      codes.insert(row.fault_code);
    }
    std::map<std::string, const fd::FaultRecord *> fault_by_code;
    for (const auto & fault : faults) {
      fault_by_code.emplace(fault.fault_code, &fault);
    }
    // Severity INFO for a code with rows and no fault, as the store resolves it.
    const auto severity_of = [&fault_by_code](const std::string & code) {
      const auto found = fault_by_code.find(code);
      return found != fault_by_code.end() ? found->second->severity : uint8_t{0};
    };

    std::vector<std::string> lowered;
    for (const auto & code : codes) {
      const size_t before = previous ? rosbag_retention_->cap_under(*previous, code, severity_of(code)) : 0;
      const size_t after = rosbag_retention_->cap_under(*next, code, severity_of(code));
      if (after != 0 && (before == 0 || after < before)) {
        lowered.push_back(code);
      }
    }
    if (!lowered.empty()) {
      try {
        const auto outcome = rosbag_retention_->trim_to_caps(lowered);
        capped_codes = lowered.size();
        cap_removed = outcome.unlink_paths.size();
        for (const auto & recording : outcome.unlink_paths) {
          retention_worker_->remove_recording(recording);
        }
      } catch (const std::exception & e) {
        failed.emplace_back("caps");
        error = e.what();
      }
    }

    // A status action that became delete applies to the faults already in that status.
    std::vector<std::pair<StatusChange, std::string>> actions;
    for (const auto & fault : faults) {
      if (codes.count(fault.fault_code) == 0) {
        continue;
      }
      StatusChange change = StatusChange::kCleared;
      if (fault.status == fd::fault_status::kHealed) {
        change = StatusChange::kHealed;
      } else if (fault.status != fd::fault_status::kCleared) {
        continue;
      }
      if (!(previous && rosbag_retention_->deletes_under(*previous, change, fault.fault_code, fault.severity)) &&
          rosbag_retention_->deletes_under(*next, change, fault.fault_code, fault.severity)) {
        actions.emplace_back(change, fault.fault_code);
      }
    }
    bool actions_failed = false;
    for (const auto & [change, code] : actions) {
      core::RemovalOutcome outcome;
      try {
        // Under the core mutex the status read again is exact: no report can change it before the removal.
        core_->run_status_action(code, [&, change_of = change, code_of = code]() {
          outcome = rosbag_retention_->apply_status_action_if_current(change_of, code_of);
          return outcome.deletes;
        });
      } catch (const std::exception & e) {
        actions_failed = true;
        error = e.what();
        continue;
      }
      if (outcome.deletes) {
        ++acted_faults;
        action_removed += outcome.unlink_paths.size();
        for (const auto & recording : outcome.unlink_paths) {
          retention_worker_->remove_recording(recording);
        }
      }
    }
    if (actions_failed) {
      failed.emplace_back("status actions");
    }
  }

  // Only a change of a max age, the floor or the interval, or a periodic job that starts, runs the passes.
  const bool periodic_before = previous && previous->policy && previous->policy->runs_periodic();
  const bool periodic_after = next->policy && next->policy->runs_periodic();
  const bool passes_due = periodic_after && (!periodic_before || !previous->policy->same_passes(*next->policy));
  const std::optional<int64_t> interval =
      periodic_after ? std::optional<int64_t>(next->policy->sweep_interval_sec()) : std::nullopt;
  std::string periodic = "unchanged";
  // A job after a failed one has no previous state, so the interval set is compared with periodic_interval_sec_.
  if (passes_due || interval != periodic_interval_sec_) {
    if (interval) {
      // The next periodic pass one interval from now.
      retention_worker_->set_periodic(std::chrono::seconds(*interval), [this]() {
        run_retention_passes();
      });
      periodic = "every " + std::to_string(*interval) + " s";
    } else {
      retention_worker_->clear_periodic();
      periodic = "off";
    }
    periodic_interval_sec_ = interval;
  }
  std::vector<std::string> passes;
  if (passes_due) {
    if (next->policy->sweeps()) {
      passes.emplace_back("age sweep");
    }
    if (next->policy->min_free_disk_mb() > 0) {
      passes.emplace_back("floor pass");
    }
    for (auto & pass : run_retention_passes()) {
      failed.push_back(std::move(pass));
    }
  }

  if (!failed.empty()) {
    // A failed pass logged its own WARN.
    RCLCPP_WARN(get_logger(),
                "Rosbag retention change not applied: %s failed%s%s. The parameters keep their new values; set one "
                "again to retry.",
                join(failed, ", ").c_str(), error.empty() ? "" : ": ", error.c_str());
    applied_retention_ = nullptr;
    return;
  }
  // A job that skipped protected recordings applies again once the protection ends.
  applied_retention_ = protecting ? nullptr : next;
  const std::string passes_run = passes.empty() ? "none" : join(passes, ", ");
  RCLCPP_INFO(get_logger(),
              "Rosbag retention change applied: caps lowered for %zu fault code(s), %zu recording(s) removed; "
              "status actions for %zu fault(s), %zu recording(s) removed; passes run: %s; periodic job %s",
              capped_codes, cap_removed, acted_faults, action_removed, passes_run.c_str(), periodic.c_str());
}

void FaultManagerNode::post_retention_reapply() {
  // The worker is drained in the destructor, before the members this job reads.
  retention_worker_->post("retention reapply", [this]() {
    const auto state = rosbag_retention_->policy_state();
    if (applied_retention_ || state->mode != core::RetentionMode::kConfigured) {
      return;
    }
    apply_retention_change(state);
  });
}

std::vector<std::string> FaultManagerNode::run_retention_passes() {
  retention_worker_->retry_removals();
  std::vector<std::string> failed;
  const auto state = rosbag_retention_->policy_state();
  if (state->policy && state->policy->sweeps() && !sweep_expired_recordings()) {
    failed.emplace_back("sweep");
  }
  // No recording is stored by this pass: the floor has no priority limit.
  if (rosbag_capture_ && !rosbag_capture_->run_floor_pass("", 0)) {
    failed.emplace_back("floor");
  }
  return failed;
}

void FaultManagerNode::configure_retention(const core::FlatParams & params) {
  if (params.empty()) {
    return;
  }
  if (!config_.snapshots_rosbag_enabled) {
    RCLCPP_WARN(get_logger(),
                "Rosbag retention parameters are set but snapshots.rosbag.enabled is false. They are not used.");
    return;
  }
  auto parsed = core::RetentionPolicy::parse(params);
  if (!parsed.errors.empty()) {
    retention_degraded_ = true;
    retention_fault_description_ =
        "Invalid rosbag retention configuration, the rules are not used: " + join(parsed.errors, "; ");
    RCLCPP_ERROR(get_logger(), "%s", retention_fault_description_.c_str());
    return;
  }
  retention_policy_ = std::make_shared<const core::RetentionPolicy>(std::move(*parsed.policy));
  RCLCPP_INFO(get_logger(), "Rosbag retention rules: %s", retention_policy_->describe().c_str());
}

void FaultManagerNode::reject_moved_keys() {
  // The files come from the context's global arguments, which the node always applies, and from the
  // arguments of its own options.
  std::vector<std::string> files;
  add_param_files(get_node_base_interface()->get_context()->get_rcl_context()->global_arguments, files);
  if (const rcl_node_options_t * options = rcl_node_get_options(get_node_base_interface()->get_rcl_node_handle())) {
    add_param_files(options->arguments, files);
  }

  std::vector<std::string> moved;
  for (const auto & file : files) {
    const auto reading = core::read_params_file(file);
    core::RclSections loader;
    std::set<std::string> applying;
    if (!reading.readable || !read_with_rcl(file, get_fully_qualified_name(), loader, applying)) {
      RCLCPP_WARN(get_logger(), "Could not compare the parameters file %s with the loader's reading: %s", file.c_str(),
                  reading.readable ? "rcl could not read it" : reading.error.c_str());
      continue;
    }
    for (const auto & difference : core::find_differences(reading, loader, applying)) {
      std::string text = file + ": parameter '" + difference.name + "' is read " +
                         std::to_string(difference.loader_count) + " time(s) by the loader and written " +
                         std::to_string(difference.file_count) + " time(s)";
      if (!difference.key.empty()) {
        text += ", probably after key '" + difference.key + "' at line " + std::to_string(difference.line);
      }
      moved.push_back(std::move(text));
    }
  }
  std::vector<std::string> shifted;
  for (const auto & key : core::RetentionPolicy::parse(read_retention_overrides()).shifted_keys) {
    shifted.push_back(kRetentionParamPrefix + key);
  }
  if (moved.empty() && shifted.empty()) {
    return;
  }

  std::string message;
  if (!moved.empty()) {
    message +=
        "The ROS YAML loader read a parameters file differently from what it says, so no parameter can be "
        "trusted. " +
        join(moved, "; ") + ". ";
  }
  if (!shifted.empty()) {
    message += "Retention parameters with too many key segments: " + join(shifted, ", ") + ". ";
  }
  message +=
      "Configure a dotted fault code through a pattern whose match escapes the dot, for example "
      "patterns.<label>.match: 'GNSS\\.FIX_LOST'.";
  throw std::runtime_error(message);
}

core::FlatParams FaultManagerNode::read_retention_overrides() {
  core::FlatParams flat;
  const std::string prefix = kRetentionParamPrefix;
  for (const auto & [name, value] : get_node_parameters_interface()->get_parameter_overrides()) {
    if (name.compare(0, prefix.size(), prefix) == 0 && value.get_type() != rclcpp::PARAMETER_NOT_SET) {
      flat[name.substr(prefix.size())] = to_param_value(value);
    }
  }
  return flat;
}

void FaultManagerNode::warn_on_unused_overrides() {
  std::vector<std::string> unused;
  for (const auto & entry : get_node_parameters_interface()->get_parameter_overrides()) {
    if (!has_parameter(entry.first) && entry.first != kStoragePathParam) {
      unused.push_back(entry.first);
    }
  }
  if (!unused.empty()) {
    RCLCPP_WARN(get_logger(), "Parameter overrides not used by any declaration, ignored: %s",
                join(unused, ", ").c_str());
  }
}

bool FaultManagerNode::report_own_fault(const char * fault_code, const std::string & description) {
  fd::FaultReport report;
  report.fault_code = fault_code;
  report.kind = fd::ReportKind::kFailed;
  report.severity = fd::severity::kCritical;
  report.description = description;
  report.source_id = get_fully_qualified_name();
  const bool accepted = core_->report(report).accepted;
  arm_announce_timer();
  return accepted;
}

bool FaultManagerNode::ensure_own_fault(const char * fault_code, const std::string & description) {
  const auto detail = core_->get(fault_code);
  if (detail.success) {
    return detail.fault.status == fd::fault_status::kConfirmed || report_own_fault(fault_code, description);
  }
  return detail.not_found && report_own_fault(fault_code, description);
}

bool FaultManagerNode::clear_own_fault(const char * fault_code) {
  const auto detail = core_->get(fault_code);
  if (!detail.success) {
    return detail.not_found;
  }
  if (detail.fault.status == fd::fault_status::kCleared) {
    return true;
  }
  const auto outcome = core_->clear(fault_code, true);
  arm_announce_timer();
  return outcome.success || outcome.not_found;
}

bool FaultManagerNode::clear_covers(const char * own_code, const std::string & code,
                                    const std::vector<std::string> & auto_cleared) {
  return code == own_code || std::find(auto_cleared.begin(), auto_cleared.end(), own_code) != auto_cleared.end();
}

void FaultManagerNode::retention_config_fault_cleared(std::chrono::steady_clock::time_point cleared_at) {
  retention_candidates_.clear();
  retention_reraise_ = false;
  retention_cleared_at_ = std::max(retention_cleared_at_, cleared_at);
}

void FaultManagerNode::storage_fault_cleared() {
  if (storage_fault_action_ == StorageFaultAction::kReport) {
    storage_fault_action_ = StorageFaultAction::kNone;
  }
}

bool FaultManagerNode::storage_fault_step() {
  bool done = true;
  if (storage_fault_action_ == StorageFaultAction::kReport) {
    done = report_own_fault(kStorageUnavailableFaultCode, storage_fault_description_);
  } else if (storage_fault_action_ == StorageFaultAction::kClear) {
    done = clear_own_fault(kStorageUnavailableFaultCode);
  }
  if (done) {
    storage_fault_action_ = StorageFaultAction::kNone;
  }
  return done;
}

bool FaultManagerNode::retention_pass() {
  // A queued clear of the own fault drops what this pass would act on, so the queue is decided first.
  if (core_->announce_queued_writes()) {
    RCLCPP_DEBUG(get_logger(), "Retention config fault pass: writes still queued, retrying");
    return true;
  }
  RCLCPP_DEBUG(get_logger(), "Retention config fault pass: startup=%d candidates=%zu",
               static_cast<int>(retention_startup_pending_), retention_candidates_.size());
  bool again = false;
  if (retention_startup_pending_) {
    retention_startup_pending_ =
        !(retention_degraded_ ? report_own_fault(kRetentionConfigFaultCode, retention_fault_description_)
                              : clear_own_fault(kRetentionConfigFaultCode));
    again = retention_startup_pending_;
  }
  for (auto it = retention_candidates_.begin(); it != retention_candidates_.end();) {
    const auto detail = core_->get(*it);
    if (!detail.success && !detail.not_found) {
      again = true;  // Unreadable: look again on the next pass.
      ++it;
      continue;
    }
    retention_reraise_ = retention_reraise_ || (detail.success && detail.fault.status == fd::fault_status::kConfirmed);
    it = retention_candidates_.erase(it);
  }
  if (retention_reraise_) {
    retention_reraise_ = !ensure_own_fault(kRetentionConfigFaultCode, retention_fault_description_);
    again = again || retention_reraise_;
  }
  // The shared storage check reconciles publication and releases each recovered path.
  const bool publication_retry = publication_retry_requested_.exchange(false);
  if (publication_retry) {
    storage_check_pending_ = true;
  }
  const bool was_displaced = displaced_recheck_pending_;
  const bool checked_storage = storage_check_pending_;
  if (checked_storage) {
    retry_rosbag_storage_check();
    again = again || storage_check_pending_ || publication_retry_requested_.load();
  }
  if (!checked_storage && displaced_recheck_pending_) {
    run_rosbag_storage_check(false);
  }
  if (was_displaced && !displaced_recheck_pending_ && !storage_unavailable_ && !storage_check_pending_) {
    post_retention_reapply();
    // The timer may otherwise stop as soon as the original identity returns,
    // leaving an expired recording protected until another policy event.
    retention_worker_->post("displaced return retention", [this]() {
      const auto state = rosbag_retention_->policy_state();
      if (state->policy && state->policy->sweeps()) {
        sweep_expired_recordings();
      }
    });
  }
  again = again || displaced_recheck_pending_;
  if (release_pending_) {
    const auto removed = forget_missing_and_release();
    again = !removed || again;
  }
  if (marker_retry_) {
    marker_retry_ = !write_store_marker(marker_retry_id_);
    again = again || marker_retry_;
  }
  if (storage_fault_action_ != StorageFaultAction::kNone) {
    again = !storage_fault_step() || again;
  }
  RCLCPP_DEBUG(get_logger(), "Retention config fault pass: %s", again ? "retrying" : "nothing pending");
  return again;
}

void FaultManagerNode::arm_retention_timer() {
  std::lock_guard<std::mutex> lock(retention_timer_mutex_);
  if (retention_timer_ && retention_timer_->is_canceled()) {
    retention_timer_->reset();
    RCLCPP_DEBUG(get_logger(), "Retention config fault timer armed");
  }
}

void FaultManagerNode::check_rosbag_storage_at_startup() {
  rosbag_storage_path_ = config_.snapshots_rosbag_storage_path;
  if (!config_.snapshots_rosbag_enabled) {
    // Not declared with capture off: the override still names where the recordings were written.
    const auto & overrides = get_node_parameters_interface()->get_parameter_overrides();
    const auto path = overrides.find(kStoragePathParam);
    if (path != overrides.end() && path->second.get_type() == rclcpp::PARAMETER_STRING) {
      rosbag_storage_path_ = path->second.get<std::string>();
    }
  }
  if (config_.snapshots_rosbag_enabled) {
    // Installed before capture starts.
    rosbag_retention_->set_store_hook([this](const std::vector<RosbagFileInfo> & stored) {
      {
        std::lock_guard<std::mutex> lock(stored_before_check_mutex_);
        if (!storage_check_ran_) {
          for (const auto & row : stored) {
            stored_before_check_.emplace(row.file_path, row.created_at_ns);
          }
        }
      }
      // The first writer may have opened on a volume which vanished before
      // this hook ran. A later bag on the bare mount point must not claim the
      // missing volume's marker while that first capture is still unresolved.
      if (store_marker_pending_.load() && !retention_worker_->has_displaced_capture(rosbag_storage_path_, true) &&
          std::any_of(stored.begin(), stored.end(), [this](const RosbagFileInfo & row) {
            return retention_worker_->matches_remembered_directory(row.file_path);
          })) {
        if (store_marker_pending_.exchange(false)) {
          write_store_marker(pending_store_id_);
        }
      }
    });
  }
  const bool checked = run_rosbag_storage_check(true);
  // Captures made while an older store is absent belong to the bare mount
  // point. Its eventual replacement by the original disk must not hold that
  // disk's recovery behind a displaced-capture guard.
  retention_worker_->set_capture_root_authoritative(checked && !storage_unavailable_);
  if (checked) {
    storage_check_finished();
  } else {
    storage_check_pending_ = true;
    rosbag_retention_->protect_all_recordings();
  }
}

void FaultManagerNode::storage_check_finished() {
  std::lock_guard<std::mutex> lock(stored_before_check_mutex_);
  storage_check_ran_ = true;
  stored_before_check_.clear();
}

void FaultManagerNode::retry_rosbag_storage_check() {
  // Marker detection does not need the database. A locked database can keep
  // the inventory retry busy while the original volume has already returned.
  if (storage_unavailable_) {
    recheck_store_marker();
  }
  if (!storage_check_pending_ || !run_rosbag_storage_check(false)) {
    return;
  }
  retention_worker_->set_capture_root_authoritative(!storage_unavailable_);
  storage_check_finished();
  storage_check_pending_ = false;
  RCLCPP_INFO(get_logger(), "Rosbag storage check ran: the storage answers again");
  post_retention_reapply();
  // The pass reports or clears ROSBAG_STORAGE_UNAVAILABLE as the check decided.
  arm_retention_timer();
}

void FaultManagerNode::recover_legacy_rosbag_on_request() {
  if (!storage_unavailable_ || !unavailable_store_id_new_ || unavailable_paths_.empty()) {
    return;
  }
  std::vector<RosbagFileInfo> rows;
  try {
    rows = storage_->get_all_rosbag_files();
  } catch (const std::exception &) {
    return;  // A read service reports its own database failure.
  }
  std::set<std::string> examined;
  for (const auto & row : rows) {
    const auto & path = row.file_path;
    if (!row.publication_verified || unavailable_paths_.count(path) == 0 || !examined.insert(path).second) {
      continue;  // Pending and later-created paths cannot prove that the old store returned.
    }
    std::string error;
    if (look_up_directory(path, error) == DirectoryLookup::kFound &&
        (row.directory_identity.empty() ||
         RetentionWorker::live_directory_matches(path, row.directory_identity) == true)) {
      // The ordinary return transition binds the legacy directory before a
      // service filters it, retries a failed marker write and keeps a refused
      // fault clear pending.
      recorded_directory_found(path);
      return;
    }
  }
}

bool FaultManagerNode::recover_unstored_recordings() {
  std::error_code root_error;
  auto root = rosbag_storage_path_.empty() ? std::filesystem::temp_directory_path(root_error)
                                           : std::filesystem::path(rosbag_storage_path_);
  if (!root_error) {
    root = std::filesystem::absolute(root, root_error);
  }
  return !root_error && retention_worker_->recover_unstored(root.string());
}

bool FaultManagerNode::reconcile_unverified_rosbags(const std::vector<RosbagFileInfo> & loaded_rows) {
  try {
    std::set<std::string> paths;
    for (const auto & row : loaded_rows) {
      if (row.publication_verified || !paths.insert(row.file_path).second) {
        continue;
      }
      if (row.directory_identity.empty()) {
        RCLCPP_WARN(get_logger(), "Rosbag '%s' has no identity for publication recovery", row.file_path.c_str());
        publication_retry_requested_.store(true);
        continue;
      }
      std::string error;
      const auto lookup = look_up_directory(row.file_path, error);
      if (lookup == DirectoryLookup::kFailed || lookup == DirectoryLookup::kMissing) {
        // A missing volume can still return with the writer's directory.
        publication_retry_requested_.store(true);
        continue;
      }
      const auto matches = RetentionWorker::live_directory_matches(row.file_path, row.directory_identity);
      if (!matches) {
        publication_retry_requested_.store(true);
        continue;
      }
      bool verification_attempted = false;
      try {
        if (*matches) {
          verification_attempted = true;
          if (!storage_->verify_rosbag_publication(row.file_path, row.directory_identity)) {
            publication_retry_requested_.store(true);
          } else {
            publication_floor_pending_.emplace(row.recording_id, row.created_at_ns, row.file_path);
          }
        } else {
          auto quarantine = rosbag_retention_->quarantine_displaced(row.file_path);
          retention_worker_->post_removals("publication recovery", std::move(quarantine.unlink_paths));
        }
      } catch (const std::exception & e) {
        if (verification_attempted) {
          std::lock_guard<std::mutex> lock(publication_floor_uncertain_mutex_);
          publication_floor_uncertain_.emplace(row.recording_id, row.created_at_ns, row.file_path);
        }
        RCLCPP_WARN(get_logger(), "Rosbag '%s' publication recovery will retry: %s", row.file_path.c_str(), e.what());
        publication_retry_requested_.store(true);
      }
    }
    return true;
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "Rosbag publication recovery will retry: %s", e.what());
    return false;
  }
}

void FaultManagerNode::post_publication_floor_passes() {
  if (!rosbag_capture_) {
    return;
  }
  auto capture = rosbag_capture_;
  for (const auto & [recording_id, created_at_ns, path] : publication_floor_pending_) {
    retention_worker_->post("publication recovery floor", [capture, recording_id, created_at_ns, path]() {
      capture->run_floor_pass(recording_id, created_at_ns, path);
    });
  }
  publication_floor_pending_.clear();
}

bool FaultManagerNode::run_rosbag_storage_check(bool first) {
  if (!rosbag_capture_) {
    return run_rosbag_storage_check_idle(first);
  }
  bool result = false;
  if (!rosbag_capture_->with_publication_idle([&]() {
        result = run_rosbag_storage_check_idle(first);
      })) {
    publication_retry_requested_.store(true);
    arm_retention_timer();
    return false;
  }
  return result;
}

bool FaultManagerNode::run_rosbag_storage_check_idle(bool first) {
  const bool journals_recovered = recover_unstored_recordings();
  if (!journals_recovered) {
    if (first) {
      RCLCPP_WARN(get_logger(), "Rosbag storage check waits for an unstored recording journal to recover");
    }
    // Still inspect the inventory and marker. An unreadable storage root must
    // report ROSBAG_STORAGE_UNAVAILABLE while removal remains protected.
  }
  std::vector<RosbagFileInfo> rows;
  std::optional<std::string> store_id;
  std::vector<RosbagFileInfo> pending;
  try {
    const auto read_inventory = [&]() {
      auto inventory = storage_->rosbag_inventory();
      rows = std::move(inventory.live);
      pending = std::move(inventory.pending);
      store_id = storage_->get_rosbag_store_id();
    };
    read_inventory();
    const bool has_unverified = std::any_of(rows.begin(), rows.end(), [](const RosbagFileInfo & row) {
      return !row.publication_verified;
    });
    bool has_uncertain_floor = false;
    {
      std::lock_guard<std::mutex> lock(publication_floor_uncertain_mutex_);
      has_uncertain_floor = !publication_floor_uncertain_.empty();
    }
    if (has_unverified || has_uncertain_floor) {
      bool reconciled = true;
      const auto reconcile = [&]() {
        // The earlier inventory may have been read just before the store
        // verified its own row. Re-read under publication ownership.
        read_inventory();
        reconciled = reconcile_unverified_rosbags(rows);
        read_inventory();
        std::lock_guard<std::mutex> lock(publication_floor_uncertain_mutex_);
        for (auto it = publication_floor_uncertain_.begin(); it != publication_floor_uncertain_.end();) {
          const auto & [recording_id, created_at_ns, path] = *it;
          const auto live = std::find_if(rows.begin(), rows.end(), [&](const RosbagFileInfo & row) {
            return row.recording_id == recording_id && row.created_at_ns == created_at_ns && row.file_path == path;
          });
          if (live == rows.end()) {
            it = publication_floor_uncertain_.erase(it);
          } else if (live->publication_verified) {
            publication_floor_pending_.insert(*it);
            it = publication_floor_uncertain_.erase(it);
          } else {
            ++it;
          }
        }
        if (!publication_floor_uncertain_.empty()) {
          publication_retry_requested_.store(true);
        }
      };
      reconcile();
      if (!reconciled) {
        publication_retry_requested_.store(true);
      }
    }
  } catch (const std::exception & e) {
    if (first) {
      RCLCPP_WARN(get_logger(),
                  "Rosbag storage check skipped: the rosbag rows could not be read: %s; no row is removed until it "
                  "runs once the storage answers",
                  e.what());
    } else {
      RCLCPP_DEBUG(get_logger(), "Rosbag storage check still pending: %s", e.what());
    }
    return false;
  }
  std::map<std::string, std::string> pending_progress;
  for (const auto & row : pending) {
    pending_progress.emplace(row.file_path,
                             row.removal_progress.empty() ? row.directory_identity : row.removal_progress);
  }
  std::set<std::string> live_paths;
  std::set<std::string> unverified_paths;
  std::map<std::string, std::string> live_identity_by_path;
  std::vector<core::FreedRecording> startup_removals;
  {
    // Read after the rows: the hook records a recording before its rows are written. A recording stored while the
    // check was pending says nothing about the store found at startup.
    std::lock_guard<std::mutex> lock(stored_before_check_mutex_);
    const auto captured_here = [this](const RosbagFileInfo & row) {
      return stored_before_check_.count({row.file_path, row.created_at_ns}) != 0;
    };
    rows.erase(std::remove_if(rows.begin(), rows.end(), captured_here), rows.end());
    for (const auto & row : rows) {
      live_paths.insert(row.file_path);
      if (!row.publication_verified) {
        unverified_paths.insert(row.file_path);
      }
      if (!row.directory_identity.empty()) {
        live_identity_by_path.emplace(row.file_path, row.directory_identity);
      }
    }
    std::set<std::string> paths;
    for (const auto & row : pending) {
      // The exact path and creation time identify a row staged by this process.
      // Its own worker already owns the removal, even before progress is saved.
      // An older same-path pending row still has its original creation time.
      if (!captured_here(row) && paths.insert(row.file_path).second) {
        startup_removals.push_back({row.file_path, row.recording_id, core::RemovalReason::kRetry,
                                    row.removal_progress.empty() ? row.directory_identity : row.removal_progress});
        rows.push_back(row);
      }
    }
  }
  // Each retry is a fresh inventory snapshot, even when journal recovery is
  // still blocked. Retaining the previous list grows it on every timer tick.
  startup_removals_ = std::move(startup_removals);
  // Distinct paths can share a recording basename after a storage-path move.
  std::map<std::string, std::string> directories;
  for (const auto & row : rows) {
    directories.emplace(row.file_path, row.recording_id);
  }
  size_t found = 0;
  size_t in_path = 0;        // recordings whose directory is in storage_path, found or not
  size_t found_in_path = 0;  // found directly in storage_path
  std::set<std::string> found_paths;
  std::set<std::string> found_live_paths;
  std::unordered_set<std::string> displaced_live_paths;
  std::unordered_set<std::string> outside_quota_live;
  std::unordered_set<std::string> unverified_held_paths;
  std::vector<std::string> missing;         // paths proven gone
  std::vector<std::string> not_found;       // paths gone or not looked up
  std::vector<std::string> not_found_live;  // only live rows need retention protection
  std::string first_failure;
  const auto storage_dir = std::filesystem::path(rosbag_storage_path_).lexically_normal() / "";
  for (const auto & [path, recording_id] : directories) {
    const bool is_in_path = std::filesystem::path(path).lexically_normal().parent_path() / "" == storage_dir;
    in_path += is_in_path ? 1 : 0;
    std::string error;
    const auto lookup = look_up_directory(path, error);
    if (unverified_paths.count(path) != 0) {
      // Missing or unreadable unverified rows remain charged and hidden, but
      // must not hold up the whole store's inventory or other eligible bags.
      // Reconciliation has already tried the found case above.
      not_found.push_back(path);
      const auto identity = live_identity_by_path.find(path);
      const bool visible = lookup == DirectoryLookup::kFound && identity != live_identity_by_path.end() &&
                           RetentionWorker::live_directory_matches(path, identity->second) == true;
      // Publication keeps this row out of service responses by its own flag.
      // A visible, bound directory still obeys clear, heal, cap and age rules.
      if (!visible) {
        not_found_live.push_back(path);
        unverified_held_paths.insert(path);
        if (lookup == DirectoryLookup::kMissing) {
          outside_quota_live.insert(path);
        }
      }
      continue;
    }
    const auto live_identity = live_identity_by_path.find(path);
    if (lookup == DirectoryLookup::kFound && live_identity != live_identity_by_path.end() &&
        RetentionWorker::live_directory_matches(path, live_identity->second) != true) {
      displaced_live_paths.insert(path);
      not_found.push_back(path);
      not_found_live.push_back(path);
      outside_quota_live.insert(path);
      if (first_failure.empty()) {
        first_failure = "'" + path + "': directory identity changed";
      }
      continue;
    }
    const auto pending_row = pending_progress.find(path);
    const bool trusted_pending =
        pending_row != pending_progress.end() && RetentionWorker::pending_directory_found(path, pending_row->second);
    if ((lookup == DirectoryLookup::kFound || trusted_pending) && (live_paths.count(path) != 0 || trusted_pending)) {
      ++found;
      found_in_path += is_in_path ? 1 : 0;
      found_paths.insert(path);
      if (live_paths.count(path) != 0) {
        found_live_paths.insert(path);
      }
      continue;
    }
    not_found.push_back(path);
    if (live_paths.count(path) != 0) {
      not_found_live.push_back(path);
      if (lookup == DirectoryLookup::kMissing) {
        outside_quota_live.insert(path);
      }
    }
    if (lookup == DirectoryLookup::kMissing || lookup == DirectoryLookup::kFound) {
      missing.push_back(path);
    } else if (first_failure.empty()) {
      first_failure.append("'").append(path).append("': ").append(error);
    }
  }
  if (!first_failure.empty()) {
    RCLCPP_WARN(get_logger(), "%zu recorded rosbag directories could not be looked up and are kept, first %s",
                not_found.size() - missing.size(), first_failure.c_str());
  }
  // A found live bag may still be cleared while another store is unavailable.
  // Capture its identity before the unavailable branch returns; pending rows
  // contribute to the availability check but never claim a live identity.
  for (const auto & path : found_live_paths) {
    retention_worker_->remember_directory(path);
  }
  // A store from before the marker with rows and no recorded directory gets a store id now, and only its marker
  // makes the storage available: the path can be a bare mount point on any filesystem, a container bind mount too.
  bool id_saved_now = storage_unavailable_ && unavailable_store_id_new_ && unavailable_store_id_ == store_id;
  if (!rosbag_storage_path_.empty() && !store_id && !rows.empty() && found == 0) {
    const auto id = new_store_id();
    try {
      storage_->set_rosbag_store_id(id);
      store_id = id;
      id_saved_now = true;
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Rosbag store id %s not saved: %s; the next start looks for a recorded directory again",
                  id.c_str(), e.what());
    }
  }
  // An empty storage_path writes to the system temp directory, which a reboot usually empties: it has no marker,
  // and a missing directory there is gone.
  const bool marked = !rosbag_storage_path_.empty() && store_id.has_value();
  std::string marker_error;
  const auto marker = marked ? look_up_directory(store_marker_path(rosbag_storage_path_, *store_id), marker_error)
                             : DirectoryLookup::kMissing;
  const bool marker_found = marked && marker == DirectoryLookup::kFound;
  const auto others = marked && marker == DirectoryLookup::kMissing ? other_store_ids(rosbag_storage_path_, *store_id)
                                                                    : std::vector<std::string>{};
  // With a saved id only the marker counts; a store from before the marker counts a found directory. Found
  // directories and no row in storage_path mean storage_path moved: the recordings are served where they are.
  const bool path_moved = !rosbag_storage_path_.empty() && found > 0 && in_path == 0;
  const bool original_found = std::any_of(found_paths.begin(), found_paths.end(), [this](const std::string & path) {
    return unavailable_paths_.count(path) != 0;
  });
  const bool original_found_in_path =
      std::any_of(found_paths.begin(), found_paths.end(), [this, &storage_dir](const std::string & path) {
        return unavailable_paths_.count(path) != 0 &&
               std::filesystem::path(path).lexically_normal().parent_path() / "" == storage_dir;
      });
  const bool available = rows.empty() || rosbag_storage_path_.empty() || path_moved ||
                         (marked ? (marker_found || (id_saved_now && original_found)) : found > 0);
  const char * marker_state = !marked                              ? "unchecked"
                              : marker_found                       ? "match"
                              : marker == DirectoryLookup::kFailed ? "unreadable"
                              : others.empty()                     ? "missing"
                                                                   : "other";
  RCLCPP_DEBUG(get_logger(), "rosbag storage check: rows=%zu recordings=%zu missing=%zu available=%s marker=%s",
               rows.size(), directories.size(), missing.size(), available ? "true" : "false", marker_state);
  if (path_moved && marked && !marker_found) {
    RCLCPP_INFO(get_logger(),
                "Rosbag storage path '%s' holds no recording, and %zu recorded directories are found elsewhere: "
                "storage_path moved, and they are served where they are",
                rosbag_storage_path_.c_str(), found);
  }
  if (!available) {
    displaced_recheck_pending_ = false;
    const bool was_unavailable = storage_unavailable_;
    const auto previous_description = storage_fault_description_;
    storage_unavailable_ = true;
    unavailable_store_id_ = store_id;
    unavailable_store_id_new_ = id_saved_now;
    // A recording stored later is written under the path as it is and proves nothing.
    if (!was_unavailable) {
      unavailable_paths_.clear();
      unavailable_paths_.insert(not_found.begin(), not_found.end());
    }
    // Pending bags use their saved directory identity to decide hidden quota.
    // Protecting them as live rows would exempt a visible, unbound pending bag.
    std::unordered_set<std::string> held(not_found_live.begin(), not_found_live.end());
    // On a bare replacement mount, a newly visible unverified bag cannot
    // displace charged history whose original volume is still absent.
    held.insert(unverified_paths.begin(), unverified_paths.end());
    rosbag_retention_->protect_paths(std::move(held), std::move(outside_quota_live));
    post_publication_floor_passes();
    std::string reason = "no directory of its recordings exists";
    if (store_id) {
      reason = std::string(id_saved_now ? "no directory of its recordings exists and its store marker "
                                        : "its store marker ") +
               store_marker_name(*store_id);
      if (marker == DirectoryLookup::kFailed) {
        reason += " cannot be looked up (" + marker_error + ")";
      } else {
        reason += " is missing";
        if (!others.empty()) {
          reason += " (the path holds the marker of store " + others.front() + ")";
        }
      }
    }
    storage_fault_description_ = "Rosbag storage path '" + rosbag_storage_path_ + "' is unavailable: " + reason + "; " +
                                 std::to_string(rows.size()) + " stored rosbag rows are kept";
    std::string advice =
        "No row is removed until a later check finds a recorded directory; check that the "
        "disk is mounted.";
    if (id_saved_now) {
      advice =
          "No row is removed until a later check finds a recorded directory or that marker; check that "
          "the disk is mounted, or create the marker to take the disk as it is: touch " +
          store_marker_path(rosbag_storage_path_, *store_id);
    } else if (store_id) {
      advice =
          "No row is removed until a later check finds that marker; check that the disk is mounted, or "
          "create the marker to take a replaced disk or a storage_path whose old recordings are gone.";
    }
    if (!was_unavailable || previous_description != storage_fault_description_) {
      RCLCPP_ERROR(get_logger(), "%s. %s", storage_fault_description_.c_str(), advice.c_str());
    }
    storage_fault_action_ = StorageFaultAction::kReport;
    const bool pending_only = live_paths.empty() && !pending.empty();
    // A missing marker with no displaced old directory gives no evidence that
    // this visible pending bag belongs to a separately available store. Keep
    // its charge until the marker returns. A bare mount with missing old
    // recordings can still retry its own independently bound pending bags.
    const size_t resumed = unavailable_paths_.empty() ? 0 : resume_found_pending_removals();
    // The worker can remove the directory between this inventory and the
    // next check, before its pending row is finalized. Keep the timer armed
    // until a later inventory sees that completion and clears the old fault.
    returned_pending_check_ = returned_pending_check_ || (pending_only && resumed != 0);
    // A failed lookup can recover when search permission returns, without a
    // client request. A genuinely missing marker instead identifies a disk
    // that is still absent; leave its normal lookup-triggered recovery intact.
    const bool lookup_failed = marker == DirectoryLookup::kFailed || !first_failure.empty();
    return journals_recovered && !lookup_failed && !(pending_only && returned_pending_check_);
  }
  if (!journals_recovered) {
    // An unresolved unstored journal blocks capture admission, but it does not
    // own an independently bound pending removal on the available volume.
    resume_found_pending_removals();
    return false;
  }
  // A successful retry must leave no stale unavailable state for the first
  // GetRosbag/ListRosbags lookup after the root returns.
  storage_unavailable_ = false;
  returned_pending_check_ = false;
  unavailable_store_id_.reset();
  unavailable_store_id_new_ = false;
  unavailable_paths_.clear();
  // Clears the fault of an earlier start that found no directory.
  storage_fault_action_ = StorageFaultAction::kClear;
  // Ends the protection of every recording a pending check held.
  rosbag_retention_->set_hidden_removals(RetentionWorker::hidden_removals(pending));
  std::unordered_set<std::string> protected_paths = std::move(unverified_held_paths);
  protected_paths.insert(displaced_live_paths.begin(), displaced_live_paths.end());
  rosbag_retention_->protect_paths(std::move(protected_paths), {});
  post_publication_floor_passes();
  displaced_recheck_pending_ = !displaced_live_paths.empty();
  forget_recordings(missing);
  retention_worker_->post_removals("resume", std::move(startup_removals_));
  if (rosbag_storage_path_.empty() || marker_found) {
    return true;
  }
  std::error_code ec;
  if ((id_saved_now ? original_found_in_path : found_in_path) &&
      std::filesystem::is_directory(rosbag_storage_path_, ec)) {
    // A recorded directory in the path shows the disk is at the path.
    write_store_marker(store_id);
  } else if (config_.snapshots_rosbag_enabled) {
    // The path can be a bare mount point: the first recording stored writes the marker next to it.
    pending_store_id_ = store_id;
    store_marker_pending_ = true;
  }
  return true;
}

bool FaultManagerNode::write_store_marker(const std::optional<std::string> & store_id) {
  const std::string id = store_id ? *store_id : new_store_id();
  const auto error = create_store_marker(rosbag_storage_path_, id);
  if (!error.empty()) {
    RCLCPP_WARN(get_logger(), "Rosbag store marker %s not created in '%s': %s", store_marker_name(id).c_str(),
                rosbag_storage_path_.c_str(), error.c_str());
    return false;
  }
  if (!store_id) {
    // Saved after the marker exists: an id saved without its marker would make the next start unavailable.
    try {
      storage_->set_rosbag_store_id(id);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Rosbag store id %s not saved: %s; the next start writes a new marker", id.c_str(),
                  e.what());
      return false;
    }
  }
  RCLCPP_INFO(get_logger(), "Rosbag store marker %s written in '%s'", store_marker_name(id).c_str(),
              rosbag_storage_path_.c_str());
  return true;
}

void FaultManagerNode::recheck_store_marker() {
  if (!storage_unavailable_) {
    return;
  }
  std::string error;
  // A pending directory proves only its own removal target, not that live
  // recordings from an older store are available on this filesystem.
  if (!unavailable_paths_.empty()) {
    resume_found_pending_removals();
  }
  if (!unavailable_store_id_) {
    return;
  }
  const auto name = store_marker_name(*unavailable_store_id_);
  if (look_up_directory(store_marker_path(rosbag_storage_path_, *unavailable_store_id_), error) ==
      DirectoryLookup::kFound) {
    storage_found_again("its store marker " + name + " was found");
  }
}

size_t FaultManagerNode::resume_found_pending_removals() {
  std::vector<core::FreedRecording> resumed;
  for (auto it = startup_removals_.begin(); it != startup_removals_.end();) {
    if (!RetentionWorker::pending_directory_found(it->path, it->removal_progress)) {
      ++it;
      continue;
    }
    resumed.push_back(std::move(*it));
    it = startup_removals_.erase(it);
  }
  const size_t count = resumed.size();
  if (count != 0) {
    retention_worker_->post_removals("resume", std::move(resumed));
    storage_check_pending_ = true;
    arm_retention_timer();
  }
  return count;
}

void FaultManagerNode::recorded_directory_found(const std::string & path) {
  if (!storage_unavailable_ || unavailable_paths_.count(path) == 0) {
    return;
  }
  if (unavailable_store_id_ && !unavailable_store_id_new_) {
    // An established store still requires its marker. Bound pending rows
    // authorize only their own cleanup and never release unrelated live rows.
    return;
  }
  const auto store_id = unavailable_store_id_;
  // Before the clear of the own fault: a clear the storage refuses must not lose the marker, which needs no database
  // when the id is saved.
  if (!write_store_marker(store_id)) {
    marker_retry_id_ = store_id;
    marker_retry_ = true;
  }
  storage_found_again("the directory of recording '" + path + "' was found");
}

void FaultManagerNode::storage_found_again(const std::string & reason) {
  storage_unavailable_ = false;
  returned_pending_check_ = false;
  unavailable_store_id_.reset();
  unavailable_store_id_new_ = false;
  unavailable_paths_.clear();
  // The mount hides the recordings written onto the bare mount point: their rows must not cost quota.
  release_pending_ = true;
  // The volume is available even if a database lock delays stale-row cleanup.
  // Keep the rows protected through release_pending_, but clear the availability fault.
  storage_fault_action_ = StorageFaultAction::kClear;
  const auto removed = forget_missing_and_release();
  if (removed) {
    RCLCPP_INFO(get_logger(),
                "Rosbag storage path '%s' is available again: %s; the rows of %zu recordings whose directories are "
                "missing are removed",
                rosbag_storage_path_.c_str(), reason.c_str(), *removed);
  } else {
    RCLCPP_INFO(get_logger(),
                "Rosbag storage path '%s' is available again: %s; its recordings stay protected until the rows of "
                "the missing directories are removed",
                rosbag_storage_path_.c_str(), reason.c_str());
  }
  arm_retention_timer();
  if (storage_fault_action_ != StorageFaultAction::kNone) {
    // Keep the timer armed, and let a refused clear fail the current request.
    storage_fault_step();
  }
}

std::optional<size_t> FaultManagerNode::forget_missing_and_release() {
  if (!release_pending_) {
    return 0;
  }
  // The writer holds publication ownership from its unverified insert through
  // verification. Releasing a returned volume in that interval would leave
  // the new row protected after the writer finishes.
  if (rosbag_capture_) {
    std::optional<size_t> result;
    if (!rosbag_capture_->with_publication_idle([&]() {
          result = forget_missing_and_release_idle();
        })) {
      publication_retry_requested_.store(true);
      arm_retention_timer();
      return std::nullopt;
    }
    return result;
  }
  return forget_missing_and_release_idle();
}

std::optional<size_t> FaultManagerNode::forget_missing_and_release_idle() {
  // A returned volume can bring journals that were invisible at startup.
  // Charge them before releasing storage protection or applying retention.
  if (!recover_unstored_recordings()) {
    RCLCPP_WARN(get_logger(), "Rosbag storage release waits for an unstored recording journal to recover");
    resume_found_pending_removals();
    arm_retention_timer();
    return std::nullopt;
  }
  std::vector<RosbagFileInfo> rows;
  try {
    auto inventory = storage_->rosbag_inventory();
    rosbag_retention_->set_hidden_removals(RetentionWorker::hidden_removals(inventory.pending));
    rows = std::move(inventory.live);
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(),
                "Failed to read the rosbag rows; the recordings stay protected and the rows of missing directories "
                "wait for the next lookup: %s",
                e.what());
    arm_retention_timer();
    return std::nullopt;
  }
  // Looked up outside the retention mutex.
  std::set<std::string> looked_up;
  std::vector<std::string> missing;
  std::unordered_set<std::string> displaced;
  for (const auto & row : rows) {
    if (!row.publication_verified) {
      continue;
    }
    std::string error;
    if (looked_up.insert(row.file_path).second) {
      const auto lookup = look_up_directory(row.file_path, error);
      if (lookup == DirectoryLookup::kMissing) {
        missing.push_back(row.file_path);
      } else if (lookup == DirectoryLookup::kFound) {
        const auto matches = row.directory_identity.empty()
                                 ? std::optional<bool>(true)
                                 : RetentionWorker::live_directory_matches(row.file_path, row.directory_identity);
        if (matches == true) {
          retention_worker_->remember_directory(row.file_path);
        } else {
          displaced.insert(row.file_path);
        }
      } else {
        displaced.insert(row.file_path);
      }
    }
  }
  try {
    auto removal = rosbag_retention_->forget_paths_and_release(missing, displaced);
    retention_worker_->post_removals("forget", std::move(removal.unlink_paths));
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(),
                "Failed to remove the rows of %zu recordings whose directories are missing; the recordings stay "
                "protected until the next lookup: %s",
                missing.size(), e.what());
    arm_retention_timer();
    return std::nullopt;
  }
  retention_worker_->post_removals("resume", std::move(startup_removals_));
  release_pending_ = false;
  displaced_recheck_pending_ = !displaced.empty();
  if (displaced_recheck_pending_) {
    arm_retention_timer();
  }
  post_retention_reapply();
  return missing.size();
}

void FaultManagerNode::forget_recordings(const std::vector<std::string> & paths) {
  for (const auto & path : paths) {
    const auto recording_id = std::filesystem::path(path).filename().string();
    try {
      auto removal = rosbag_retention_->forget_path(path);
      retention_worker_->post_removals("forget", std::move(removal.unlink_paths));
    } catch (const RosbagCommitInDoubt & e) {
      RCLCPP_WARN(get_logger(), "Stale rows of recording '%s' at '%s' may still be stored: %s", recording_id.c_str(),
                  path.c_str(), e.what());
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Failed to remove the stale rows of recording '%s' at '%s': %s", recording_id.c_str(),
                  path.c_str(), e.what());
    }
  }
}

bool FaultManagerNode::sweep_expired_recordings() {
  // The line carries the time the pass decided with, not the time it logged.
  const int64_t now_ns = wall_clock_.now_ns();
  auto outcome = rosbag_retention_->sweep_expired(now_ns);
  for (const auto & recording : outcome.unlink_paths) {
    retention_worker_->remove_recording(recording);
  }
  RCLCPP_DEBUG(get_logger(), "retention sweep: now=%" PRId64 " removed=%zu", now_ns, outcome.removed_links);
  return !outcome.failed;
}

void FaultManagerNode::on_confirmed(const std::string & fault_code,
                                    std::chrono::steady_clock::time_point committed_at) {
  if (!retention_degraded_ || fault_code == kRetentionConfigFaultCode) {
    return;
  }
  if (committed_at <= retention_cleared_at_) {
    RCLCPP_DEBUG(get_logger(),
                 "Retention config fault stays cleared: the confirmation of '%s' was committed before "
                 "its clear",
                 fault_code.c_str());
    return;
  }
  retention_reraise_ = true;
  arm_retention_timer();
}

void FaultManagerNode::on_confirm_candidate(const std::string & fault_code) {
  if (!retention_degraded_ || fault_code == kRetentionConfigFaultCode) {
    return;
  }
  retention_candidates_.insert(fault_code);
  arm_retention_timer();
}

SnapshotConfig FaultManagerNode::create_snapshot_config() {
  SnapshotConfig config;

  config.enabled = config_.snapshots_enabled;
  config.background_capture = config_.snapshots_background_capture;
  config.timeout_sec = config_.snapshots_timeout_sec;
  config.max_message_size = static_cast<size_t>(config_.snapshots_max_message_size);

  config.default_topics = config_.snapshots_default_topics;

  config.entity_default = config_.snapshots_entity_default;

  if (!config_.snapshots_config_file.empty()) {
    load_snapshot_config_from_yaml(config_.snapshots_config_file, config);
  }

  config.rosbag.enabled = config_.snapshots_rosbag_enabled;
  if (config.rosbag.enabled) {
    config.rosbag.duration_sec = config_.snapshots_rosbag_duration_sec;
    config.rosbag.duration_after_sec = config_.snapshots_rosbag_duration_after_sec;
    config.rosbag.topics = config_.snapshots_rosbag_topics;
    config.rosbag.include_topics = config_.snapshots_rosbag_include_topics;
    config.rosbag.exclude_topics = config_.snapshots_rosbag_exclude_topics;
    config.rosbag.exclude_sensor_topics = config_.snapshots_rosbag_exclude_sensor_topics;
    config.rosbag.qos_match = config_.snapshots_rosbag_qos_match;
    config.rosbag.lazy_start = config_.snapshots_rosbag_lazy_start;
    config.rosbag.format = config_.snapshots_rosbag_format;
    config.rosbag.storage_path = config_.snapshots_rosbag_storage_path;
    config.rosbag.max_bag_size_mb = static_cast<size_t>(config_.snapshots_rosbag_max_bag_size_mb);
    config.rosbag.max_total_storage_mb = static_cast<size_t>(config_.snapshots_rosbag_max_total_storage_mb);
    config.rosbag.max_buffer_mb = static_cast<size_t>(config_.snapshots_rosbag_max_buffer_mb);
    config.rosbag.max_bags_per_fault = static_cast<size_t>(config_.snapshots_rosbag_max_bags_per_fault);
    config.rosbag.auto_cleanup = config_.snapshots_rosbag_auto_cleanup;

    RCLCPP_INFO(get_logger(),
                "Rosbag capture enabled (duration=%.1fs+%.1fs, topics=%s, qos_match=%s, lazy=%s, format=%s, "
                "max_buffer=%zuMB, max_bag=%zuMB, max_total=%zuMB)",
                config.rosbag.duration_sec, config.rosbag.duration_after_sec, config.rosbag.topics.c_str(),
                config.rosbag.qos_match ? "true" : "false", config.rosbag.lazy_start ? "true" : "false",
                config.rosbag.format.c_str(), config.rosbag.max_buffer_mb, config.rosbag.max_bag_size_mb,
                config.rosbag.max_total_storage_mb);
  }

  if (config.enabled) {
    RCLCPP_INFO(get_logger(),
                "Snapshot capture enabled (background=%s, timeout=%.1fs, max_size=%zu, "
                "fault_specific=%zu, patterns=%zu, default_topics=%zu)",
                config.background_capture ? "true" : "false", config.timeout_sec, config.max_message_size,
                config.fault_specific.size(), config.patterns.size(), config.default_topics.size());
  } else {
    RCLCPP_INFO(get_logger(), "Snapshot capture disabled");
  }

  return config;
}

void FaultManagerNode::load_snapshot_config_from_yaml(const std::string & config_file, SnapshotConfig & config) {
  if (!std::filesystem::exists(config_file)) {
    RCLCPP_ERROR(get_logger(), "Snapshot config file not found: %s", config_file.c_str());
    return;
  }

  try {
    YAML::Node yaml_config = YAML::LoadFile(config_file);

    // Load fault_specific: map<fault_code, vector<topics>>
    if (yaml_config["fault_specific"]) {
      for (const auto & item : yaml_config["fault_specific"]) {
        std::string fault_code = item.first.as<std::string>();
        std::vector<std::string> topics;
        for (const auto & topic : item.second) {
          topics.push_back(topic.as<std::string>());
        }
        config.fault_specific[fault_code] = topics;
        RCLCPP_DEBUG(get_logger(), "Loaded fault_specific[%s] with %zu topics", fault_code.c_str(), topics.size());
      }
    }

    // Load patterns: map<regex_pattern, vector<topics>>
    if (yaml_config["patterns"]) {
      for (const auto & item : yaml_config["patterns"]) {
        std::string pattern = item.first.as<std::string>();
        std::vector<std::string> topics;
        for (const auto & topic : item.second) {
          topics.push_back(topic.as<std::string>());
        }
        config.patterns[pattern] = topics;
        RCLCPP_DEBUG(get_logger(), "Loaded pattern[%s] with %zu topics", pattern.c_str(), topics.size());
      }
    }

    // Optionally override default_topics from YAML (if specified and not already set via parameter)
    if (yaml_config["default_topics"] && config.default_topics.empty()) {
      for (const auto & topic : yaml_config["default_topics"]) {
        config.default_topics.push_back(topic.as<std::string>());
      }
      RCLCPP_DEBUG(get_logger(), "Loaded %zu default_topics from config file", config.default_topics.size());
    }

    RCLCPP_INFO(get_logger(), "Loaded snapshot config from %s (fault_specific=%zu, patterns=%zu)", config_file.c_str(),
                config.fault_specific.size(), config.patterns.size());

  } catch (const YAML::Exception & e) {
    RCLCPP_ERROR(get_logger(), "Failed to parse snapshot config file %s: %s", config_file.c_str(), e.what());
  }
}

void FaultManagerNode::handle_get_snapshots(
    const std::shared_ptr<ros2_medkit_msgs::srv::GetSnapshots::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::GetSnapshots::Response> & response) {
  // Validate fault_code
  std::string validation_error = validate_fault_code(request->fault_code);
  if (!validation_error.empty()) {
    response->success = false;
    response->error_message = validation_error;
    return;
  }
  recheck_store_marker();
  recover_legacy_rosbag_on_request();

  // Check if fault exists
  std::optional<fd::FaultRecord> fault;
  try {
    fault = storage_->get_fault(request->fault_code);
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    RCLCPP_WARN(get_logger(), "Failed to connect with the fault storage server: %s", e.what());
    response->success = false;
    response->error_message = storage_unavailable(e);
    return;
  }
  if (!fault) {
    response->success = false;
    response->error_message = "Fault not found: " + request->fault_code;
    return;
  }

  // Get snapshots from storage, newest capture set first.
  std::vector<SnapshotData> snapshots = {};
  try {
    snapshots = storage_->get_snapshots(request->fault_code, request->topic);
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    RCLCPP_WARN(get_logger(), "Failed to connect with the fault storage server: %s", e.what());
    response->success = false;
    response->error_message = storage_unavailable(e);
    return;
  }

  // One capture set, not a blend of several. The response is a topic -> value map,
  // so folding every retained set into it makes the last row per topic win: with
  // several sets kept, some topics would come from the newest reading and some from
  // an older one, under a single captured_at. Keeping only the newest set means the
  // values shown were all sampled at the same moment, which is what a freeze frame
  // claims to be.
  if (!snapshots.empty()) {
    const int64_t newest_capture = snapshots.front().capture_id;
    snapshots.erase(std::remove_if(snapshots.begin(), snapshots.end(),
                                   [newest_capture](const SnapshotData & s) {
                                     return s.capture_id != newest_capture;
                                   }),
                    snapshots.end());
  }

  // Build JSON response
  nlohmann::json result;
  result["fault_code"] = request->fault_code;

  // Find the latest capture time (only include if snapshots exist)
  if (!snapshots.empty()) {
    int64_t latest_captured_at = 0;
    for (const auto & snapshot : snapshots) {
      if (snapshot.captured_at_ns > latest_captured_at) {
        latest_captured_at = snapshot.captured_at_ns;
      }
    }
    result["captured_at"] = static_cast<double>(latest_captured_at) / 1e9;
  }

  // Build topics object. One topic can carry several snapshots - re-confirmations within a cycle,
  // and every earlier occurrence once snapshots.retain_on_clear keeps them - and only one of them
  // fits the topic's key. Keep the newest, tracked explicitly: the backends return these in
  // opposite orders, so relying on the last write to win serves the oldest value from SQLite and
  // the newest from memory, both under the latest captured_at.
  nlohmann::json topics_json = nlohmann::json::object();
  std::map<std::string, int64_t> newest_per_topic;
  for (const auto & snapshot : snapshots) {
    auto seen = newest_per_topic.find(snapshot.topic);
    if (seen != newest_per_topic.end() && seen->second >= snapshot.captured_at_ns) {
      continue;
    }
    newest_per_topic[snapshot.topic] = snapshot.captured_at_ns;

    nlohmann::json topic_entry;
    topic_entry["message_type"] = snapshot.message_type;

    // Parse the stored JSON data
    try {
      topic_entry["data"] = nlohmann::json::parse(snapshot.data);
    } catch (const nlohmann::json::exception & e) {
      RCLCPP_WARN(get_logger(), "Failed to parse snapshot data for topic '%s': %s", snapshot.topic.c_str(), e.what());
      topic_entry["data"] = snapshot.data;  // Store as raw string if parsing fails
    }

    topics_json[snapshot.topic] = topic_entry;
  }
  result["topics"] = topics_json;

  // No download_url: rosbags are addressed per entity by the gateway.
  const auto revision = rosbag_retention_->removal_revision();
  std::optional<RosbagFileInfo> rosbag_info;
  try {
    rosbag_info = storage_->get_rosbag_file(request->fault_code);
    if (rosbag_info && !published_live_directory(*rosbag_info, *retention_worker_)) {
      rosbag_info.reset();
    }
    if (rosbag_info) {
      rosbag_info->size_bytes = core::rosbag_served_bytes(rosbag_info->file_path, rosbag_info->size_bytes);
      if (revision != rosbag_retention_->removal_revision()) {
        const auto current = storage_->get_rosbag_file(request->fault_code);
        if (!current || current->file_path != rosbag_info->file_path ||
            current->directory_identity != rosbag_info->directory_identity ||
            !published_live_directory(*current, *retention_worker_)) {
          rosbag_info.reset();
        }
      }
    }
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    RCLCPP_WARN(get_logger(), "Failed to connect with the fault storage server: %s", e.what());
    response->success = false;
    response->error_message = storage_unavailable(e);
    return;
  }
  if (rosbag_info) {
    nlohmann::json rosbag_json;
    rosbag_json["available"] = true;
    rosbag_json["duration_sec"] = rosbag_info->duration_sec;
    rosbag_json["size_bytes"] = rosbag_info->size_bytes;
    rosbag_json["format"] = rosbag_info->format;
    result["rosbag"] = rosbag_json;
  } else {
    result["rosbag"] = {{"available", false}};
  }

  response->success = true;
  response->data = result.dump();

  RCLCPP_DEBUG(get_logger(), "GetSnapshots returned %zu topics for fault '%s' (rosbag=%s)", snapshots.size(),
               request->fault_code.c_str(), rosbag_info ? "available" : "not available");
}

void FaultManagerNode::handle_get_rosbag(const std::shared_ptr<ros2_medkit_msgs::srv::GetRosbag::Request> & request,
                                         const std::shared_ptr<ros2_medkit_msgs::srv::GetRosbag::Response> & response) {
  recover_legacy_rosbag_on_request();
  // Two ways in. recording_id addresses one specific bag and is tried first;
  // fault_code keeps working and means "the newest recording of this fault", which
  // is what it has always meant back when a fault could only have one.
  //
  // A caller that cannot tell the two apart - the gateway, holding one URL segment
  // that may be either - sets both to the same string and relies on this fallthrough.
  // An id that names no recording is therefore not an answer yet, only a miss.
  std::optional<RosbagFileInfo> rosbag_info;
  const auto revision = rosbag_retention_->removal_revision();
  std::vector<RosbagFileInfo> links;
  bool by_recording = false;
  std::string subject;
  const auto recover_on_miss = [this]() {
    retry_rosbag_storage_check();
    forget_missing_and_release();
    recheck_store_marker();
  };

  if (!request->recording_id.empty()) {
    // Validation stays a hard failure: a traversal-shaped id is malformed on
    // either reading, and falling back would quietly re-admit it as a fault code.
    std::string validation_error = validate_recording_id(request->recording_id);
    if (!validation_error.empty()) {
      response->success = false;
      response->error_message = validation_error;
      return;
    }

    std::vector<RosbagFileInfo> rows = {};
    try {
      rows = storage_->get_rosbag_files_by_recording(request->recording_id);
    } catch (const FaultStorage::IgnorableConnectionException & e) {
      RCLCPP_WARN(get_logger(), "Failed to connect with the fault storage server: %s", e.what());
      response->success = false;
      response->error_message = storage_unavailable(e);
      return;
    }
    if (!rows.empty()) {
      if (std::any_of(rows.begin() + 1, rows.end(), [&](const RosbagFileInfo & row) {
            return row.file_path != rows.front().file_path;
          })) {
        response->success = false;
        response->error_message = "Recording id names multiple directories: " + request->recording_id;
        return;
      }
      subject = "recording " + request->recording_id;
      rosbag_info = rows.front();
      by_recording = true;
      links = std::move(rows);
    } else if (request->fault_code.empty()) {
      recover_on_miss();
      response->success = false;
      response->error_message = "No rosbag file available for recording: " + request->recording_id;
      return;
    }
  }

  if (!rosbag_info) {
    std::string validation_error = validate_fault_code(request->fault_code);
    if (!validation_error.empty()) {
      response->success = false;
      response->error_message = validation_error;
      return;
    }
    subject = "fault " + request->fault_code;

    // Check if fault exists
    std::optional<fd::FaultRecord> fault;
    try {
      fault = storage_->get_fault(request->fault_code);
    } catch (const FaultStorage::IgnorableConnectionException & e) {
      RCLCPP_WARN(get_logger(), "Failed to connect with the fault storage server: %s", e.what());
      response->success = false;
      response->error_message = storage_unavailable(e);
      return;
    }
    if (!fault) {
      recover_on_miss();
      response->success = false;
      response->error_message = "Fault not found: " + request->fault_code;
      return;
    }

    try {
      rosbag_info = storage_->get_rosbag_file(request->fault_code);
    } catch (const FaultStorage::IgnorableConnectionException & e) {
      RCLCPP_WARN(get_logger(), "Failed to connect with the fault storage server: %s", e.what());
      response->success = false;
      response->error_message = storage_unavailable(e);
      return;
    }
    if (!rosbag_info) {
      recover_on_miss();
      response->success = false;
      response->error_message = "No rosbag file available for fault: " + request->fault_code;
      return;
    }
    // Report every fault the recording covers, not only the one asked about: the
    // caller authorizes the download against this set.
    try {
      if (rosbag_info->recording_id.empty()) {
        links.push_back(*rosbag_info);
      } else {
        links = storage_->get_rosbag_files_by_recording(rosbag_info->recording_id);
      }
    } catch (const FaultStorage::IgnorableConnectionException & e) {
      RCLCPP_WARN(get_logger(), "Failed to connect with the fault storage server: %s", e.what());
      response->success = false;
      response->error_message = storage_unavailable(e);
      return;
    }
  }

  // A recording id is a basename, so links with that id can belong to distinct
  // directories. Only the chosen directory authorizes this response.
  links.erase(std::remove_if(links.begin(), links.end(),
                             [&](const auto & row) {
                               return row.file_path != rosbag_info->file_path;
                             }),
              links.end());

  retry_rosbag_storage_check();
  forget_missing_and_release();
  // Read before the marker check: storage_found_again removes the rows of every missing directory itself.
  const bool keep_missing = storage_unavailable_ || storage_check_pending_;
  recheck_store_marker();
  std::string lookup_error;
  const auto lookup = look_up_directory(rosbag_info->file_path, lookup_error);
  if (lookup == DirectoryLookup::kFailed) {
    // Neither served nor removed.
    response->success = false;
    response->error_message =
        "Rosbag file cannot be looked up on disk: " + rosbag_info->file_path + ": " + lookup_error;
    return;
  }
  if (lookup == DirectoryLookup::kMissing) {
    response->success = false;
    response->error_message = "Rosbag file not found on disk: " + rosbag_info->file_path;
    if (!rosbag_info->publication_verified) {
      publication_retry_requested_.store(true);
      arm_retention_timer();
      return;
    }
    // While the storage path is unavailable the rows stay: the directory can come back.
    if (keep_missing) {
      return;
    }
    // Clean up the stale record BY RECORDING. Deleting by fault code would take the
    // fault's other, healthy recordings with it because one of them vanished.
    try {
      auto removal = rosbag_retention_->forget_path(rosbag_info->file_path);
      retention_worker_->post_removals("forget", std::move(removal.unlink_paths));
    } catch (const FaultStorage::IgnorableConnectionException & e) {
      RCLCPP_WARN(get_logger(), "Failed to connect with the fault storage server: %s", e.what());
      return;
    } catch (const RosbagCommitInDoubt & e) {
      RCLCPP_WARN(get_logger(), "Stale rows of recording '%s' may still be stored: %s",
                  rosbag_info->recording_id.c_str(), e.what());
      return;
    } catch (const std::exception & e) {
      // The rows stay. The next lookup tries again.
      RCLCPP_WARN(get_logger(), "Failed to remove the stale rows of recording '%s': %s",
                  rosbag_info->recording_id.c_str(), e.what());
      return;
    }
    return;
  }
  if (!published_live_directory(*rosbag_info, *retention_worker_)) {
    if (!rosbag_info->publication_verified) {
      publication_retry_requested_.store(true);
    }
    storage_check_pending_ = true;
    arm_retention_timer();
    response->success = false;
    response->error_message =
        "Rosbag directory identity or metadata publication is unverified: " + rosbag_info->file_path;
    return;
  }
  recorded_directory_found(rosbag_info->file_path);

  const auto bytes = core::rosbag_served_bytes(rosbag_info->file_path, rosbag_info->size_bytes);
  try {
    rosbag_retention_->discard_released(revision, links);
  } catch (const std::exception & e) {
    response->success = false;
    response->error_message = storage_unavailable(e);
    return;
  }
  if (links.empty() || (!by_recording && std::none_of(links.begin(), links.end(), [&](const auto & row) {
        return row.fault_code == request->fault_code && row.file_path == rosbag_info->file_path;
      }))) {
    response->success = false;
    response->error_message = "No rosbag file available for " + subject;
    return;
  }
  response->success = true;
  response->file_path = rosbag_info->file_path;
  response->recording_id = rosbag_info->recording_id;
  for (const auto & row : links) {
    response->fault_codes.push_back(row.fault_code);
  }
  response->format = rosbag_info->format;
  response->duration_sec = rosbag_info->duration_sec;
  response->size_bytes = bytes;

  RCLCPP_DEBUG(get_logger(), "GetRosbag returned file '%s' for %s", rosbag_info->file_path.c_str(), subject.c_str());
}

void FaultManagerNode::handle_list_rosbags(
    const std::shared_ptr<ros2_medkit_msgs::srv::ListRosbags::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::ListRosbags::Response> & response) {
  RCLCPP_DEBUG(get_logger(), "ListRosbags request for entity: %s (all recordings: %s)", request->entity_fqn.c_str(),
               request->all_recordings ? "true" : "false");

  if (!request->all_recordings && request->entity_fqn.empty()) {
    response->success = false;
    response->error_message = "entity_fqn cannot be empty";
    return;
  }

  // A returned marker can be recognized even while the database is locked.
  // Its pending release remains protected until the storage accepts it.
  recheck_store_marker();

  const auto revision = rosbag_retention_->removal_revision();
  std::vector<RosbagFileInfo> rosbags = {};
  std::set<std::string> ambiguous_ids;
  try {
    if (request->all_recordings) {
      rosbags = storage_->get_all_rosbag_files();
      std::reverse(rosbags.begin(), rosbags.end());  // newest first, as the entity listing orders its rows
    } else {
      rosbags = storage_->list_rosbags_for_entity(request->entity_fqn);
    }
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    RCLCPP_WARN(get_logger(), "Failed to connect with the fault storage server: %s", e.what());
    response->success = false;
    response->error_message = storage_unavailable(e);
    return;
  }

  // Read before the stale-row cleanup: a cleanup that loses the connection leaves the storage
  // refusing every call until its reconnect backoff ends. Re-read only on concurrent retention.
  std::unordered_map<std::string, core::RecordingListFacts> facts;
  std::vector<std::string> recording_paths;
  try {
    recording_paths.reserve(rosbags.size());
    for (const auto & info : rosbags) {
      recording_paths.push_back(info.file_path);
    }
    facts = rosbag_retention_->recording_list_facts(recording_paths, nullptr, &ambiguous_ids);
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "Failed to read the rosbag priorities and statuses: %s", e.what());
    response->success = false;
    response->error_message = storage_unavailable(e);
    return;
  }

  recover_legacy_rosbag_on_request();

  std::set<std::string> reaped;  // one cleanup per path, not per row
  // After one refused removal the listing tries no other, so it waits on a failing storage once.
  bool removal_refused = false;
  uint64_t completed_cleanups = 0;
  bool own_cleanups_only = true;
  bool uncertain_cleanup_only = false;
  retry_rosbag_storage_check();
  forget_missing_and_release();
  // Read once, before the marker check: storage_found_again removes the rows of every missing directory itself.
  const bool keep_missing = storage_unavailable_ || storage_check_pending_;
  recheck_store_marker();
  size_t failed_lookups = 0;
  std::string first_failure;
  // Stored, but neither listed nor removed: named so that a client does not read them as absent.
  std::vector<RosbagFileInfo> unavailable_rows;
  std::vector<RosbagFileInfo> available;
  for (auto & info : rosbags) {
    std::string lookup_error;
    const auto lookup = look_up_directory(info.file_path, lookup_error);
    if (lookup == DirectoryLookup::kFailed) {
      if (failed_lookups++ == 0) {
        first_failure.append("'").append(info.file_path).append("': ").append(lookup_error);
      }
      unavailable_rows.push_back(info);
      continue;
    }
    // Skip rosbags whose files no longer exist on disk
    if (lookup == DirectoryLookup::kMissing) {
      if (!info.publication_verified) {
        publication_retry_requested_.store(true);
        arm_retention_timer();
        unavailable_rows.push_back(info);
        continue;
      }
      if (keep_missing) {
        unavailable_rows.push_back(info);
        continue;
      }
      // BY RECORDING: the bytes are gone for every fault that referenced them, so
      // leaving the sibling rows would keep charging the quota for nothing. Deleting
      // by fault code would instead take that fault's healthy recordings with it.
      if (!removal_refused && reaped.insert(info.file_path).second) {
        const auto before_cleanup_revision = rosbag_retention_->removal_revision();
        try {
          auto removal = rosbag_retention_->forget_path(info.file_path);
          const auto after_cleanup_revision = rosbag_retention_->removal_revision();
          if (before_cleanup_revision == revision + completed_cleanups &&
              after_cleanup_revision == before_cleanup_revision + 1) {
            ++completed_cleanups;
          } else {
            own_cleanups_only = false;
          }
          retention_worker_->post_removals("forget", std::move(removal.unlink_paths));
        } catch (const RosbagCommitInDoubt & e) {
          // A healthy sibling may still be served from the facts read before this
          // request's own uncertain cleanup, but only if no other removal raced it.
          uncertain_cleanup_only = own_cleanups_only && before_cleanup_revision == revision + completed_cleanups &&
                                   rosbag_retention_->removal_revision() == before_cleanup_revision + 1;
          // A read does not fail for its cleanup: the entry is left out, the rows may stay.
          RCLCPP_WARN(get_logger(),
                      "Stale rows of recording '%s' may still be stored; the remaining stale rows wait for the next "
                      "lookup: %s",
                      info.recording_id.c_str(), e.what());
          removal_refused = true;
        } catch (const std::exception & e) {
          // A read does not fail for its cleanup, a lost connection included: the rows stay.
          RCLCPP_WARN(get_logger(),
                      "Failed to remove the stale rows of recording '%s'; the remaining stale rows wait for the "
                      "next lookup: %s",
                      info.recording_id.c_str(), e.what());
          removal_refused = true;
        }
      }
      continue;
    }
    if (!published_live_directory(info, *retention_worker_)) {
      if (!info.publication_verified) {
        publication_retry_requested_.store(true);
      }
      storage_check_pending_ = true;
      arm_retention_timer();
      unavailable_rows.push_back(info);
      continue;
    }
    recorded_directory_found(info.file_path);
    info.size_bytes = core::rosbag_served_bytes(info.file_path, info.size_bytes);
    available.push_back(std::move(info));
  }
  try {
    if (revision != rosbag_retention_->removal_revision() && (!available.empty() || !unavailable_rows.empty())) {
      // Revalidate both groups. A concurrent clear can move the sole listed row
      // to pending while its directory lookup fails, leaving available empty.
      auto live = available;
      live.insert(live.end(), unavailable_rows.begin(), unavailable_rows.end());
      facts = rosbag_retention_->recording_list_facts(recording_paths, &live, &ambiguous_ids);
      std::set<std::tuple<std::string, std::string, std::string>> surviving;
      for (const auto & row : live) {
        surviving.emplace(row.fault_code, row.file_path, row.directory_identity);
      }
      const auto released = [&](const RosbagFileInfo & row) {
        return surviving.count({row.fault_code, row.file_path, row.directory_identity}) == 0;
      };
      available.erase(std::remove_if(available.begin(), available.end(), released), available.end());
      unavailable_rows.erase(std::remove_if(unavailable_rows.begin(), unavailable_rows.end(), released),
                             unavailable_rows.end());
    }
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    if (uncertain_cleanup_only && rosbag_retention_->removal_revision() == revision + completed_cleanups + 1) {
      RCLCPP_WARN(get_logger(), "ListRosbags could not revalidate after its uncertain stale cleanup: %s", e.what());
    } else {
      response->success = false;
      response->error_message = storage_unavailable(e);
      return;
    }
  } catch (const std::exception & e) {
    response->success = false;
    response->error_message = storage_unavailable(e);
    return;
  }
  std::set<std::string> unavailable;
  for (const auto & row : unavailable_rows) {
    if (unavailable.insert(row.recording_id).second) {
      response->unavailable_recording_ids.push_back(row.recording_id);
    }
  }
  for (const auto & info : available) {
    // GetRosbag resolves an id across all entities. A scoped list must not
    // advertise a URL that this global lookup will refuse.
    if (!request->all_recordings && ambiguous_ids.count(info.recording_id) != 0) {
      if (unavailable.insert(info.recording_id).second) {
        response->unavailable_recording_ids.push_back(info.recording_id);
      }
      continue;
    }
    response->fault_codes.push_back(info.fault_code);
    response->recording_ids.push_back(info.recording_id);
    response->file_paths.push_back(info.file_path);
    response->formats.push_back(info.format);
    response->durations_sec.push_back(info.duration_sec);
    response->sizes_bytes.push_back(info.size_bytes);
    response->created_at_ns.push_back(info.created_at_ns);
    const auto & fact = facts.at(info.file_path);
    response->priorities.push_back(fact.priority);
    response->deletable.push_back(fact.deletable);
  }
  if (failed_lookups > 0) {
    RCLCPP_WARN(get_logger(), "ListRosbags left out %zu row(s) whose directory could not be looked up, first %s",
                failed_lookups, first_failure.c_str());
  }

  response->success = true;
  RCLCPP_DEBUG(get_logger(), "ListRosbags returned %zu rosbags for entity '%s'", response->fault_codes.size(),
               request->entity_fqn.c_str());
}

void FaultManagerNode::handle_delete_rosbag(
    const std::shared_ptr<ros2_medkit_msgs::srv::DeleteRosbag::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::DeleteRosbag::Response> & response) {
  const std::string & recording_id = request->recording_id;
  const auto refuse = [&response](const char * error_code, std::string message) {
    response->success = false;
    response->error_code = error_code;
    response->error_message = std::move(message);
  };
  if (!validate_recording_id(recording_id).empty()) {
    refuse("not_found", "No recording: " + recording_id);
    return;
  }

  const auto decision = rosbag_retention_->decide_delete(recording_id, request->scope_fault_codes);
  switch (decision.result) {
    case core::DeleteDecision::Result::kDelete:
      break;
    case core::DeleteDecision::Result::kNotFound:
      refuse("not_found", "No recording: " + recording_id);
      return;
    case core::DeleteDecision::Result::kFaultActive:
      refuse("fault_active", "A fault linked to recording " + recording_id + " is active");
      response->active_fault_codes = decision.active_fault_codes;
      return;
    case core::DeleteDecision::Result::kStorageUnavailable:
      refuse("storage_unavailable", "Recording " + recording_id +
                                        " cannot be deleted now: its rows or faults could not be read, its storage "
                                        "path is unavailable, or the scope matches multiple directories");
      return;
  }

  if (!retention_worker_->prepare_journal_owner()) {
    refuse("storage_unavailable", "The removal journal is unavailable for recording " + recording_id);
    return;
  }
  // Written before the rows go: the event records the decision.
  try {
    core_->record_rosbag_deleted(recording_id, decision.fault_codes, wall_clock_.now_ns());
  } catch (const std::exception & e) {
    refuse("storage_unavailable", "The audit log could not record the delete of " + recording_id + ": " + e.what());
    return;
  }

  auto outcome = rosbag_retention_->delete_recording(decision);
  switch (outcome.result) {
    case core::DeleteOutcome::Result::kDeleted:
      break;
    case core::DeleteOutcome::Result::kNotFound:
      refuse("not_found", "No recording: " + recording_id);
      return;
    case core::DeleteOutcome::Result::kStorageUnavailable:
      refuse("storage_unavailable", "The rows of recording " + recording_id + " could not be removed");
      return;
    case core::DeleteOutcome::Result::kInDoubt:
      refuse("storage_unavailable",
             "Recording " + recording_id + " kept: the commit outcome is unknown for the removal of its rows");
      return;
  }
  // The callback does not wait for the removal: this is the node's only executor.
  retention_worker_->post_removals("delete", std::move(outcome.unlink_paths));
  response->success = true;
  RCLCPP_INFO(get_logger(), "Recording '%s' deleted on request, %zu linked fault(s)", recording_id.c_str(),
              decision.fault_codes.size());
}

void FaultManagerNode::handle_list_faults_for_entity(
    const std::shared_ptr<ros2_medkit_msgs::srv::ListFaultsForEntity::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::ListFaultsForEntity::Response> & response) {
  RCLCPP_DEBUG(get_logger(), "ListFaultsForEntity request for entity: %s", request->entity_id.c_str());

  // Validate entity_id is not empty
  if (request->entity_id.empty()) {
    response->success = false;
    response->error_message = "entity_id cannot be empty";
    return;
  }

  std::vector<fd::FaultRecord> faults = {};
  try {
    faults = core_->list_for_entity(request->entity_id);
  } catch (const FaultStorage::IgnorableConnectionException & e) {
    RCLCPP_WARN(get_logger(), "Failed to connect with the fault storage server: %s", e.what());
    response->success = false;
    response->error_message = storage_unavailable(e);
    return;
  }
  for (const auto & fault : faults) {
    response->faults.push_back(ros2::to_msg(fault));
  }

  response->success = true;
  RCLCPP_DEBUG(get_logger(), "ListFaultsForEntity returned %zu faults for entity '%s'", response->faults.size(),
               request->entity_id.c_str());
}

}  // namespace ros2_medkit_fault_manager
