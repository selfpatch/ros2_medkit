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

// The per-record routes, driven through the handlers with a real GatewayNode:
// the fault detail and clear (native and plugin provider) and the recording
// download by fault code.
//
// The other fault-handler suites test pure helpers. These need the handler
// itself, because what they pin is which record the handler resolves and which
// owner it hands on: a record is (fault_code, owner), the owner is what the
// gateway resolved in the entity's fault scope, and for a COMPONENT that owner
// is the hosted APP, not the component in the URL. Handing the entity id down
// instead addresses a record nobody owns, the fault manager declines it, and
// the route still answers 2xx with the record untouched.
//
// The fault manager is a stub service on a second node, the same shape
// test_fault_manager.cpp uses. It answers ListFaultsChecked the way the real one
// does: a muted record is left out unless the listing asks for muted records,
// and then it is also named in `muted_faults`. The plugin is a mock
// FaultProvider added to the node's own PluginManager.

#include <gtest/gtest.h>

#include <httplib.h>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <regex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "medkit_test/wait_until.hpp"
#include "ros2_medkit_gateway/core/discovery/models/app.hpp"
#include "ros2_medkit_gateway/core/discovery/models/component.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/handlers/bulkdata_handlers.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/providers/fault_provider.hpp"
#include "ros2_medkit_gateway/gateway_node.hpp"
#include "ros2_medkit_gateway/http/handlers/fault_handlers.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"
#include "ros2_medkit_msgs/msg/muted_fault_info.hpp"
#include "ros2_medkit_msgs/srv/clear_fault.hpp"
#include "ros2_medkit_msgs/srv/get_fault_checked.hpp"
#include "ros2_medkit_msgs/srv/get_rosbag.hpp"
#include "ros2_medkit_msgs/srv/list_faults_checked.hpp"
#include "ros2_medkit_msgs/srv/list_rosbags.hpp"

using json = nlohmann::json;
using namespace std::chrono_literals;
using ros2_medkit_gateway::App;
using ros2_medkit_gateway::AuthConfig;
using ros2_medkit_gateway::Component;
using ros2_medkit_gateway::CorsConfig;
using ros2_medkit_gateway::FaultProvider;
using ros2_medkit_gateway::FaultProviderErrorInfo;
using ros2_medkit_gateway::GatewayNode;
using ros2_medkit_gateway::GatewayPlugin;
using ros2_medkit_gateway::PluginManager;
using ros2_medkit_gateway::ThreadSafeEntityCache;
using ros2_medkit_gateway::TlsConfig;
using ros2_medkit_gateway::dto::FaultClearResult;
using ros2_medkit_gateway::dto::FaultDetailResult;
using ros2_medkit_gateway::dto::FaultListResult;
using ros2_medkit_gateway::handlers::BulkDataHandlers;
using ros2_medkit_gateway::handlers::FaultHandlers;
using ros2_medkit_gateway::handlers::HandlerContext;
using ros2_medkit_msgs::srv::GetFaultChecked;
using ros2_medkit_msgs::srv::GetRosbag;
using ros2_medkit_msgs::srv::ListFaultsChecked;
using ros2_medkit_msgs::srv::ListRosbags;

namespace {

constexpr const char * kCode = "SHARED_CODE";
constexpr const char * kComponent = "device_hub";
constexpr const char * kHostedApp = "tank";
constexpr const char * kOtherApp = "pump";
/// The capture time of a stored recording unless the test sets one.
constexpr int64_t kCapturedAtNs = 1'700'000'000'000'000'000;

/// Records the (entity_id, fault_code, owner) triple of every clear it is asked
/// for, which is the whole point of the fixture.
class RecordingFaultPlugin : public GatewayPlugin, public ros2_medkit_gateway::ManagerBackedFaultProvider {
 public:
  struct ClearCall {
    std::string entity_id;
    std::string fault_code;
    std::string owner;
  };

  std::string name() const override {
    return "recording_fault_plugin";
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }

  tl::expected<FaultListResult, FaultProviderErrorInfo> list_faults(const std::string & /*entity_id*/) override {
    return FaultListResult{json{{"items", listed_items_}}};
  }
  tl::expected<FaultDetailResult, FaultProviderErrorInfo> get_fault(const std::string & /*entity_id*/,
                                                                    const std::string & code) override {
    if (code != kCode) {
      return tl::make_unexpected(
          FaultProviderErrorInfo{ros2_medkit_gateway::FaultProviderError::FaultNotFound, "Missing DTC", 404});
    }
    return FaultDetailResult{json{{"code", code}}};
  }
  // The gateway clears through clear_fault_record, so a call landing here means
  // it went back to the code-only clear and dropped the owner it resolved.
  tl::expected<FaultClearResult, FaultProviderErrorInfo> clear_fault(const std::string & /*entity_id*/,
                                                                     const std::string & code) override {
    ADD_FAILURE() << "the gateway cleared '" << code << "' by code alone instead of calling clear_fault_record";
    return FaultClearResult{json{{"code", code}, {"cleared", true}}};
  }
  tl::expected<FaultClearResult, FaultProviderErrorInfo>
  clear_fault_record(const std::string & entity_id, const std::string & code, const std::string & owner) override {
    if (fail_if_called) {
      ADD_FAILURE() << "the provider was asked to clear '" << code << "' with owner '" << owner
                    << "', which the gateway never resolved";
    }
    clears.push_back(ClearCall{entity_id, code, owner});
    return FaultClearResult{json{{"code", code}, {"cleared", true}}};
  }

  std::vector<ClearCall> clears;
  json listed_items_ = json::array();
  /// Set by a test in which any clear reaching the provider is itself the defect.
  bool uses_fault_manager() const noexcept override {
    return manager_backed;
  }

  bool manager_backed = false;
  bool fail_if_called = false;
};

/// A provider written against the two-argument clear contract: it overrides
/// clear_fault(entity_id, fault_code) and nothing else of the clear. It has to
/// keep compiling against the current headers and keep receiving the clear.
class TwoArgumentClearPlugin : public GatewayPlugin, public FaultProvider {
 public:
  struct ClearCall {
    std::string entity_id;
    std::string fault_code;
  };

  std::string name() const override {
    return "two_argument_clear_plugin";
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }

  tl::expected<FaultListResult, FaultProviderErrorInfo> list_faults(const std::string & /*entity_id*/) override {
    return FaultListResult{json{{"items", json::array()}}};
  }
  tl::expected<FaultDetailResult, FaultProviderErrorInfo> get_fault(const std::string & /*entity_id*/,
                                                                    const std::string & code) override {
    return FaultDetailResult{json{{"code", code}}};
  }
  tl::expected<FaultClearResult, FaultProviderErrorInfo> clear_fault(const std::string & entity_id,
                                                                     const std::string & code) override {
    clears.push_back(ClearCall{entity_id, code});
    return FaultClearResult{json{{"code", code}, {"cleared", true}}};
  }

  std::vector<ClearCall> clears;
};

/// A TypedRequest carrying the two positional captures the fault routes read.
/// The smatch holds iterators into `path`, so both outlive the request.
class RoutedRequest {
 public:
  RoutedRequest(std::string path, const std::string & pattern, const std::string & method = "DELETE")
    : path_(std::move(path)) {
    std::regex re(pattern);
    matched_ = std::regex_match(path_, raw_.matches, re);
    raw_.path = path_;
    raw_.method = method;
  }

  bool matched() const {
    return matched_;
  }
  void add_query(const std::string & key, const std::string & value) {
    raw_.params.emplace(key, value);
  }
  const httplib::Request & raw() const {
    return raw_;
  }

 private:
  std::string path_;
  httplib::Request raw_;
  bool matched_ = false;
};

}  // namespace

class PluginClearOwnerTest : public ::testing::Test {
 protected:
  /// A recording the stub fault manager holds for one record.
  struct Recording {
    std::string id;
    std::string fault_code;
    std::string owner;
    std::string path;
    int64_t created_at_ns;
  };

  static void SetUpTestSuite() {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  void SetUp() override {
    const int test_id = test_counter_++;
    ns_ = "pco" + std::to_string(test_id);
    bag_dir_ = std::filesystem::temp_directory_path() / ("pco_bags_" + std::to_string(::getpid()) + "_" + ns_);
    std::filesystem::create_directories(bag_dir_);

    auto options = rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(false).parameter_overrides({
        {"server.port", 0},
        {"fault_manager.namespace", ns_},
        {"fault_manager.service_timeout_sec", 5.0},
    });
    node_ = std::make_shared<GatewayNode>(options);
    // The injected cache is the single source of truth for these tests. The
    // graph-event refresh would reconcile it back to the live ROS graph.
    node_->stop_discovery_refresh_for_testing();

    store_ = std::make_shared<rclcpp::Node>("pco_store_" + std::to_string(test_id));
    const std::string base = "/" + ns_ + "/fault_manager/";
    list_srv_ = store_->create_service<ListFaultsChecked>(
        base + "list_faults_checked", [this](const std::shared_ptr<ListFaultsChecked::Request> & req,
                                             const std::shared_ptr<ListFaultsChecked::Response> & res) {
          std::lock_guard<std::mutex> lock(store_mutex_);
          if (storage_failed_.load()) {
            res->error_message = "driver details";
            return;
          }
          res->success = true;
          last_include_muted_.store(req->include_muted);
          res->faults = stored_faults_;
          res->muted_count = static_cast<uint32_t>(muted_faults_.size());
          // The real fault manager's contract: a muted record is one the
          // correlation engine hid from the default listing, so it is served
          // only to a listing that asks, and then named in muted_faults by its
          // code and owner.
          if (req->include_muted) {
            for (const auto & muted : muted_faults_) {
              res->faults.push_back(muted);
              ros2_medkit_msgs::msg::MutedFaultInfo info;
              info.fault_code = muted.fault_code;
              info.source_id = muted.reporting_sources.front();
              info.root_cause_code = "ROOT_CAUSE";
              info.rule_id = "rule";
              res->muted_faults.push_back(info);
            }
          }
        });
    get_srv_ = store_->create_service<GetFaultChecked>(
        base + "get_fault_checked", [this](const std::shared_ptr<GetFaultChecked::Request> & req,
                                           const std::shared_ptr<GetFaultChecked::Response> & res) {
          std::lock_guard<std::mutex> lock(store_mutex_);
          get_requests_.emplace_back(req->fault_code, req->source_id);
          for (const auto * list : {&stored_faults_, &muted_faults_}) {
            for (const auto & fault : *list) {
              if (fault.fault_code == req->fault_code && fault.reporting_sources.front() == req->source_id) {
                res->success = true;
                res->fault = fault;
                return;
              }
            }
          }
          res->success = false;
          res->error_message = "Fault not found: " + req->fault_code;
        });
    clear_srv_ = store_->create_service<ros2_medkit_msgs::srv::ClearFault>(
        base + "clear_fault", [this](const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Request> & req,
                                     const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Response> & res) {
          {
            std::lock_guard<std::mutex> lock(cleared_mutex_);
            cleared_.push_back({req->fault_code, req->source_id});
          }
          // The record the request names moves to CLEARED, so a test can read
          // the outcome off the store rather than off the request log alone.
          std::lock_guard<std::mutex> lock(store_mutex_);
          for (auto * list : {&stored_faults_, &muted_faults_}) {
            for (auto & fault : *list) {
              if (fault.fault_code == req->fault_code && fault.reporting_sources.front() == req->source_id) {
                fault.status = ros2_medkit_msgs::msg::Fault::STATUS_CLEARED;
              }
            }
          }
          res->success = true;
          res->message = "cleared";
        });
    // The fault manager's lookup order: the recording id first, then the fault
    // code scoped to the owner the gateway sent. An unscoped code with more than
    // one owner holding recordings answers nothing.
    rosbag_srv_ = store_->create_service<GetRosbag>(
        base + "get_rosbag",
        [this](const std::shared_ptr<GetRosbag::Request> & req, const std::shared_ptr<GetRosbag::Response> & res) {
          std::lock_guard<std::mutex> lock(store_mutex_);
          const Recording * found = nullptr;
          for (const auto & rec : recordings_) {
            if (rec.id == req->recording_id) {
              found = &rec;
            }
          }
          if (found == nullptr) {
            std::vector<const Recording *> by_code;
            for (const auto & rec : recordings_) {
              if (rec.fault_code == req->fault_code && (req->source_id.empty() || rec.owner == req->source_id)) {
                by_code.push_back(&rec);
              }
            }
            if (by_code.size() == 1) {
              found = by_code.front();
            }
          }
          if (found == nullptr) {
            res->success = false;
            res->error_message = "No recording for " + req->recording_id;
            return;
          }
          res->success = true;
          res->file_path = found->path;
          res->recording_id = found->id;
          res->fault_codes = {found->fault_code};
          res->fault_owners = {found->owner};
          res->format = "mcap";
          res->size_bytes = std::filesystem::file_size(found->path);
        });
    list_rosbags_srv_ = store_->create_service<ListRosbags>(
        base + "list_rosbags",
        [this](const std::shared_ptr<ListRosbags::Request> & req, const std::shared_ptr<ListRosbags::Response> & res) {
          std::lock_guard<std::mutex> lock(store_mutex_);
          res->success = true;
          // A reporting source equal to the one asked for, or below it on path segments.
          for (const auto & rec : recordings_) {
            if (rec.owner != req->entity_fqn && rec.owner.rfind(req->entity_fqn + "/", 0) != 0) {
              continue;
            }
            res->fault_codes.push_back(rec.fault_code);
            res->recording_ids.push_back(rec.id);
            res->file_paths.push_back(rec.path);
            res->formats.push_back("mcap");
            res->durations_sec.push_back(1.0);
            res->sizes_bytes.push_back(std::filesystem::file_size(rec.path));
            res->priorities.push_back(0);
            res->deletable.push_back(false);
            res->created_at_ns.push_back(rec.created_at_ns);
          }
        });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(store_);
    spin_ = std::thread([this] {
      executor_->spin();
    });

    ctx_ = std::make_unique<HandlerContext>(*node_, cors_, auth_, tls_, nullptr);
    handlers_ = std::make_unique<FaultHandlers>(*ctx_);
    bulk_handlers_ = std::make_unique<BulkDataHandlers>(*ctx_);
  }

  void TearDown() override {
    if (spin_.joinable()) {
      executor_->cancel();
      spin_.join();
    }
    executor_.reset();
    store_.reset();
    bulk_handlers_.reset();
    handlers_.reset();
    ctx_.reset();
    node_.reset();
    std::error_code ec;
    std::filesystem::remove_all(bag_dir_, ec);
  }

  static ros2_medkit_msgs::msg::Fault make_record(const std::string & code, const std::string & owner) {
    ros2_medkit_msgs::msg::Fault fault;
    fault.fault_code = code;
    fault.status = ros2_medkit_msgs::msg::Fault::STATUS_CONFIRMED;
    fault.severity = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
    fault.reporting_sources = {owner};
    fault.owner = owner;
    return fault;
  }

  /// One stored record, owned by `owner`.
  void store_record(const std::string & code, const std::string & owner) {
    std::lock_guard<std::mutex> lock(store_mutex_);
    stored_faults_.push_back(make_record(code, owner));
  }

  /// One muted record, owned by `owner`. Served only to a listing that asks.
  void store_muted_record(const std::string & code, const std::string & owner) {
    std::lock_guard<std::mutex> lock(store_mutex_);
    muted_faults_.push_back(make_record(code, owner));
  }

  /// Move the stored record (code, owner) to `status`, muted or not.
  void set_status(const std::string & code, const std::string & owner, const std::string & status) {
    std::lock_guard<std::mutex> lock(store_mutex_);
    for (auto * list : {&stored_faults_, &muted_faults_}) {
      for (auto & fault : *list) {
        if (fault.fault_code == code && fault.reporting_sources.front() == owner) {
          fault.status = status;
        }
      }
    }
  }

  /// The HTTP status a recording download answers: 200 when it serves bytes,
  /// otherwise the status of the error it returns.
  int download_status(const std::string & path, const std::string & pattern) {
    RoutedRequest req(path, pattern, "GET");
    EXPECT_TRUE(req.matched()) << path;
    auto result = bulk_handlers_->download(ros2_medkit_gateway::http::TypedRequest(req.raw()));
    return result.has_value() ? 200 : result.error().http_status;
  }

  static std::string app_bag_path(const std::string & app, const std::string & id) {
    return std::string("/api/v1/apps/") + app + "/bulk-data/rosbags/" + id;
  }
  static std::string component_bag_path(const std::string & id) {
    return std::string("/api/v1/components/") + kComponent + "/bulk-data/rosbags/" + id;
  }

  /// A recording of the record (code, owner), with real bytes behind it.
  void store_recording(const std::string & id, const std::string & code, const std::string & owner,
                       int64_t created_at_ns = kCapturedAtNs) {
    const auto path = bag_dir_ / (id + ".mcap");
    {
      std::ofstream out(path, std::ios::binary);
      out << "bag of " << owner;
    }
    std::lock_guard<std::mutex> lock(store_mutex_);
    recordings_.push_back(Recording{id, code, owner, path.string(), created_at_ns});
  }

  /// A component hosting two external apps, all three owned by the plugin, so
  /// the fault routes take the plugin branch on every one of them.
  RecordingFaultPlugin * seed_topology() {
    return seed_plugin_topology<RecordingFaultPlugin>();
  }

  /// The same topology owned by a plugin of type P.
  template <typename P>
  P * seed_plugin_topology() {
    seed_entities();
    auto plugin = std::make_unique<P>();
    auto * raw = plugin.get();
    const std::string plugin_name = raw->name();
    auto * pmgr = node_->get_plugin_manager();
    pmgr->add_plugin(std::move(plugin));
    pmgr->register_entity_ownership(plugin_name, {{ros2_medkit_gateway::SovdEntityType::COMPONENT, kComponent},
                                                  {ros2_medkit_gateway::SovdEntityType::APP, kHostedApp},
                                                  {ros2_medkit_gateway::SovdEntityType::APP, kOtherApp}});
    return raw;
  }

  /// The same component and apps, owned by NOBODY, so the fault routes take the
  /// native fault-manager path and resolve through resolve_scoped_fault.
  void seed_native_topology() {
    seed_entities();
  }

  bool wait_for_store(std::chrono::milliseconds timeout = 5s) {
    auto probe = store_->create_client<ListFaultsChecked>("/" + ns_ + "/fault_manager/list_faults_checked");
    return medkit_test::wait_until(
        [&] {
          return probe->service_is_ready();
        },
        timeout, 20ms);
  }

  std::vector<std::pair<std::string, std::string>> cleared_snapshot() {
    std::lock_guard<std::mutex> lock(cleared_mutex_);
    return cleared_;
  }

  /// The stored status of the record (code, owner), muted or not.
  std::string status_of(const std::string & code, const std::string & owner) {
    std::lock_guard<std::mutex> lock(store_mutex_);
    for (const auto * list : {&stored_faults_, &muted_faults_}) {
      for (const auto & fault : *list) {
        if (fault.fault_code == code && fault.reporting_sources.front() == owner) {
          return fault.status;
        }
      }
    }
    return "";
  }

  std::vector<std::pair<std::string, std::string>> get_requests_snapshot() {
    std::lock_guard<std::mutex> lock(store_mutex_);
    return get_requests_;
  }

  void expect_clears_unavailable(const RecordingFaultPlugin * plugin) {
    RoutedRequest per_code(component_fault_path(), kComponentFaultPattern);
    ASSERT_TRUE(per_code.matched());
    auto one = handlers_->clear_fault(ros2_medkit_gateway::http::TypedRequest(per_code.raw()));
    ASSERT_FALSE(one.has_value());
    EXPECT_EQ(one.error().http_status, 503);

    RoutedRequest bulk(std::string("/api/v1/components/") + kComponent + "/faults",
                       R"(/api/v1/components/([^/]+)/faults)");
    ASSERT_TRUE(bulk.matched());
    auto all = handlers_->clear_all_faults(ros2_medkit_gateway::http::TypedRequest(bulk.raw()));
    ASSERT_FALSE(all.has_value());
    EXPECT_EQ(all.error().http_status, 503);
    EXPECT_TRUE(plugin->clears.empty());
  }

  void remove_checked_list() {
    list_srv_.reset();
    auto probe = store_->create_client<ListFaultsChecked>("/" + ns_ + "/fault_manager/list_faults_checked");
    ASSERT_TRUE(medkit_test::wait_until(
        [&] {
          return !probe->service_is_ready();
        },
        5s, 20ms))
        << "ListFaultsChecked is still discoverable";
  }

  static std::string component_fault_path() {
    return std::string("/api/v1/components/") + kComponent + "/faults/" + kCode;
  }
  static constexpr const char * kComponentFaultPattern = R"(/api/v1/components/([^/]+)/faults/([^/]+))";
  static constexpr const char * kComponentBagPattern = R"(/api/v1/components/([^/]+)/bulk-data/([^/]+)/([^/]+))";
  static constexpr const char * kAppBagPattern = R"(/api/v1/apps/([^/]+)/bulk-data/([^/]+)/([^/]+))";

  static inline int test_counter_ = 0;
  CorsConfig cors_{};
  AuthConfig auth_{};
  TlsConfig tls_{};
  std::string ns_;
  std::filesystem::path bag_dir_;
  std::shared_ptr<GatewayNode> node_;
  std::shared_ptr<rclcpp::Node> store_;
  rclcpp::Service<ListFaultsChecked>::SharedPtr list_srv_;
  rclcpp::Service<GetFaultChecked>::SharedPtr get_srv_;
  rclcpp::Service<ros2_medkit_msgs::srv::ClearFault>::SharedPtr clear_srv_;
  rclcpp::Service<GetRosbag>::SharedPtr rosbag_srv_;
  rclcpp::Service<ListRosbags>::SharedPtr list_rosbags_srv_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_;

  std::atomic<bool> storage_failed_{false};
  std::mutex store_mutex_;
  std::vector<ros2_medkit_msgs::msg::Fault> stored_faults_;
  std::vector<ros2_medkit_msgs::msg::Fault> muted_faults_;
  std::vector<Recording> recordings_;
  std::vector<std::pair<std::string, std::string>> get_requests_;
  std::atomic<bool> last_include_muted_{false};

  std::mutex cleared_mutex_;
  std::vector<std::pair<std::string, std::string>> cleared_;
  std::unique_ptr<HandlerContext> ctx_;
  std::unique_ptr<FaultHandlers> handlers_;
  std::unique_ptr<BulkDataHandlers> bulk_handlers_;

 private:
  void seed_entities() {
    App a;
    a.id = kHostedApp;
    a.component_id = kComponent;
    a.external = true;
    App b;
    b.id = kOtherApp;
    b.component_id = kComponent;
    b.external = true;
    Component c;
    c.id = kComponent;
    c.external = true;
    auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
    cache.update_all({}, {c}, {a, b}, {});
  }
};

// @verifies REQ_INTEROP_014
TEST_F(PluginClearOwnerTest, ProjectedPeerDetailRequiresASuccessfulLocalLookup) {
  auto * plugin = seed_topology();
  plugin->manager_backed = true;
  // Only the projection has this code, as on a merged component whose peer reported it.
  plugin->listed_items_ = json::array({json{{"code", kCode}}});
  ASSERT_TRUE(wait_for_store());
  RoutedRequest req(component_fault_path(), kComponentFaultPattern, "GET");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());
  auto peer = handlers_->get_fault(typed);
  ASSERT_TRUE(peer.has_value()) << peer.error().message;

  storage_failed_.store(true);
  auto failed = handlers_->get_fault(typed);
  ASSERT_FALSE(failed.has_value());
  EXPECT_EQ(failed.error().http_status, 503);
}

// @verifies REQ_INTEROP_014, REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, UnreadableOwnersBlockBothPluginClears) {
  auto * plugin = seed_topology();
  plugin->listed_items_ = json::array({json{{"code", kCode}}});
  plugin->fail_if_called = true;
  store_record(kCode, kHostedApp);
  ASSERT_TRUE(wait_for_store());
  storage_failed_.store(true);

  expect_clears_unavailable(plugin);
}

// A component owns the records its hosted apps reported. The clear the plugin
// receives has to name that app, because that is the record the gateway
// resolved. Handing it the component id addresses a record no source owns.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, ComponentClearHandsTheHostedAppsOwnerToThePlugin) {
  auto * plugin = seed_topology();
  store_record(kCode, kHostedApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/components/") + kComponent + "/faults/" + kCode,
                    R"(/api/v1/components/([^/]+)/faults/([^/]+))");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 1u);
  EXPECT_EQ(plugin->clears[0].entity_id, kComponent);
  EXPECT_EQ(plugin->clears[0].fault_code, kCode);
  EXPECT_EQ(plugin->clears[0].owner, kHostedApp) << "the clear must name the record's owner, not the entity in the URL";
}

// The app route resolves to its own record, so owner and entity coincide there.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, AppClearHandsItsOwnOwnerToThePlugin) {
  auto * plugin = seed_topology();
  store_record(kCode, kHostedApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/apps/") + kHostedApp + "/faults/" + kCode,
                    R"(/api/v1/apps/([^/]+)/faults/([^/]+))");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 1u);
  EXPECT_EQ(plugin->clears[0].owner, kHostedApp);
}

// Two hosted apps report the code, so the component's URL covers both records
// and the plugin clears each with its own owner.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, ComponentClearHandsEachRecordsOwnerToThePlugin) {
  auto * plugin = seed_topology();
  store_record(kCode, kHostedApp);
  store_record(kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/components/") + kComponent + "/faults/" + kCode,
                    R"(/api/v1/components/([^/]+)/faults/([^/]+))");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 2u);
  // Ordered by owner.
  EXPECT_EQ(plugin->clears[0].owner, std::min<std::string>(kHostedApp, kOtherApp));
  EXPECT_EQ(plugin->clears[1].owner, std::max<std::string>(kHostedApp, kOtherApp));
}

// The bulk clear walks the plugin's own listing, and each item names its own
// record. Sending the entity id for all of them clears one owner's record at
// most and silently misses the rest.
// @verifies REQ_INTEROP_014
TEST_F(PluginClearOwnerTest, ComponentBulkClearSendsEachRecordsOwnOwner) {
  auto * plugin = seed_topology();
  plugin->listed_items_ = json::array({
      json{{"code", kCode}, {"source_id", kHostedApp}},
      json{{"code", kCode}, {"source_id", kOtherApp}},
  });
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/components/") + kComponent + "/faults",
                    R"(/api/v1/components/([^/]+)/faults)");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_all_faults(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 2u);
  std::set<std::string> owners{plugin->clears[0].owner, plugin->clears[1].owner};
  EXPECT_EQ(owners, (std::set<std::string>{kHostedApp, kOtherApp}))
      << "each item's own source_id must travel with its clear";
}

// The correlation engine mutes a symptom to keep it out of the default listing.
// That is a display decision, not an unaddressing: the record still exists and
// its entity could read and clear it before. resolve_scoped_fault resolving out
// of a listing that excludes muted records 404s it instead.
//
// The topology here is deliberately NOT plugin-owned, so the route takes the
// native fault-manager path and resolve_scoped_fault is the function under test.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, ResolutionKeepsAMutedRecordAddressable) {
  seed_native_topology();
  store_muted_record(kCode, kHostedApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/apps/") + kHostedApp + "/faults/" + kCode,
                    R"(/api/v1/apps/([^/]+)/faults/([^/]+))");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << "a muted record must stay addressable: " << result.error().message;
  const auto cleared = cleared_snapshot();
  ASSERT_EQ(cleared.size(), 1u) << "the muted record was never cleared";
  EXPECT_EQ(cleared[0].first, kCode);
  EXPECT_EQ(cleared[0].second, kHostedApp) << "the clear must carry the muted record's owner";
}

// The same route on an unmuted record, so the muted case above is not simply
// passing because the harness serves everything regardless of the flag.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, ResolutionClearsAnUnmutedRecordWithItsOwner) {
  seed_native_topology();
  store_record(kCode, kHostedApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/apps/") + kHostedApp + "/faults/" + kCode,
                    R"(/api/v1/apps/([^/]+)/faults/([^/]+))");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  const auto cleared = cleared_snapshot();
  ASSERT_EQ(cleared.size(), 1u);
  EXPECT_EQ(cleared[0].second, kHostedApp);
}

// A manager that only exposes older services may own the record. The plugin
// cannot safely clear it without the owner and lock checks.
// @verifies REQ_INTEROP_014, REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, MissingCheckedListBlocksClearsWithManagerPresent) {
  auto * plugin = seed_topology();
  plugin->listed_items_ = json::array({json{{"code", kCode}}});
  plugin->fail_if_called = true;
  store_record(kCode, kHostedApp);
  ASSERT_TRUE(wait_for_store());
  remove_checked_list();
  expect_clears_unavailable(plugin);
}

// @verifies REQ_INTEROP_014, REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, IndependentProviderResolvesDetailAndClearWithoutManager) {
  auto * plugin = seed_topology();
  get_srv_.reset();
  clear_srv_.reset();
  rosbag_srv_.reset();
  list_rosbags_srv_.reset();
  remove_checked_list();

  RoutedRequest req(component_fault_path(), kComponentFaultPattern);
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());
  auto found = handlers_->get_fault(typed);
  ASSERT_TRUE(found.has_value()) << found.error().message;

  RoutedRequest missing(std::string("/api/v1/components/") + kComponent + "/faults/UNKNOWN", kComponentFaultPattern);
  ASSERT_TRUE(missing.matched());
  auto absent = handlers_->get_fault(ros2_medkit_gateway::http::TypedRequest(missing.raw()));
  ASSERT_FALSE(absent.has_value());
  EXPECT_EQ(absent.error().http_status, 404);

  auto result = handlers_->clear_fault(typed);
  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 1u);
  EXPECT_EQ(plugin->clears[0].owner, "");
}

// The bulk clear resolves a code the fault manager holds as the per-code clear does: a shared
// record goes with its stored owner `*`, not with the source an item of the provider names.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, BulkClearSendsTheStoredOwnerOfASharedRecord) {
  auto * plugin = seed_topology();
  {
    std::lock_guard<std::mutex> lock(store_mutex_);
    auto shared = make_record(kCode, kHostedApp);
    shared.owner = "*";
    shared.reporting_sources = {kHostedApp, kOtherApp};
    stored_faults_.push_back(shared);
  }
  plugin->listed_items_ = json::array({json{{"code", kCode}, {"source_id", kOtherApp}}});
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/components/") + kComponent + "/faults",
                    R"(/api/v1/components/([^/]+)/faults)");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_all_faults(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 1u);
  EXPECT_EQ(plugin->clears[0].owner, "*") << "the per-code clear sends the shared record's stored owner";
}

// The positive control for the case above, on the same fixture and the same
// stub: with ListFaultsChecked answering, the same request reaches the provider with
// the owner the gateway resolved. So the silence above is the route refusing,
// not a harness that never reaches the provider.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, PluginClearReachesTheProviderWhenTheFaultManagerAnswers) {
  auto * plugin = seed_topology();
  store_record(kCode, kHostedApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(component_fault_path(), kComponentFaultPattern);
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 1u);
  EXPECT_EQ(plugin->clears[0].owner, kHostedApp);
}

// A provider that predates the owner-aware clear overrides only the
// two-argument clear_fault. It must still compile against these headers and
// still receive the clear the gateway resolved, through the default
// clear_fault_record, which hands it the entity and the code as before.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, ATwoArgumentClearProviderStillReceivesTheClear) {
  auto * plugin = seed_plugin_topology<TwoArgumentClearPlugin>();
  store_record(kCode, kHostedApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(component_fault_path(), kComponentFaultPattern);
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_TRUE(std::holds_alternative<FaultClearResult>(*result)) << "the plugin's acknowledgement is the answer";
  ASSERT_EQ(plugin->clears.size(), 1u) << "the two-argument clear_fault never received the clear";
  EXPECT_EQ(plugin->clears[0].entity_id, kComponent);
  EXPECT_EQ(plugin->clears[0].fault_code, kCode);
}

// ---------------------------------------------------------------------------
// Muted records under a code in the URL.
//
// Every per-entity fault list leaves muted records out. The per-code fault
// routes act on every record of the code, muted or not. A recording URL
// carrying a code resolves it over the records the list shows first, then the
// muted ones. Each route gets its own case, because each reads the fault
// manager on its own.
// ---------------------------------------------------------------------------

// The component's list shows tank's record only, because pump's record of the
// same code is muted. The per-code DELETE still clears every record of the code
// under the component, the muted one too.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, NativeComponentClearTakesTheMutedRecordToo) {
  seed_native_topology();
  store_record(kCode, kHostedApp);
  store_muted_record(kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(component_fault_path(), kComponentFaultPattern);
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  EXPECT_TRUE(std::holds_alternative<ros2_medkit_gateway::http::NoContent>(*result));
  auto cleared = cleared_snapshot();
  std::sort(cleared.begin(), cleared.end());
  ASSERT_EQ(cleared.size(), 2u) << "both records of the code are cleared";
  EXPECT_EQ(cleared[0], std::make_pair(std::string(kCode), std::min<std::string>(kHostedApp, kOtherApp)));
  EXPECT_EQ(cleared[1], std::make_pair(std::string(kCode), std::max<std::string>(kHostedApp, kOtherApp)));
}

// The same scenario on a plugin-owned component: the plugin clear reads the
// fault manager on its own, so it needs its own case.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, PluginComponentClearTakesTheMutedRecordToo) {
  auto * plugin = seed_topology();
  store_record(kCode, kHostedApp);
  store_muted_record(kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(component_fault_path(), kComponentFaultPattern);
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 2u) << "the plugin must be handed each record's owner";
  EXPECT_EQ(plugin->clears[0].owner, std::min<std::string>(kHostedApp, kOtherApp));
  EXPECT_EQ(plugin->clears[1].owner, std::max<std::string>(kHostedApp, kOtherApp));
}

// A muted record with no shown record of its code is still the record the code
// names, and the detail route serves it with its owner.
// @verifies REQ_INTEROP_013
TEST_F(PluginClearOwnerTest, AMutedRecordAloneIsServedOnTheDetailRoute) {
  seed_native_topology();
  store_muted_record(kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(component_fault_path(), kComponentFaultPattern, "GET");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->get_fault(typed);

  ASSERT_TRUE(result.has_value()) << "a muted record must stay addressable: " << result.error().message;
  EXPECT_EQ(result->content["x-medkit"]["owner"], kOtherApp);
  const auto reads = get_requests_snapshot();
  ASSERT_EQ(reads.size(), 1u);
  EXPECT_EQ(reads[0].second, kOtherApp) << "the enriched read must be addressed to the muted record's owner";
}

// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, AMutedRecordAloneIsClearedOnTheNativeRoute) {
  seed_native_topology();
  store_muted_record(kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(component_fault_path(), kComponentFaultPattern);
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << "a muted record must stay addressable: " << result.error().message;
  const auto cleared = cleared_snapshot();
  ASSERT_EQ(cleared.size(), 1u);
  EXPECT_EQ(cleared[0].second, kOtherApp);
}

// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, AMutedRecordAloneReachesThePluginWithItsOwner) {
  auto * plugin = seed_topology();
  store_muted_record(kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(component_fault_path(), kComponentFaultPattern);
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 1u);
  EXPECT_EQ(plugin->clears[0].owner, kOtherApp) << "the plugin must be handed the muted record's owner";
}

// A recording URL carrying a fault code resolves that code to a record first.
// A muted record keeps its recordings, so its code still serves its bytes.
// @verifies REQ_INTEROP_072
TEST_F(PluginClearOwnerTest, AMutedRecordAloneServesItsRecordingByCode) {
  seed_native_topology();
  store_muted_record(kCode, kOtherApp);
  store_recording("rec_pump", kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/components/") + kComponent + "/bulk-data/rosbags/" + kCode,
                    kComponentBagPattern, "GET");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = bulk_handlers_->download(typed);

  ASSERT_TRUE(result.has_value()) << "a muted record's recording must stay reachable: " << result.error().message;
  EXPECT_EQ(result->filename.value_or(""), "rec_pump.mcap");
}

// A recording URL carrying a fault code serves the newest recording among the
// entity's records of the code, shown or muted.
// @verifies REQ_INTEROP_072
TEST_F(PluginClearOwnerTest, ARecordingCodeServesTheNewestRecordingShownOrMuted) {
  seed_native_topology();
  store_record(kCode, kHostedApp);
  store_muted_record(kCode, kOtherApp);
  store_recording("rec_tank", kCode, kHostedApp);
  store_recording("rec_pump", kCode, kOtherApp, kCapturedAtNs + 1);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/components/") + kComponent + "/bulk-data/rosbags/" + kCode,
                    kComponentBagPattern, "GET");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = bulk_handlers_->download(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  EXPECT_EQ(result->filename.value_or(""), "rec_pump.mcap") << "the muted record's recording is the newer one";
}

// Two muted records and no shown one: the per-code DELETE clears both.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, TwoMutedRecordsAloneAreBothCleared) {
  seed_native_topology();
  store_muted_record(kCode, kHostedApp);
  store_muted_record(kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(component_fault_path(), kComponentFaultPattern);
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  EXPECT_EQ(cleared_snapshot().size(), 2u) << "each muted record of the code is cleared";
}

// @verifies REQ_INTEROP_072
TEST_F(PluginClearOwnerTest, TwoMutedRecordsAloneServeTheNewerRecordingByCode) {
  seed_native_topology();
  store_muted_record(kCode, kHostedApp);
  store_muted_record(kCode, kOtherApp);
  store_recording("rec_tank", kCode, kHostedApp);
  store_recording("rec_pump", kCode, kOtherApp, kCapturedAtNs + 1);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/components/") + kComponent + "/bulk-data/rosbags/" + kCode,
                    kComponentBagPattern, "GET");
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = bulk_handlers_->download(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  EXPECT_EQ(result->filename.value_or(""), "rec_pump.mcap");
}

// @verifies REQ_INTEROP_014, REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, ProjectedBulkClearSkipsOnlyTheMutedOwnerOfTheListedCode) {
  auto * plugin = seed_topology();
  plugin->manager_backed = true;
  plugin->listed_items_ = json::array({json{{"code", kCode}}});
  store_muted_record(kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest bulk(std::string("/api/v1/components/") + kComponent + "/faults",
                     R"(/api/v1/components/([^/]+)/faults)");
  ASSERT_TRUE(bulk.matched());
  ros2_medkit_gateway::http::TypedRequest request(bulk.raw());
  // Only a peer lists this code. The local record is muted.
  ASSERT_TRUE(handlers_->clear_all_faults(request));
  EXPECT_TRUE(plugin->clears.empty());

  // A visible local record with the same code remains eligible.
  store_record(kCode, kHostedApp);
  ASSERT_TRUE(handlers_->clear_all_faults(request));
  ASSERT_EQ(plugin->clears.size(), 1u);
  EXPECT_EQ(plugin->clears.front().owner, kHostedApp);

  RoutedRequest explicit_clear(std::string("/api/v1/apps/") + kOtherApp + "/faults/" + kCode,
                               R"(/api/v1/apps/([^/]+)/faults/([^/]+))");
  ASSERT_TRUE(explicit_clear.matched());
  ASSERT_TRUE(handlers_->clear_fault(ros2_medkit_gateway::http::TypedRequest(explicit_clear.raw())));
  ASSERT_EQ(plugin->clears.size(), 2u);
  EXPECT_EQ(plugin->clears.back().owner, kOtherApp);
}

// The bulk clear walks the entity's fault list, which leaves muted records out,
// and it always has. It clears what the list shows and leaves a muted record
// CONFIRMED. That record is not stranded: its own per-code DELETE clears it.
// @verifies REQ_INTEROP_014
TEST_F(PluginClearOwnerTest, BulkClearLeavesAMutedRecordToItsPerCodeClear) {
  seed_native_topology();
  store_record(kCode, kHostedApp);
  store_muted_record(kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest bulk(std::string("/api/v1/components/") + kComponent + "/faults",
                     R"(/api/v1/components/([^/]+)/faults)");
  ASSERT_TRUE(bulk.matched());
  auto bulk_result = handlers_->clear_all_faults(ros2_medkit_gateway::http::TypedRequest(bulk.raw()));

  ASSERT_TRUE(bulk_result.has_value()) << bulk_result.error().message;
  EXPECT_EQ(status_of(kCode, kHostedApp), "CLEARED") << "the bulk clear must clear the record the list shows";
  EXPECT_EQ(status_of(kCode, kOtherApp), "CONFIRMED") << "the bulk clear must leave the muted record alone";

  RoutedRequest per_code(std::string("/api/v1/apps/") + kOtherApp + "/faults/" + kCode,
                         R"(/api/v1/apps/([^/]+)/faults/([^/]+))");
  ASSERT_TRUE(per_code.matched());
  auto per_code_result = handlers_->clear_fault(ros2_medkit_gateway::http::TypedRequest(per_code.raw()));

  ASSERT_TRUE(per_code_result.has_value()) << per_code_result.error().message;
  EXPECT_EQ(status_of(kCode, kOtherApp), "CLEARED") << "the muted record's own per-code DELETE must clear it";
}

// Two records of one code under the component: the code serves the newer
// recording, and each descriptor id of the listing downloads that owner's bytes.
// @verifies REQ_INTEROP_072
TEST_F(PluginClearOwnerTest, TheCodeServesTheNewestAndEachListedRecordingDownloadsById) {
  seed_native_topology();
  store_record(kCode, kHostedApp);
  store_record(kCode, kOtherApp);
  store_recording("rec_tank", kCode, kHostedApp);
  store_recording("rec_pump", kCode, kOtherApp, kCapturedAtNs + 1);
  ASSERT_TRUE(wait_for_store());
  const std::string rosbags = std::string("/api/v1/components/") + kComponent + "/bulk-data/rosbags";

  RoutedRequest by_code(rosbags + "/" + kCode, kComponentBagPattern, "GET");
  ASSERT_TRUE(by_code.matched());
  auto newest = bulk_handlers_->download(ros2_medkit_gateway::http::TypedRequest(by_code.raw()));
  ASSERT_TRUE(newest.has_value()) << newest.error().message;
  EXPECT_EQ(newest->filename.value_or(""), "rec_pump.mcap");

  RoutedRequest listing(rosbags, R"(/api/v1/components/([^/]+)/bulk-data/([^/]+))", "GET");
  ASSERT_TRUE(listing.matched());
  auto listed = bulk_handlers_->list_descriptors(ros2_medkit_gateway::http::TypedRequest(listing.raw()));
  ASSERT_TRUE(listed.has_value()) << listed.error().message;
  std::vector<std::string> ids;
  for (const auto & descriptor : listed->items) {
    ids.push_back(descriptor.id);
  }
  std::sort(ids.begin(), ids.end());
  ASSERT_EQ(ids, (std::vector<std::string>{"rec_pump", "rec_tank"}));

  for (const auto & id : ids) {
    RoutedRequest by_id((rosbags + "/").append(id), kComponentBagPattern, "GET");
    ASSERT_TRUE(by_id.matched());
    auto served = bulk_handlers_->download(ros2_medkit_gateway::http::TypedRequest(by_id.raw()));
    ASSERT_TRUE(served.has_value()) << id << ": " << served.error().message;
    EXPECT_EQ(served->filename.value_or(""), id + ".mcap");
  }
}

// Two sources report one code and one of them clears its record. The
// component's detail merges both, the active one deciding the status and the
// environment data, its DELETE clears both, and the bag URL by code serves the
// newer recording of the two records, the cleared one's here.
// @verifies REQ_INTEROP_013
TEST_F(PluginClearOwnerTest, AClearedRecordLeavesTheComponentRoutesToTheActiveOne) {
  seed_native_topology();
  store_record(kCode, kHostedApp);
  store_record(kCode, kOtherApp);
  store_recording("rec_tank", kCode, kHostedApp);
  store_recording("rec_pump", kCode, kOtherApp, kCapturedAtNs + 1);
  set_status(kCode, kOtherApp, ros2_medkit_msgs::msg::Fault::STATUS_CLEARED);
  ASSERT_TRUE(wait_for_store());

  // Each route is checked on its own, so one that fails does not hide the others.
  RoutedRequest get_req(component_fault_path(), kComponentFaultPattern, "GET");
  ASSERT_TRUE(get_req.matched());
  auto got = handlers_->get_fault(ros2_medkit_gateway::http::TypedRequest(get_req.raw()));
  EXPECT_TRUE(got.has_value()) << "GET: " << got.error().message;
  if (got.has_value()) {
    EXPECT_FALSE(got->content["x-medkit"].contains("owner")) << "a merge of two records has no single owner";
    EXPECT_EQ(got->content["x-medkit"]["status_raw"], "CONFIRMED");
    EXPECT_EQ(got->content["x-medkit"]["records"].size(), 2u);
    const auto reads = get_requests_snapshot();
    ASSERT_EQ(reads.size(), 1u);
    EXPECT_EQ(reads[0].second, kHostedApp) << "the environment data comes from the active record";
  }

  RoutedRequest bag_req(component_bag_path(kCode), kComponentBagPattern, "GET");
  ASSERT_TRUE(bag_req.matched());
  auto served = bulk_handlers_->download(ros2_medkit_gateway::http::TypedRequest(bag_req.raw()));
  EXPECT_TRUE(served.has_value()) << "bag URL: " << served.error().message;
  if (served.has_value()) {
    EXPECT_EQ(served->filename.value_or(""), "rec_pump.mcap");
  }

  RoutedRequest del_req(component_fault_path(), kComponentFaultPattern);
  ASSERT_TRUE(del_req.matched());
  auto cleared = handlers_->clear_fault(ros2_medkit_gateway::http::TypedRequest(del_req.raw()));
  EXPECT_TRUE(cleared.has_value()) << "DELETE: " << cleared.error().message;
  EXPECT_EQ(cleared_snapshot().size(), cleared.has_value() ? 2u : 0u) << "the DELETE clears both records of the code";
  EXPECT_EQ(status_of(kCode, kHostedApp), "CLEARED");
}

// With every record of the code cleared, the detail is their merge, still
// cleared, and its environment data comes from one of them.
// @verifies REQ_INTEROP_013
TEST_F(PluginClearOwnerTest, TwoClearedRecordsAloneAreMerged) {
  seed_native_topology();
  store_record(kCode, kHostedApp);
  store_record(kCode, kOtherApp);
  set_status(kCode, kHostedApp, ros2_medkit_msgs::msg::Fault::STATUS_CLEARED);
  set_status(kCode, kOtherApp, ros2_medkit_msgs::msg::Fault::STATUS_CLEARED);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(component_fault_path(), kComponentFaultPattern, "GET");
  ASSERT_TRUE(req.matched());
  auto result = handlers_->get_fault(ros2_medkit_gateway::http::TypedRequest(req.raw()));

  ASSERT_TRUE(result.has_value()) << result.error().message;
  EXPECT_EQ(result->content["x-medkit"]["status_raw"], "CLEARED");
  EXPECT_EQ(result->content["x-medkit"]["records"].size(), 2u);
  EXPECT_EQ(get_requests_snapshot().size(), 1u) << "one record's environment data is read";
}

// One cleared record and nothing else: the code still names it, and the detail
// route serves it the way it always served an acknowledged fault.
// @verifies REQ_INTEROP_013
TEST_F(PluginClearOwnerTest, OneClearedRecordAloneIsServedOnTheDetailRoute) {
  seed_native_topology();
  store_record(kCode, kHostedApp);
  set_status(kCode, kHostedApp, ros2_medkit_msgs::msg::Fault::STATUS_CLEARED);
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(component_fault_path(), kComponentFaultPattern, "GET");
  ASSERT_TRUE(req.matched());
  auto result = handlers_->get_fault(ros2_medkit_gateway::http::TypedRequest(req.raw()));

  ASSERT_TRUE(result.has_value()) << "a cleared record alone stays addressable: " << result.error().message;
  EXPECT_EQ(result->content["x-medkit"]["owner"], kHostedApp);
}

// A recording belongs to the (fault code, owner) records it is attached to. Two
// owners of one code each have their own recording: each app downloads its own
// by id and gets 404 on the other's, while the component hosting both owns both.
// The 200s are the positive control for the 404s on the same harness.
// @verifies REQ_INTEROP_072
TEST_F(PluginClearOwnerTest, EachOwnerDownloadsOnlyItsOwnRecordingById) {
  seed_native_topology();
  store_record(kCode, kHostedApp);
  store_record(kCode, kOtherApp);
  store_recording("rec_tank", kCode, kHostedApp);
  store_recording("rec_pump", kCode, kOtherApp);
  ASSERT_TRUE(wait_for_store());

  EXPECT_EQ(download_status(app_bag_path(kHostedApp, "rec_tank"), kAppBagPattern), 200);
  EXPECT_EQ(download_status(app_bag_path(kHostedApp, "rec_pump"), kAppBagPattern), 404)
      << "tank must not download pump's recording of the same code";
  EXPECT_EQ(download_status(app_bag_path(kOtherApp, "rec_pump"), kAppBagPattern), 200);
  EXPECT_EQ(download_status(app_bag_path(kOtherApp, "rec_tank"), kAppBagPattern), 404)
      << "pump must not download tank's recording of the same code";
  EXPECT_EQ(download_status(component_bag_path("rec_tank"), kComponentBagPattern), 200);
  EXPECT_EQ(download_status(component_bag_path("rec_pump"), kComponentBagPattern), 200);
}

// Clearing a record keeps its owner in the entity's scope, but it does not make
// that owner the owner of another record's recording. tank cleared its record
// and still gets 404 on pump's recording, while its own recording stays served.
// @verifies REQ_INTEROP_072
TEST_F(PluginClearOwnerTest, AClearedRecordDoesNotOpenAnotherOwnersRecording) {
  seed_native_topology();
  store_record(kCode, kHostedApp);
  store_record(kCode, kOtherApp);
  store_recording("rec_tank", kCode, kHostedApp);
  store_recording("rec_pump", kCode, kOtherApp);
  set_status(kCode, kHostedApp, ros2_medkit_msgs::msg::Fault::STATUS_CLEARED);
  ASSERT_TRUE(wait_for_store());

  EXPECT_EQ(download_status(app_bag_path(kHostedApp, "rec_pump"), kAppBagPattern), 404)
      << "tank's cleared record must not authorize pump's recording";
  EXPECT_EQ(download_status(app_bag_path(kHostedApp, "rec_tank"), kAppBagPattern), 200)
      << "a cleared record keeps serving its own recording";
  EXPECT_EQ(download_status(app_bag_path(kOtherApp, "rec_tank"), kAppBagPattern), 404);
  EXPECT_EQ(download_status(app_bag_path(kOtherApp, "rec_pump"), kAppBagPattern), 200);
}

// A fault manager that is on the graph but does not answer the read in time may hold the code,
// with records locked through another entity. The clear must not go ahead as the plugin's own.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, PluginClearAnswers503WhenTheFaultManagerReadTimesOut) {
  auto * plugin = seed_topology();
  store_record(kCode, kHostedApp);
  ASSERT_TRUE(wait_for_store());
  // Swap ListFaultsChecked for one that takes requests and never answers. The old server goes first,
  // so no answer can come from it; the graph must see the new one before the clear.
  remove_checked_list();
  auto probe = store_->create_client<ListFaultsChecked>("/" + ns_ + "/fault_manager/list_faults_checked");
  list_srv_ =
      store_->create_service<ListFaultsChecked>("/" + ns_ + "/fault_manager/list_faults_checked",
                                                [](const std::shared_ptr<rmw_request_id_t> & /*header*/,
                                                   const std::shared_ptr<ListFaultsChecked::Request> & /*req*/) {});
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return probe->service_is_ready();
      },
      5s, 20ms))
      << "the silent ListFaultsChecked never became discoverable";

  RoutedRequest req(component_fault_path(), kComponentFaultPattern);
  ASSERT_TRUE(req.matched());
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_fault(typed);

  ASSERT_FALSE(result.has_value()) << "a timed-out read must not clear as the plugin's own";
  EXPECT_EQ(result.error().http_status, 503);
  EXPECT_TRUE(plugin->clears.empty());
}

// `?status=` on the bulk clear of a plugin entity picks the fault manager's records by status,
// as the fault manager path does: a pending record stays when only confirmed ones are asked for.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, BulkClearWithAStatusClearsOnlyTheHeldRecordsOfThatStatus) {
  auto * plugin = seed_topology();
  store_record(kCode, kHostedApp);
  store_record(kCode, kOtherApp);
  set_status(kCode, kOtherApp, ros2_medkit_msgs::msg::Fault::STATUS_PREFAILED);
  plugin->listed_items_ = json::array({json{{"code", kCode}, {"source_id", kHostedApp}}});
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/components/") + kComponent + "/faults",
                    R"(/api/v1/components/([^/]+)/faults)");
  ASSERT_TRUE(req.matched());
  req.add_query("status", "confirmed");
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_all_faults(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 1u);
  EXPECT_EQ(plugin->clears[0].owner, kHostedApp) << "the pending record of the other app must stay";
}

// The same filter on the provider's own items (codes the fault manager does not hold): an item
// is cleared only when its status passes, and one whose status the filter cannot place stays
// when the request names a status.
// @verifies REQ_INTEROP_015
TEST_F(PluginClearOwnerTest, BulkClearWithAStatusClearsOnlyTheProvidersItemsOfThatStatus) {
  auto * plugin = seed_topology();
  plugin->listed_items_ = json::array({
      json{{"code", "OWN_PENDING"}, {"source_id", kHostedApp}, {"status", "PREFAILED"}},
      json{{"code", "OWN_CONFIRMED"}, {"source_id", kHostedApp}, {"status", "CONFIRMED"}},
      json{{"code", "OWN_UNKNOWN"}, {"source_id", kHostedApp}},
  });
  ASSERT_TRUE(wait_for_store());

  RoutedRequest req(std::string("/api/v1/components/") + kComponent + "/faults",
                    R"(/api/v1/components/([^/]+)/faults)");
  ASSERT_TRUE(req.matched());
  req.add_query("status", "confirmed");
  ros2_medkit_gateway::http::TypedRequest typed(req.raw());

  auto result = handlers_->clear_all_faults(typed);

  ASSERT_TRUE(result.has_value()) << result.error().message;
  ASSERT_EQ(plugin->clears.size(), 1u);
  EXPECT_EQ(plugin->clears[0].fault_code, "OWN_CONFIRMED");
}

int main(int argc, char ** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
