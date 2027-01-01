// Copyright 2026 sewon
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

#include <gtest/gtest.h>
#include <medkit_test/wait_until.hpp>

#include <httplib.h>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <openssl/evp.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>
#include <set>
#include <string>
#include <string_view>
#include <thread>

#include "../src/openapi/route_registry.hpp"
#include "medkit_test/wait_until.hpp"
#include "ros2_medkit_gateway/aggregation/aggregation_manager.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_id_index.hpp"
#include "ros2_medkit_gateway/core/config.hpp"
#include "ros2_medkit_gateway/core/discovery/models/app.hpp"
#include "ros2_medkit_gateway/core/discovery/models/component.hpp"
#include "ros2_medkit_gateway/core/http/sse_client_tracker.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/fault_manager_paths.hpp"
#include "ros2_medkit_gateway/gateway_node.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"
#include "ros2_medkit_gateway/http/handlers/sse_fault_handler.hpp"
#include "ros2_medkit_msgs/msg/fault_event.hpp"

using json = nlohmann::json;
using namespace std::chrono_literals;
using ros2_medkit_gateway::App;
using ros2_medkit_gateway::AuthConfig;
using ros2_medkit_gateway::CorsConfig;
using ros2_medkit_gateway::GatewayNode;
using ros2_medkit_gateway::SSEClientTracker;
using ros2_medkit_gateway::ThreadSafeEntityCache;
using ros2_medkit_gateway::TlsConfig;
using ros2_medkit_gateway::handlers::HandlerContext;
using ros2_medkit_gateway::handlers::SSEFaultHandler;
using ros2_medkit_msgs::msg::Fault;
using ros2_medkit_msgs::msg::FaultEvent;

namespace {

FaultEvent make_fault_event(const std::string & event_type, const std::string & fault_code, int32_t sec,
                            uint32_t nanosec = 0) {
  FaultEvent event;
  event.event_type = event_type;
  event.timestamp.sec = sec;
  event.timestamp.nanosec = nanosec;
  event.fault.fault_code = fault_code;
  event.fault.description = "Synthetic SSE fault";
  event.fault.severity = Fault::SEVERITY_ERROR;
  event.fault.status = Fault::STATUS_CONFIRMED;
  event.fault.occurrence_count = 3;
  event.fault.reporting_sources = {"/apps/temp_sensor"};
  event.fault.first_occurred.sec = sec - 5;
  event.fault.last_occurred.sec = sec;
  event.fault.last_occurred.nanosec = nanosec;
  return event;
}

httplib::Request make_stream_request(const std::string & remote_addr, const std::string & last_event_id = "") {
  httplib::Request req;
  req.remote_addr = remote_addr;
  if (!last_event_id.empty()) {
    req.headers.emplace("Last-Event-ID", last_event_id);
  }
  return req;
}

std::string read_stream_once(httplib::Response & res, size_t writes_before_disconnect) {
  std::string output;
  size_t write_count = 0;

  httplib::DataSink sink;
  sink.write = [&](const char * data, size_t data_len) {
    output.append(data, data_len);
    // The id-only block a stream without Last-Event-ID opens with is not an
    // event, so it is not one of the writes a test counts.
    const std::string_view written(data, data_len);
    if (written.rfind("id: ", 0) == 0 && written.find('\n') + 2 == written.size() && written.back() == '\n' &&
        written[written.size() - 2] == '\n') {
      return true;
    }
    write_count++;
    return write_count < writes_before_disconnect;
  };
  sink.is_writable = []() {
    return true;
  };
  sink.done = []() {};
  sink.done_with_trailer = [](const httplib::Headers &) {};

  EXPECT_TRUE(static_cast<bool>(res.content_provider_));
  EXPECT_FALSE(res.content_provider_(0, 0, sink));

  return output;
}

json parse_sse_payload(const std::string & sse_frame) {
  auto data_pos = sse_frame.find("data: ");
  if (data_pos == std::string::npos) {
    ADD_FAILURE() << "Missing SSE data field in frame: " << sse_frame;
    return json::object();
  }
  auto data_end = sse_frame.find("\n\n", data_pos);
  if (data_end == std::string::npos) {
    ADD_FAILURE() << "Missing SSE frame terminator in frame: " << sse_frame;
    return json::object();
  }
  auto payload = sse_frame.substr(data_pos + 6, data_end - (data_pos + 6));
  return json::parse(payload);
}

void release_stream(httplib::Response & res, bool success = false) {
  if (res.content_provider_resource_releaser_) {
    res.content_provider_resource_releaser_(success);
    res.content_provider_resource_releaser_ = nullptr;
  }
}

}  // namespace

class SSEFaultHandlerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  void SetUp() override {
    // Per-test fault_manager namespace gives every TEST_F a unique events
    // topic (/test<N>/fault_manager/events). Without this, all tests share
    // /fault_manager/events, so a stale publisher/subscription in the same
    // DDS domain could leak messages across tests when the suite is run
    // alongside other gateway test binaries.
    const int test_id = test_counter_++;
    auto options = rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(false).parameter_overrides({
        {"server.port", 0},
        {"fault_manager.namespace", "test" + std::to_string(test_id)},
    });

    node_ = std::make_shared<GatewayNode>(options);

    // These tests inject a known entity-cache state directly (apps / node_to_app
    // via get_thread_safe_cache()) and assert on the x-medkit context the SSE
    // handler snapshots at fault-arrival time. The gateway's own discovery
    // refresh, driven by the rclcpp graph-event timer, reconciles that cache
    // back to the live ROS graph and would wipe the injected entities. Under a
    // sanitizer's wider timing window a graph-event refresh can land between the
    // injection and the fault-event delivery, dropping x-medkit. Stop the
    // refresh drivers so the injected cache is the single source of truth.
    node_->stop_discovery_refresh_for_testing();

    CorsConfig cors_config;
    AuthConfig auth_config;
    TlsConfig tls_config;

    ctx_ = std::make_unique<HandlerContext>(*node_, cors_config, auth_config, tls_config, nullptr);
    tracker_ = std::make_shared<SSEClientTracker>(4);
    handler_ = std::make_unique<SSEFaultHandler>(*ctx_, tracker_);

    publisher_node_ = std::make_shared<rclcpp::Node>("test_sse_fault_handler_publisher_" + std::to_string(test_id));
    fault_events_topic_ = ros2_medkit_gateway::build_fault_manager_events_topic(node_.get());
    fault_events_history_topic_ = ros2_medkit_gateway::build_fault_manager_events_history_topic(node_.get());
    publisher_ = publisher_node_->create_publisher<FaultEvent>(fault_events_history_topic_,
                                                               rclcpp::QoS(100).reliable().transient_local());

    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(publisher_node_);

    wait_for_subscribers();
  }

  void TearDown() override {
    if (executor_) {
      executor_->cancel();
    }
    executor_.reset();
    publisher_.reset();
    publisher_node_.reset();
    handler_.reset();
    ctx_.reset();
    node_.reset();
  }

  /// Wire id of the n-th event this handler issued (1-based). Ids start at a
  /// random point, so tests address them by position.
  std::string nth_id(uint64_t n) const {
    return std::to_string(handler_->first_event_id() + n - 1);
  }

  std::string id_line(uint64_t n) const {
    return "id: " + nth_id(n) + "\n";
  }

  void enqueue_event(const FaultEvent & event) {
    // Wait until the handler has actually consumed this event (its
    // on_fault_event ran and snapshotted the owning entity) before returning,
    // so a test that mutates the entity cache afterwards cannot race the
    // snapshot. A fixed spin budget was too short under sanitizer slowdown.
    const uint64_t before = handler_->events_received();
    publisher_->publish(event);

    for (int i = 0; i < 500; ++i) {  // up to ~5s, generous for sanitizer runs
      executor_->spin_some();
      if (handler_->events_received() > before) {
        return;
      }
      std::this_thread::sleep_for(10ms);
    }
    FAIL() << "Timed out waiting for the SSE handler to receive the published fault event";
  }

  void wait_for_subscribers() {
    for (int i = 0; i < 50; ++i) {
      executor_->spin_some();
      if (publisher_->get_subscription_count() >= 1u) {
        return;
      }
      std::this_thread::sleep_for(20ms);
    }
    FAIL() << "Timed out waiting for SSE fault handler subscription on " << fault_events_history_topic_;
  }

  void expect_idle_socket_disconnect(httplib::Server & server, X509 * trusted_cert = nullptr);

  std::shared_ptr<GatewayNode> node_;
  static inline int test_counter_ = 0;
  std::unique_ptr<HandlerContext> ctx_;
  std::shared_ptr<SSEClientTracker> tracker_;
  std::unique_ptr<SSEFaultHandler> handler_;
  std::shared_ptr<rclcpp::Node> publisher_node_;
  rclcpp::Publisher<FaultEvent>::SharedPtr publisher_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::string fault_events_topic_;
  std::string fault_events_history_topic_;
};

TEST_F(SSEFaultHandlerTest, HandleStreamSetsSseHeadersAndChunkedProvider) {
  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;

  handler_->handle_stream(req, res);

  EXPECT_EQ(res.get_header_value("Content-Type"), "text/event-stream");
  EXPECT_EQ(res.get_header_value("Cache-Control"), "no-cache");
  EXPECT_EQ(res.get_header_value("Connection"), "keep-alive");
  EXPECT_EQ(res.get_header_value("X-Accel-Buffering"), "no");
  EXPECT_TRUE(res.is_chunked_content_provider_);
  EXPECT_EQ(handler_->connected_clients(), 1u);

  release_stream(res);
  EXPECT_EQ(handler_->connected_clients(), 0u);
}

TEST_F(SSEFaultHandlerTest, HandleStreamRejectsWhenClientLimitIsReached) {
  auto limited_tracker = std::make_shared<SSEClientTracker>(1);
  SSEFaultHandler limited_handler(*ctx_, limited_tracker);

  auto req_one = make_stream_request("127.0.0.1");
  auto req_two = make_stream_request("127.0.0.2");
  httplib::Response res_one;
  httplib::Response res_two;

  limited_handler.handle_stream(req_one, res_one);
  limited_handler.handle_stream(req_two, res_two);

  EXPECT_EQ(limited_handler.connected_clients(), 1u);
  EXPECT_EQ(res_two.status, 503);
  auto body = json::parse(res_two.body);
  EXPECT_EQ(body["error_code"], "service-unavailable");

  release_stream(res_one);
  EXPECT_EQ(limited_handler.connected_clients(), 0u);
}

TEST_F(SSEFaultHandlerTest, StreamReplaysBufferedEventsUsingSseFormat) {
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "TEMP_HIGH", 123, 456000000));

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);

  EXPECT_NE(output.find(id_line(1)), std::string::npos);
  EXPECT_NE(output.find("event: fault_confirmed\n"), std::string::npos);
  EXPECT_NE(output.find("data: "), std::string::npos);

  auto payload = parse_sse_payload(output);
  EXPECT_EQ(payload["event_type"], "fault_confirmed");
  EXPECT_EQ(payload["fault"]["fault_code"], "TEMP_HIGH");
  EXPECT_EQ(payload["fault"]["severity_label"], "ERROR");
  EXPECT_DOUBLE_EQ(payload["timestamp"].get<double>(), 123.456);
  EXPECT_FALSE(payload.contains("auto_cleared_codes"));  // omitted when empty

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, StreamCarriesAutoClearedCodes) {
  // A correlation cascade lists its auto-cleared symptoms only on the root
  // cause's event; the stream payload must carry them or SSE consumers never
  // learn about the cascade.
  auto event = make_fault_event(FaultEvent::EVENT_CLEARED, "ROOT_CAUSE", 80);
  event.auto_cleared_codes = {"SYMPTOM_A", "SYMPTOM_B"};
  enqueue_event(event);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  ASSERT_TRUE(payload.contains("auto_cleared_codes")) << payload.dump();
  EXPECT_EQ(payload["auto_cleared_codes"], (json::array({"SYMPTOM_A", "SYMPTOM_B"})));

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, LastEventIdReplaysOnlyMissedBufferedEvents) {
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_ONE", 100));
  enqueue_event(make_fault_event(FaultEvent::EVENT_UPDATED, "FAULT_TWO", 101));

  auto req = make_stream_request("127.0.0.1", nth_id(1));
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  EXPECT_NE(output.find(id_line(2)), std::string::npos);
  EXPECT_EQ(payload["event_type"], "fault_updated");
  EXPECT_EQ(payload["fault"]["fault_code"], "FAULT_TWO");
  EXPECT_EQ(payload["timestamp"], 101.0);
  EXPECT_EQ(output.find("stream_reset"), std::string::npos) << "a resumable id must not reset";

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, InvalidLastEventIdFallsBackToFullReplay) {
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_X", 200));

  auto req = make_stream_request("127.0.0.1", "not-a-number");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);

  EXPECT_NE(output.find(id_line(1)), std::string::npos);
  EXPECT_EQ(parse_sse_payload(output)["fault"]["fault_code"], "FAULT_X");

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, BufferedEventsAreReplayedToMultipleClients) {
  enqueue_event(make_fault_event(FaultEvent::EVENT_CLEARED, "FAULT_MULTI", 55));

  auto req_one = make_stream_request("127.0.0.1");
  auto req_two = make_stream_request("127.0.0.2");
  httplib::Response res_one;
  httplib::Response res_two;

  handler_->handle_stream(req_one, res_one);
  handler_->handle_stream(req_two, res_two);

  auto output_one = read_stream_once(res_one, 1);
  auto output_two = read_stream_once(res_two, 1);

  EXPECT_NE(output_one.find(id_line(1)), std::string::npos);
  EXPECT_NE(output_two.find(id_line(1)), std::string::npos);
  EXPECT_EQ(parse_sse_payload(output_one)["fault"]["fault_code"], "FAULT_MULTI");
  EXPECT_EQ(parse_sse_payload(output_two)["fault"]["fault_code"], "FAULT_MULTI");

  release_stream(res_one);
  release_stream(res_two);
  EXPECT_EQ(handler_->connected_clients(), 0u);
}

TEST_F(SSEFaultHandlerTest, BufferEvictsOldestEventWhenFull) {
  for (int i = 1; i <= 101; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_" + std::to_string(i), i));
  }

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);

  EXPECT_NE(output.find(id_line(2)), std::string::npos);
  EXPECT_EQ(parse_sse_payload(output)["fault"]["fault_code"], "FAULT_2");

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, BufferRotationWithNoClientsIsNotADrop) {
  // Observed on a live diagnostic box: 19,000+ "events dropped ... slow or
  // disconnected clients" with zero SSE clients ever connected. Rotating a
  // replay buffer nobody is reading loses nothing and must not be reported as
  // backpressure.
  for (int i = 1; i <= 150; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_" + std::to_string(i), i));
  }

  EXPECT_EQ(handler_->connected_clients(), 0u);
  EXPECT_EQ(handler_->dropped_events(), 0u);
}

TEST_F(SSEFaultHandlerTest, LaggingClientKeepsRareFaultWhenFlapFillsBuffer) {
  // A PLC alarm flapping on a few-second cycle used to push every other fault
  // out of the 100-entry buffer, so a client behind by more than the buffer
  // never learned the standing fault was active. Superseded flap transitions
  // are evicted before the unique standing fault - but a transition is
  // history a lagging client can never recover, so every one of those
  // evictions is honest, counted loss, never "coalesced".
  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);  // registers a cursor; never drained below

  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "PLC_COMMS_LOST", 1));
  for (int i = 0; i < 150; ++i) {
    const auto type = (i % 2 == 0) ? FaultEvent::EVENT_CLEARED : FaultEvent::EVENT_CONFIRMED;
    enqueue_event(make_fault_event(type, "TC3_ALARM_FLAP", 100 + i));
  }

  EXPECT_EQ(handler_->dropped_events(), 51u);   // 151 events, 100 kept, all losses counted
  EXPECT_EQ(handler_->coalesced_events(), 0u);  // transitions are never "no-loss" evictions

  // The client is told of the loss first, then gets what is left for it.
  auto output = read_stream_once(res, 2);
  auto reset = parse_sse_payload(output);
  EXPECT_EQ(reset["event_type"], "stream_reset");
  EXPECT_EQ(reset["dropped"], 51);
  const auto next_frame = output.find(id_line(1));
  ASSERT_NE(next_frame, std::string::npos) << output;
  EXPECT_EQ(parse_sse_payload(output.substr(next_frame))["fault"]["fault_code"], "PLC_COMMS_LOST");

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, CoalescedReplayKeepsTransitionsAndEndsOnCurrentState) {
  // Convergence contract for genuine coalescing: only fault_updated entries
  // may be silently superseded. An update storm must not push out the fault's
  // confirmation, and the last replayed frame must be the latest state.
  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);  // cursor open while the buffer is trimmed

  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FLAPPER", 200));
  for (int i = 1; i <= 149; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_UPDATED, "FLAPPER", 200 + i));
  }
  enqueue_event(make_fault_event(FaultEvent::EVENT_CLEARED, "FLAPPER", 999));

  EXPECT_GT(handler_->coalesced_events(), 0u);
  EXPECT_EQ(handler_->dropped_events(), 0u);

  // The buffer holds exactly its cap after the overflow; disconnect on the last
  // replayed frame so the loop never reaches the keepalive wait.
  auto output = read_stream_once(res, 100);

  const auto first_frame = output.find("event: ");
  ASSERT_NE(first_frame, std::string::npos);
  auto first = parse_sse_payload(output.substr(first_frame));
  EXPECT_EQ(first["event_type"], "fault_confirmed");  // the transition survived the storm

  const auto last_frame = output.rfind("event: ");
  ASSERT_NE(last_frame, std::string::npos);
  auto payload = parse_sse_payload(output.substr(last_frame));
  EXPECT_EQ(payload["fault"]["fault_code"], "FLAPPER");
  EXPECT_EQ(payload["event_type"], "fault_cleared");
  EXPECT_DOUBLE_EQ(payload["timestamp"].get<double>(), 999.0);

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, AnotherOwnersEventsDoNotSupersedeARecordsLastUpdate) {
  // A fault code names as many records as there are sources reporting it. A
  // newer event of one owner's record says nothing about another owner's record
  // of the same code, so it must not coalesce that record's last update away:
  // a lagging client would never learn that record's current state, and the
  // loss would not even be counted.
  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);  // cursor open, never drained while the buffer fills

  auto owned_by = [](FaultEvent event, const std::string & owner) {
    event.fault.owner = owner;
    event.fault.reporting_sources = {owner};
    return event;
  };
  enqueue_event(owned_by(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SHARED", 1), "/owner_a"));
  enqueue_event(owned_by(make_fault_event(FaultEvent::EVENT_UPDATED, "SHARED", 2), "/owner_a"));
  enqueue_event(owned_by(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SHARED", 3), "/owner_b"));
  for (int i = 1; i <= 148; ++i) {
    enqueue_event(owned_by(make_fault_event(FaultEvent::EVENT_UPDATED, "SHARED", 100 + i), "/owner_b"));
  }

  EXPECT_GT(handler_->coalesced_events(), 0u) << "owner_b's own superseded updates are the ones to coalesce";
  EXPECT_EQ(handler_->dropped_events(), 0u);

  auto output = read_stream_once(res, 100);
  int owner_a_updates = 0;
  for (auto pos = output.find("event: "); pos != std::string::npos; pos = output.find("event: ", pos + 1)) {
    auto payload = parse_sse_payload(output.substr(pos));
    if (payload["event_type"] == "fault_updated" &&
        payload["fault"]["reporting_sources"] == json::array({"/owner_a"})) {
      ++owner_a_updates;
      EXPECT_DOUBLE_EQ(payload["timestamp"].get<double>(), 2.0);
    }
  }
  EXPECT_EQ(owner_a_updates, 1) << "owner_a's last update was coalesced away by owner_b's events of the same code";

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, ASharedRecordsUpdatesSupersedeEachOtherWhateverSourceReportedThem) {
  // A shared record (owner "*") is one record however many sources report it.
  // Its newer update supersedes an older one even when a different source
  // reported it, so the key is the owner, not the first reporting source.
  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);  // cursor open, never drained while the buffer fills

  auto shared_from = [](FaultEvent event, const std::string & source) {
    event.fault.owner = "*";
    event.fault.reporting_sources = {source};
    return event;
  };
  enqueue_event(shared_from(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SHARED", 1), "/source_a"));
  enqueue_event(shared_from(make_fault_event(FaultEvent::EVENT_UPDATED, "SHARED", 2), "/source_a"));
  for (int i = 1; i <= 149; ++i) {
    enqueue_event(shared_from(make_fault_event(FaultEvent::EVENT_UPDATED, "SHARED", 100 + i), "/source_b"));
  }

  EXPECT_GT(handler_->coalesced_events(), 0u);
  EXPECT_EQ(handler_->dropped_events(), 0u);

  auto output = read_stream_once(res, 100);
  for (auto pos = output.find("event: "); pos != std::string::npos; pos = output.find("event: ", pos + 1)) {
    auto payload = parse_sse_payload(output.substr(pos));
    if (payload["event_type"] == "fault_updated") {
      EXPECT_NE(payload["timestamp"].get<double>(), 2.0)
          << "the shared record's update from /source_a outlived a newer update of the same record";
    }
  }

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, OwedDistinctEventsLostUnderPressureAreCountedAndLogged) {
  // The counter this PR is about: a live client is owed events, the buffer
  // overflows with distinct fault codes (nothing to coalesce), so events are
  // genuinely lost - counted, attributed to the one slow client, and WARNed
  // starting from the very first loss.
  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);  // cursor registered; never drained

  testing::internal::CaptureStderr();
  for (int i = 1; i <= 150; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "DISTINCT_" + std::to_string(i), i));
  }
  auto logs = testing::internal::GetCapturedStderr();

  EXPECT_EQ(handler_->dropped_events(), 50u);
  EXPECT_EQ(handler_->coalesced_events(), 0u);
  EXPECT_NE(logs.find("SSE fault event lost: 1 event(s) dropped total for 1 slow client(s)"), std::string::npos)
      << logs;

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, ConnectedClientIsToldOnceWhatItLost) {
  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);  // cursor registered, not read while the buffer overflows
  for (int i = 1; i <= 130; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "DISTINCT_" + std::to_string(i), i));
  }

  auto output = read_stream_once(res, 1);
  EXPECT_NE(output.find("id: " + nth_id(0) + "\nevent: stream_reset\n"), std::string::npos)
      << "the reset keeps the client's own cursor:\n"
      << output;
  auto payload = parse_sse_payload(output);
  EXPECT_EQ(payload["event_type"], "stream_reset");
  EXPECT_EQ(payload["reason"], "events_evicted");
  EXPECT_EQ(payload["dropped"], 30);
  EXPECT_EQ(payload["fault"], json::object());

  // Reported once: the next read goes on with the oldest event left.
  auto output_after = read_stream_once(res, 1);
  EXPECT_EQ(output_after.rfind(id_line(31), 0), 0u) << output_after;

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, OnlyTheClientThatWasOwedALostEventIsTold) {
  auto slow_req = make_stream_request("127.0.0.1");
  httplib::Response slow_res;
  handler_->handle_stream(slow_req, slow_res);
  for (int i = 1; i <= 100; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "DISTINCT_" + std::to_string(i), i));
  }
  auto current_req = make_stream_request("127.0.0.1", nth_id(100));
  httplib::Response current_res;
  handler_->handle_stream(current_req, current_res);
  for (int i = 101; i <= 130; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "DISTINCT_" + std::to_string(i), i));
  }
  ASSERT_EQ(handler_->dropped_events(), 30u);

  auto current_output = read_stream_once(current_res, 1);
  EXPECT_EQ(current_output.rfind(id_line(101), 0), 0u) << current_output;
  EXPECT_EQ(parse_sse_payload(read_stream_once(slow_res, 1))["dropped"], 30);

  release_stream(current_res);
  release_stream(slow_res);
}

TEST_F(SSEFaultHandlerTest, EventsEvictedWhileTheyAreBeingSentAreNotReportedLost) {
  // A batch is copied out of the buffer before it is written, so an event of it
  // that is evicted meanwhile still reaches the client.
  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);
  for (int i = 1; i <= 100; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SENT_" + std::to_string(i), i));
  }

  std::string output;
  std::size_t frames = 0;
  httplib::DataSink sink;
  sink.write = [&](const char * data, size_t data_len) {
    const std::string frame(data, data_len);
    output += frame;
    if (frame.find("event: ") == std::string::npos) {
      return true;  // the id-only block
    }
    if (++frames == 1) {
      for (int i = 101; i <= 200; ++i) {
        enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "NEXT_" + std::to_string(i), i));
      }
    }
    return frames < 101;
  };
  sink.is_writable = []() {
    return true;
  };
  ASSERT_TRUE(static_cast<bool>(res.content_provider_));
  EXPECT_FALSE(res.content_provider_(0, 0, sink));

  EXPECT_EQ(output.find("stream_reset"), std::string::npos);
  EXPECT_NE(output.find(id_line(100)), std::string::npos);
  EXPECT_NE(output.find(id_line(101)), std::string::npos);

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, HugeLastEventIdGetsStreamResetThenFullReplay) {
  // A Last-Event-ID above the newest issued id was not issued by this run (a
  // restart whose clock went back, or a bogus value). Kept as the cursor it
  // would make the stream blind; the client is told to resync instead, then
  // gets the buffer and new events.
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_OLD", 100));

  auto req = make_stream_request("127.0.0.1", "18446744073709551615");
  httplib::Response res;
  handler_->handle_stream(req, res);

  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_NEW", 101));

  auto output = read_stream_once(res, 3);
  const auto reset_pos = output.find("event: stream_reset\n");
  ASSERT_EQ(reset_pos, output.find("event: ")) << "stream_reset must be the first frame:\n" << output;
  EXPECT_EQ(output.rfind("id: " + nth_id(0) + "\n", reset_pos), 0u) << output;
  const auto reset = parse_sse_payload(output.substr(reset_pos));
  EXPECT_EQ(reset["event_type"], "stream_reset");
  EXPECT_EQ(reset["reason"], "id_unknown");
  EXPECT_TRUE(reset["fault"].is_object() && reset["fault"].empty());
  EXPECT_NE(output.find(id_line(1)), std::string::npos) << output;
  EXPECT_NE(output.find(id_line(2)), std::string::npos) << output;
  EXPECT_NE(output.find("FAULT_NEW"), std::string::npos) << output;

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, IdFromEarlierRunGetsStreamResetThenEventsSinceRestart) {
  // A client at id N reconnects to a restarted gateway that has issued
  // two events since. Ids used to restart at 1, so its cursor was clamped to
  // 2 and both events were skipped as already received.
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "BEFORE_A", 100));
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "BEFORE_B", 101));
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "BEFORE_C", 102));
  const std::string cursor_from_earlier_run = nth_id(3);

  handler_.reset();
  handler_ = std::make_unique<SSEFaultHandler>(*ctx_, tracker_);

  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "AFTER_D", 200));
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "AFTER_E", 201));

  auto req = make_stream_request("127.0.0.1", cursor_from_earlier_run);
  httplib::Response res;
  handler_->handle_stream(req, res);
  auto output = read_stream_once(res, 3);

  const auto reset_pos = output.find("event: stream_reset\n");
  ASSERT_NE(reset_pos, std::string::npos) << output;
  EXPECT_EQ(parse_sse_payload(output.substr(reset_pos))["reason"], "id_unknown");
  const auto d_pos = output.find("AFTER_D");
  const auto e_pos = output.find("AFTER_E");
  ASSERT_NE(d_pos, std::string::npos) << output;
  ASSERT_NE(e_pos, std::string::npos) << output;
  EXPECT_LT(reset_pos, d_pos);
  EXPECT_LT(d_pos, e_pos);
  release_stream(res);

  // Resuming from the reset frame's own id is a valid cursor: no second reset,
  // so a client that drops right after the reset does not loop on it.
  auto again = make_stream_request("127.0.0.1", nth_id(0));
  httplib::Response res_again;
  handler_->handle_stream(again, res_again);
  auto output_again = read_stream_once(res_again, 1);
  EXPECT_EQ(output_again.find("stream_reset"), std::string::npos) << output_again;
  EXPECT_NE(output_again.find("AFTER_D"), std::string::npos) << output_again;
  release_stream(res_again);
}

TEST_F(SSEFaultHandlerTest, IdOlderThanBufferGetsStreamResetEventsEvicted) {
  // 101 events with nobody connected: the first is rotated out. A client that
  // last saw nothing of them (cursor just before event 1) lost event 1.
  for (int i = 1; i <= 101; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_" + std::to_string(i), i));
  }

  auto req = make_stream_request("127.0.0.1", nth_id(0));
  httplib::Response res;
  handler_->handle_stream(req, res);
  auto output = read_stream_once(res, 2);
  const auto reset_pos = output.find("event: stream_reset\n");
  ASSERT_NE(reset_pos, std::string::npos) << output;
  EXPECT_EQ(parse_sse_payload(output.substr(reset_pos))["reason"], "events_evicted");
  EXPECT_NE(output.find("id: " + nth_id(1) + "\nevent: stream_reset"), std::string::npos)
      << "the reset id must sit just before the oldest buffered event:\n"
      << output;
  EXPECT_NE(output.find(id_line(2)), std::string::npos) << output;
  release_stream(res);

  // Boundary: a client that saw event 1 lost nothing.
  auto boundary = make_stream_request("127.0.0.1", nth_id(1));
  httplib::Response res_boundary;
  handler_->handle_stream(boundary, res_boundary);
  auto output_boundary = read_stream_once(res_boundary, 1);
  EXPECT_EQ(output_boundary.find("stream_reset"), std::string::npos) << output_boundary;
  EXPECT_NE(output_boundary.find(id_line(2)), std::string::npos) << output_boundary;
  release_stream(res_boundary);
}

TEST_F(SSEFaultHandlerTest, CoalescedFrontIsNotAReset) {
  // A live client owes every event, so the overflow coalesces the oldest
  // entry (an update superseded by a newer one of the same fault) instead of
  // dropping anything. A client resuming from before it lost nothing: the
  // newer state is still buffered, so it must resume, not reset.
  auto live_req = make_stream_request("127.0.0.1");
  httplib::Response live_res;
  handler_->handle_stream(live_req, live_res);

  enqueue_event(make_fault_event(FaultEvent::EVENT_UPDATED, "FLAPPER", 1));
  for (int i = 2; i <= 100; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_" + std::to_string(i), i));
  }
  enqueue_event(make_fault_event(FaultEvent::EVENT_UPDATED, "FLAPPER", 101));
  ASSERT_EQ(handler_->coalesced_events(), 1u);
  ASSERT_EQ(handler_->dropped_events(), 0u);

  auto req = make_stream_request("127.0.0.1", nth_id(0));
  httplib::Response res;
  handler_->handle_stream(req, res);
  auto output = read_stream_once(res, 1);
  EXPECT_EQ(output.find("stream_reset"), std::string::npos) << output;
  EXPECT_NE(output.find(id_line(2)), std::string::npos) << output;
  release_stream(res);
  release_stream(live_res);
}

TEST_F(SSEFaultHandlerTest, EventDroppedFromTheMiddleAboveTheCursorIsAReset) {
  // Under pressure the victim is the oldest entry a newer one supersedes,
  // which can sit behind the front: here event 2 goes while event 1 stays.
  // A client that saw event 1 missed event 2, though its id is still the
  // front's, so it must get a reset rather than a silent gap.
  auto live_req = make_stream_request("127.0.0.1");
  httplib::Response live_res;
  handler_->handle_stream(live_req, live_res);

  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "STAYS", 1));
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SUPERSEDED", 2));
  for (int i = 3; i <= 100; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_" + std::to_string(i), i));
  }
  enqueue_event(make_fault_event(FaultEvent::EVENT_CLEARED, "SUPERSEDED", 101));
  ASSERT_EQ(handler_->dropped_events(), 1u);

  auto req = make_stream_request("127.0.0.1", nth_id(1));
  httplib::Response res;
  handler_->handle_stream(req, res);
  auto output = read_stream_once(res, 2);
  const auto reset_pos = output.find("event: stream_reset\n");
  ASSERT_NE(reset_pos, std::string::npos) << output;
  EXPECT_EQ(parse_sse_payload(output.substr(reset_pos))["reason"], "events_evicted");
  EXPECT_NE(output.find("id: " + nth_id(2) + "\nevent: stream_reset"), std::string::npos)
      << "the reset id must sit at the dropped event, a cursor that resumes:\n"
      << output;
  EXPECT_NE(output.find(id_line(3)), std::string::npos) << output;
  EXPECT_EQ(output.find(id_line(1)), std::string::npos) << "events below the loss are not replayed:\n" << output;
  release_stream(res);

  // Reconnecting with the reset's own id resumes: no second reset, so a
  // client that drops right after the reset does not loop on it.
  auto again = make_stream_request("127.0.0.1", nth_id(2));
  httplib::Response res_again;
  handler_->handle_stream(again, res_again);
  auto output_again = read_stream_once(res_again, 1);
  EXPECT_EQ(output_again.find("stream_reset"), std::string::npos) << output_again;
  EXPECT_NE(output_again.find(id_line(3)), std::string::npos) << output_again;
  release_stream(res_again);

  // A client past the dropped event lost nothing.
  auto past = make_stream_request("127.0.0.1", nth_id(3));
  httplib::Response res_past;
  handler_->handle_stream(past, res_past);
  auto output_past = read_stream_once(res_past, 1);
  EXPECT_EQ(output_past.find("stream_reset"), std::string::npos) << output_past;
  EXPECT_NE(output_past.find(id_line(4)), std::string::npos) << output_past;
  release_stream(res_past);
  release_stream(live_res);
}

TEST_F(SSEFaultHandlerTest, FirstEventIdIsDrawnInRangeAndDiffersBetweenRuns) {
  std::set<uint64_t> drawn;
  for (int i = 0; i < 1000; ++i) {
    const uint64_t id = SSEFaultHandler::draw_first_event_id();
    ASSERT_GE(id, 1u);
    ASSERT_LE(id, SSEFaultHandler::kMaxFirstEventId);
    drawn.insert(id);
  }
  // 1000 draws from 2^52 values collide with odds of about 1e-10.
  EXPECT_EQ(drawn.size(), 1000u);
  EXPECT_NE(handler_->first_event_id(), SSEFaultHandler(*ctx_, tracker_).first_event_id());
}

TEST_F(SSEFaultHandlerTest, IdAboveTheNewRunsRangeGetsStreamReset) {
  // The earlier run's cursor lies above every id the new run has issued:
  // id_unknown, not a resume that would wait for an id the new run reaches
  // only much later.
  handler_.reset();
  handler_ = std::make_unique<SSEFaultHandler>(*ctx_, tracker_, std::chrono::seconds(30), 5000);
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "BEFORE", 100));
  const std::string cursor_from_earlier_run = nth_id(1);

  handler_.reset();
  handler_ = std::make_unique<SSEFaultHandler>(*ctx_, tracker_, std::chrono::seconds(30), 1000);
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "AFTER", 200));

  auto req = make_stream_request("127.0.0.1", cursor_from_earlier_run);
  httplib::Response res;
  handler_->handle_stream(req, res);
  auto output = read_stream_once(res, 2);
  const auto reset_pos = output.find("event: stream_reset\n");
  ASSERT_NE(reset_pos, std::string::npos) << output;
  EXPECT_EQ(parse_sse_payload(output.substr(reset_pos))["reason"], "id_unknown");
  EXPECT_LT(reset_pos, output.find("AFTER"));
  release_stream(res);

  // Boundaries: first - 1 is the cursor before this run's first event (a
  // resume); first - 2 was never issued by this run (a reset).
  auto before_first = make_stream_request("127.0.0.1", std::to_string(handler_->first_event_id() - 1));
  httplib::Response res_before_first;
  handler_->handle_stream(before_first, res_before_first);
  auto output_before_first = read_stream_once(res_before_first, 1);
  EXPECT_EQ(output_before_first.find("stream_reset"), std::string::npos) << output_before_first;
  EXPECT_NE(output_before_first.find("AFTER"), std::string::npos) << output_before_first;
  release_stream(res_before_first);

  auto older = make_stream_request("127.0.0.1", std::to_string(handler_->first_event_id() - 2));
  httplib::Response res_older;
  handler_->handle_stream(older, res_older);
  auto output_older = read_stream_once(res_older, 2);
  const auto older_reset = output_older.find("event: stream_reset\n");
  ASSERT_NE(older_reset, std::string::npos) << output_older;
  EXPECT_EQ(parse_sse_payload(output_older.substr(older_reset))["reason"], "id_unknown");
  release_stream(res_older);
}

TEST_F(SSEFaultHandlerTest, ReconnectAtExactlyTheNewestIdIsNotAReset) {
  // The normal reconnect of a client that is caught up.
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SEEN_A", 1));
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SEEN_B", 2));

  auto req = make_stream_request("127.0.0.1", nth_id(2));
  httplib::Response res;
  handler_->handle_stream(req, res);
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "NEW_C", 3));
  auto output = read_stream_once(res, 1);
  EXPECT_EQ(output.find("stream_reset"), std::string::npos) << output;
  EXPECT_EQ(output.find("SEEN_"), std::string::npos) << "nothing the client has is replayed:\n" << output;
  EXPECT_EQ(output.rfind(id_line(3), 0), 0u) << output;
  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, NewestIdPlusOneIsIdUnknown) {
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SEEN_A", 1));
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SEEN_B", 2));

  auto req = make_stream_request("127.0.0.1", nth_id(3));
  httplib::Response res;
  handler_->handle_stream(req, res);
  auto output = read_stream_once(res, 1);
  const auto reset_pos = output.find("event: stream_reset\n");
  ASSERT_NE(reset_pos, std::string::npos) << output;
  EXPECT_EQ(parse_sse_payload(output.substr(reset_pos))["reason"], "id_unknown");
  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, RotationPastALiveClientThatReadEverythingEvictsForALaterReconnect) {
  // A live client that has every one of the first 100 events (attached with
  // the newest id as its cursor), then 5 more arrive. Events 1-5 are below its
  // cursor: they rotate out with a client attached - no coalescing, no drop.
  // A second client that last saw nothing of them lost them: events_evicted.
  // (Reading through read_stream_once would not do: a batch moves the shared
  // cursor only once all of it is written, and its last write fails.)
  for (int i = 1; i <= 100; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_" + std::to_string(i), i));
  }
  auto live_req = make_stream_request("127.0.0.1", nth_id(100));
  httplib::Response live_res;
  handler_->handle_stream(live_req, live_res);
  for (int i = 101; i <= 105; ++i) {
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_" + std::to_string(i), i));
  }
  ASSERT_EQ(handler_->coalesced_events(), 0u);
  ASSERT_EQ(handler_->dropped_events(), 0u);

  auto req = make_stream_request("127.0.0.1", nth_id(0));
  httplib::Response res;
  handler_->handle_stream(req, res);
  auto output = read_stream_once(res, 2);
  const auto reset_pos = output.find("event: stream_reset\n");
  ASSERT_NE(reset_pos, std::string::npos) << output;
  EXPECT_EQ(parse_sse_payload(output.substr(reset_pos))["reason"], "events_evicted");
  EXPECT_NE(output.find("id: " + nth_id(5) + "\nevent: stream_reset"), std::string::npos) << output;
  EXPECT_NE(output.find(id_line(6)), std::string::npos) << output;
  release_stream(res);

  // A client that saw event 5 lost nothing.
  auto boundary = make_stream_request("127.0.0.1", nth_id(5));
  httplib::Response res_boundary;
  handler_->handle_stream(boundary, res_boundary);
  auto output_boundary = read_stream_once(res_boundary, 1);
  EXPECT_EQ(output_boundary.find("stream_reset"), std::string::npos) << output_boundary;
  release_stream(res_boundary);
  release_stream(live_res);
}

TEST_F(SSEFaultHandlerTest, StreamWithoutLastEventIdOpensWithAnIdOnlyBlock) {
  // Each response is scoped: its closure holds the client's cursor, and the
  // handler's destructor (the restart below) waits for every cursor to go.
  {
    // Empty buffer: the newest id, so a client that then sees only keepalives
    // still has a cursor.
    auto empty_req = make_stream_request("127.0.0.1");
    httplib::Response empty_res;
    handler_->handle_stream(empty_req, empty_res);
    enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FIRST", 1));
    auto empty_output = read_stream_once(empty_res, 1);
    EXPECT_EQ(empty_output.rfind("id: " + nth_id(0) + "\n\n" + id_line(1), 0), 0u) << empty_output;
    release_stream(empty_res);
  }
  {
    // Events buffered: the id just before the first one replayed.
    auto req = make_stream_request("127.0.0.1");
    httplib::Response res;
    handler_->handle_stream(req, res);
    auto output = read_stream_once(res, 1);
    EXPECT_EQ(output.rfind("id: " + nth_id(0) + "\n\n" + id_line(1), 0), 0u) << output;
    release_stream(res);
  }

  // That id is a cursor: after a restart it gets the reset, not a silent
  // replay. A client with a cursor gets no id-only block.
  const std::string cursor = nth_id(0);
  handler_.reset();
  handler_ = std::make_unique<SSEFaultHandler>(*ctx_, tracker_);
  auto after_restart = make_stream_request("127.0.0.1", cursor);
  httplib::Response res_after;
  handler_->handle_stream(after_restart, res_after);
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "WHILE_DOWN", 2));
  auto output_after = read_stream_once(res_after, 1);
  EXPECT_EQ(output_after.rfind("id: " + nth_id(0) + "\nevent: stream_reset", 0), 0u) << output_after;
  EXPECT_EQ(parse_sse_payload(output_after)["reason"], "id_unknown");
  release_stream(res_after);
}

TEST_F(SSEFaultHandlerTest, NegativeLastEventIdFallsBackToFullReplay) {
  // std::stoull accepts "-1" and wraps it to UINT64_MAX; the parser must
  // reject it as malformed so the client gets the full replay instead of a
  // blind stream.
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "FAULT_NEG", 300));

  auto req = make_stream_request("127.0.0.1", "-1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  EXPECT_NE(output.find(id_line(1)), std::string::npos);
  EXPECT_EQ(parse_sse_payload(output)["fault"]["fault_code"], "FAULT_NEG");

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, StreamSanitizesNewlinesInEventType) {
  enqueue_event(make_fault_event("fault_confirmed\nretry: 0\r\nevent: injected", "FAULT_SANITIZED", 300));

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  EXPECT_NE(output.find("event: fault_confirmedretry: 0event: injected\n"), std::string::npos);
  EXPECT_EQ(output.find("\nretry: 0\r\n"), std::string::npos);
  EXPECT_EQ(output.find("\nevent: injected\n"), std::string::npos);
  EXPECT_EQ(payload["event_type"], "fault_confirmedretry: 0event: injected");

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, StreamSendsKeepaliveCommentAfterTimeout) {
  auto fast_tracker = std::make_shared<SSEClientTracker>(1);
  SSEFaultHandler fast_handler(*ctx_, fast_tracker, 10ms);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  fast_handler.handle_stream(req, res);

  auto output = read_stream_once(res, 1);

  // The id-only block a stream without Last-Event-ID opens with, then the
  // keepalive.
  EXPECT_EQ(output, "id: " + std::to_string(fast_handler.first_event_id() - 1) + "\n\n:keepalive\n\n");

  release_stream(res);
  EXPECT_EQ(fast_handler.connected_clients(), 0u);
}

TEST_F(SSEFaultHandlerTest, DisconnectChecksDoNotShortenKeepaliveInterval) {
  constexpr auto interval = 750ms;
  auto tracker = std::make_shared<SSEClientTracker>(1);
  SSEFaultHandler handler(*ctx_, tracker, interval);

  httplib::Response res;
  handler.handle_stream(make_stream_request("127.0.0.1"), res);

  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(read_stream_once(res, 1), "id: " + std::to_string(handler.first_event_id() - 1) + "\n\n:keepalive\n\n");
  EXPECT_GE(std::chrono::steady_clock::now() - start, interval);
  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, NonPositiveKeepaliveOverrideLogsWarning) {
  testing::internal::CaptureStderr();
  {
    auto warn_tracker = std::make_shared<SSEClientTracker>(1);
    SSEFaultHandler warn_handler(*ctx_, warn_tracker, 0ms);
  }
  auto logs = testing::internal::GetCapturedStderr();

  EXPECT_NE(logs.find("Non-positive SSE keepalive override"), std::string::npos);
}

TEST_F(SSEFaultHandlerTest, StreamOmitsXMedkitWhenNoMatchingApp) {
  // Empty cache: no app owns the reporting source ("/apps/temp_sensor"), so
  // the ``x-medkit`` payload extension is not emitted (consumer falls back to
  // discovery).
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "NO_OWNER", 10));

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  EXPECT_FALSE(payload.contains("x-medkit"));

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, StreamEmitsXMedkitForRuntimeApp) {
  // A runtime app bound to the reporting node owns the fault, so the
  // ``x-medkit`` payload extension points consumers straight at
  // /apps/temp_sensor/bulk-data/rosbags/<fault_code>.
  App app;
  app.id = "temp_sensor";
  app.name = "temp_sensor";
  app.source = "heuristic";
  app.bound_fqn = "/apps/temp_sensor";
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_apps({app});

  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "WITH_OWNER", 20));

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  ASSERT_TRUE(payload.contains("x-medkit")) << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["entity_type"], "apps");
  EXPECT_EQ(payload["x-medkit"]["entity_id"], "temp_sensor");

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, StreamEmitsXMedkitForManifestApp) {
  // A manifest app id can differ from its node name (here "diagnostic-bridge"
  // with a hyphen, the FQN/id naming mismatch called out in #380). Ownership
  // follows the bound FQN, so no node -> app index is needed: manifest_only
  // discovery builds none.
  App app;
  app.id = "diagnostic-bridge";
  app.name = "diagnostic_bridge";
  app.source = "manifest";
  app.bound_fqn = "/bridge/diagnostic_bridge";
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_apps({app});

  auto event = make_fault_event(FaultEvent::EVENT_CONFIRMED, "BRIDGE_FAULT", 30);
  event.fault.reporting_sources = {"/bridge/diagnostic_bridge"};
  enqueue_event(event);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  ASSERT_TRUE(payload.contains("x-medkit")) << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["entity_type"], "apps");
  EXPECT_EQ(payload["x-medkit"]["entity_id"], "diagnostic-bridge");

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, StreamNamesOwnerOfSubPathSourceNotNamesake) {
  // "/x/detector/goal_status" is a path child of the detector node, so the
  // detector app lists the fault. The app named "goal_status" does not, and
  // its rosbag address would answer 404.
  App detector;
  detector.id = "detector-app";
  detector.name = "detector";
  detector.source = "manifest";
  detector.bound_fqn = "/x/detector";
  App namesake;
  namesake.id = "goal_status";
  namesake.name = "goal_status";
  namesake.source = "heuristic";
  namesake.bound_fqn = "/z/goal_status";
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_apps({detector, namesake});

  auto event = make_fault_event(FaultEvent::EVENT_CONFIRMED, "SUB_PATH", 35);
  event.fault.reporting_sources = {"/x/detector/goal_status"};
  enqueue_event(event);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  ASSERT_TRUE(payload.contains("x-medkit")) << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["entity_type"], "apps");
  EXPECT_EQ(payload["x-medkit"]["entity_id"], "detector-app");

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, StreamSnapshotsEntityContextAtEnqueue) {
  // The core design claim of #380: entity resolution is pinned at enqueue
  // time so a discovery refresh between enqueue and stream replay cannot
  // flip the entity reported to consumers. Enqueue with a matching App in
  // the cache, then mutate the cache to remove it, then replay - the
  // x-medkit object must still reflect the snapshot.
  App app;
  app.id = "temp_sensor";
  app.name = "temp_sensor";
  app.source = "heuristic";
  app.bound_fqn = "/apps/temp_sensor";
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_apps({app});

  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SNAPSHOTTED", 50));

  // Discovery refresh: remove the App. Without snapshot-at-enqueue, a
  // replay would now see an empty cache and omit x-medkit.
  cache.update_apps({});

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  ASSERT_TRUE(payload.contains("x-medkit")) << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["entity_type"], "apps");
  EXPECT_EQ(payload["x-medkit"]["entity_id"], "temp_sensor");

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, StreamOmitsXMedkitForAnOwnerNoAppHolds) {
  // "/z/goal_status_x" shares a name prefix with "/z/goal_status" but is not
  // a path child of it, so no app lists the record. Naming one would send the
  // consumer to a rosbag address that answers 404.
  App detector;
  detector.id = "detector-app";
  detector.name = "detector";
  detector.bound_fqn = "/x/detector";
  App goal;
  goal.id = "goal_status";
  goal.name = "goal_status";
  goal.bound_fqn = "/z/goal_status";
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_apps({detector, goal});

  auto event = make_fault_event(FaultEvent::EVENT_UPDATED, "PREFIX_ONLY", 60);
  event.fault.reporting_sources = {"/z/goal_status_x"};
  enqueue_event(event);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  EXPECT_FALSE(payload.contains("x-medkit")) << payload.dump();

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, StreamResolvesRuntimeCollisionRenamedApp) {
  // Runtime discovery renames collision-prone nodes to <ns_prefix>_<name>
  // (see ros2_runtime_introspection.cpp). The owner is found by its bound
  // FQN, so the renamed id needs no rule of its own.
  App app;
  app.id = "bridge_diagnostic_bridge";
  app.name = "diagnostic_bridge";
  app.source = "heuristic";
  app.bound_fqn = "/bridge/diagnostic_bridge";
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_apps({app});

  auto event = make_fault_event(FaultEvent::EVENT_CONFIRMED, "COLLISION", 70);
  event.fault.reporting_sources = {"/bridge/diagnostic_bridge"};
  enqueue_event(event);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  ASSERT_TRUE(payload.contains("x-medkit")) << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["entity_id"], "bridge_diagnostic_bridge");

  release_stream(res);
}

// An external app owns its record under its bare SOVD id, which is not a ROS
// node FQN. That id is the app's owned source, so the app is named.
TEST_F(SSEFaultHandlerTest, StreamResolvesABareExternalAppId) {
  App app;
  app.id = "plc_process";
  app.name = "process";
  app.source = "plugin";
  app.external = true;
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_apps({app});

  auto event = make_fault_event(FaultEvent::EVENT_CONFIRMED, "PROCESS_LEVEL_HIGH", 72);
  event.fault.reporting_sources = {"plc_process"};
  enqueue_event(event);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto payload = parse_sse_payload(read_stream_once(res, 1));

  ASSERT_TRUE(payload.contains("x-medkit")) << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["entity_type"], "apps");
  EXPECT_EQ(payload["x-medkit"]["entity_id"], "plc_process");

  release_stream(res);
}

// A protocol bridge raises its link faults under the component's own id. The
// hint must name the component, because that is the entity whose fault routes
// serve the record.
TEST_F(SSEFaultHandlerTest, StreamResolvesABareExternalComponentId) {
  ros2_medkit_gateway::Component component;
  component.id = "line_controller";
  component.name = "Line Controller";
  component.source = "plugin";
  component.external = true;
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_all({}, {component}, {}, {});

  auto event = make_fault_event(FaultEvent::EVENT_CONFIRMED, "DEVICE_COMMS_LOST", 73);
  event.fault.reporting_sources = {"line_controller"};
  enqueue_event(event);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto payload = parse_sse_payload(read_stream_once(res, 1));

  ASSERT_TRUE(payload.contains("x-medkit")) << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["entity_type"], "components");
  EXPECT_EQ(payload["x-medkit"]["entity_id"], "line_controller");

  release_stream(res);
}

// A path below an external component's id belongs to the component too, the
// rule its fault routes list the record by.
TEST_F(SSEFaultHandlerTest, StreamResolvesASubPathOfAnExternalComponent) {
  ros2_medkit_gateway::Component component;
  component.id = "line_controller";
  component.name = "Line Controller";
  component.source = "plugin";
  component.external = true;
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_all({}, {component}, {}, {});

  auto event = make_fault_event(FaultEvent::EVENT_CONFIRMED, "SLOT_FAULT", 75);
  event.fault.reporting_sources = {"line_controller/slot_1"};
  enqueue_event(event);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto payload = parse_sse_payload(read_stream_once(res, 1));

  ASSERT_TRUE(payload.contains("x-medkit")) << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["entity_type"], "components");
  EXPECT_EQ(payload["x-medkit"]["entity_id"], "line_controller");

  release_stream(res);
}

// Only an external component claims its bare id as a reporting source. A
// runtime host component never does, and naming it would point the consumer at
// an entity whose own fault routes drop the record.
TEST_F(SSEFaultHandlerTest, StreamDoesNotNameANonExternalComponent) {
  ros2_medkit_gateway::Component component;
  component.id = "runtime_host";
  component.name = "runtime host";
  component.source = "heuristic";
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_all({}, {component}, {}, {});

  auto event = make_fault_event(FaultEvent::EVENT_CONFIRMED, "HOST_FAULT", 74);
  event.fault.reporting_sources = {"runtime_host"};
  enqueue_event(event);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto payload = parse_sse_payload(read_stream_once(res, 1));

  EXPECT_FALSE(payload.contains("x-medkit")) << payload.dump();

  release_stream(res);
}

// The relay queues a peer's event under the same supersede key as a local one: the record's
// owner, or its first reporting source. With the code alone, two records of one per_source code
// on one peer would collapse into one event under backpressure.
TEST(SSEFaultHandlerRelayTest, RelayedEventKeepsTheFieldsThatNameItsRecord) {
  const auto payload = json::parse(R"({"event_type":"fault_updated","fault":{"fault_code":"PS","owner":"/a",)"
                                   R"("reporting_sources":["/a",7]},"auto_cleared_codes":["S",1]})");
  const auto record = SSEFaultHandler::relayed_fault_event(payload, "fault");
  EXPECT_EQ(record.event_type, "fault_updated");
  EXPECT_EQ(record.fault.fault_code, "PS");
  EXPECT_EQ(record.fault.owner, "/a");
  EXPECT_EQ(record.fault.reporting_sources, std::vector<std::string>{"/a"}) << "non-strings are skipped";
  EXPECT_EQ(record.auto_cleared_codes, std::vector<std::string>{"S"});

  // A peer that sends no owner: the first reporting source names the record.
  const auto no_owner = SSEFaultHandler::relayed_fault_event(
      json::parse(R"({"fault":{"fault_code":"PS","owner":3,"reporting_sources":["/b"]}})"), "fault_confirmed");
  EXPECT_EQ(no_owner.event_type, "fault_confirmed");
  EXPECT_TRUE(no_owner.fault.owner.empty());
  EXPECT_EQ(no_owner.fault.reporting_sources, std::vector<std::string>{"/b"});
}

TEST_F(SSEFaultHandlerTest, RelayedPeerEventNamesTheEntityAsItIsServedHere) {
  // A peer whose stream sends one fault event, attributed by that peer to its
  // App `shared`, and then stays open until the test ends it.
  std::mutex stream_mutex;
  std::condition_variable stream_cv;
  bool closing = false;
  httplib::Server peer;
  peer.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  peer.Get("/api/v1/faults/stream", [&](const httplib::Request &, httplib::Response & res) {
    res.set_chunked_content_provider("text/event-stream", [&](size_t offset, httplib::DataSink & sink) {
      if (offset == 0) {
        const std::string frame =
            "id: 7\nevent: fault_confirmed\ndata: "
            R"({"event_type":"fault_confirmed","fault":{"fault_code":"RELAYED"},)"
            R"("x-medkit":{"entity_type":"apps","entity_id":"shared"}})"
            "\n\n";
        sink.write(frame.data(), frame.size());
      }
      std::unique_lock<std::mutex> lock(stream_mutex);
      stream_cv.wait(lock, [&closing] {
        return closing;
      });
      return false;
    });
  });
  const int peer_port = peer.bind_to_any_port("127.0.0.1");
  std::thread peer_thread([&peer]() {
    peer.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  peer.wait_until_ready();

  ros2_medkit_gateway::AggregationConfig agg_config;
  agg_config.enabled = true;
  agg_config.timeout_ms = 2000;
  ros2_medkit_gateway::AggregationConfig::PeerConfig peer_config;
  peer_config.url = "http://127.0.0.1:" + std::to_string(peer_port);
  peer_config.name = "peer_a";
  agg_config.peers.push_back(peer_config);
  ros2_medkit_gateway::AggregationManager aggregation(agg_config);
  aggregation.check_all_health();
  ASSERT_EQ(aggregation.healthy_peer_endpoints().size(), 1u);
  ctx_->set_aggregation_manager(&aggregation);

  // The merge served the peer's `shared` as `peer_a__shared`: here `shared`
  // names a local App, or nothing.
  App renamed;
  renamed.id = "peer_a__shared";
  renamed.name = "peer_a__shared";
  renamed.original_id = "shared";
  renamed.source = "peer:peer_a";
  renamed.contributors = {"peer:peer_a"};
  auto index = std::make_shared<const ros2_medkit_gateway::PeerIdIndex>(
      ros2_medkit_gateway::make_peer_id_index({}, {}, {renamed}, {}, {}));
  auto & cache = const_cast<ThreadSafeEntityCache &>(node_->get_thread_safe_cache());
  cache.update_all({}, {}, {renamed}, {}, {}, index);

  // The client attaching opens the relay; its first frame is the peer's event.
  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);
  auto payload = parse_sse_payload(read_stream_once(res, 1));

  EXPECT_EQ(payload["fault"]["fault_code"], "RELAYED") << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["entity_type"], "apps") << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["entity_id"], "peer_a__shared") << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["peer"], "peer_a") << payload.dump();

  {
    std::lock_guard<std::mutex> lock(stream_mutex);
    closing = true;
  }
  stream_cv.notify_all();
  release_stream(res);
  ctx_->set_aggregation_manager(nullptr);
  peer.stop();
  peer_thread.join();
}

TEST_F(SSEFaultHandlerTest, RelayedPeerStreamResetReachesTheClientWithThePeer) {
  // A restarted peer answers the relay's old cursor with stream_reset. The
  // client of this gateway lost that peer's events too, so it must see it.
  std::mutex stream_mutex;
  std::condition_variable stream_cv;
  bool closing = false;
  httplib::Server peer;
  peer.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  peer.Get("/api/v1/faults/stream", [&](const httplib::Request &, httplib::Response & res) {
    res.set_chunked_content_provider("text/event-stream", [&](size_t offset, httplib::DataSink & sink) {
      if (offset == 0) {
        const std::string frame =
            "id: 41\nevent: stream_reset\ndata: "
            R"({"event_type":"stream_reset","fault":{},"timestamp":1.0,"reason":"id_unknown"})"
            "\n\n";
        sink.write(frame.data(), frame.size());
      }
      std::unique_lock<std::mutex> lock(stream_mutex);
      stream_cv.wait(lock, [&closing] {
        return closing;
      });
      return false;
    });
  });
  const int peer_port = peer.bind_to_any_port("127.0.0.1");
  std::thread peer_thread([&peer]() {
    peer.listen_after_bind();
  });
  peer.wait_until_ready();

  ros2_medkit_gateway::AggregationConfig agg_config;
  agg_config.enabled = true;
  agg_config.timeout_ms = 2000;
  ros2_medkit_gateway::AggregationConfig::PeerConfig peer_config;
  peer_config.url = "http://127.0.0.1:" + std::to_string(peer_port);
  peer_config.name = "peer_a";
  agg_config.peers.push_back(peer_config);
  ros2_medkit_gateway::AggregationManager aggregation(agg_config);
  aggregation.check_all_health();
  ASSERT_EQ(aggregation.healthy_peer_endpoints().size(), 1u);
  ctx_->set_aggregation_manager(&aggregation);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);
  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  EXPECT_NE(output.find("event: stream_reset\n"), std::string::npos) << output;
  EXPECT_NE(output.find(id_line(1)), std::string::npos) << "relayed under this gateway's id:\n" << output;
  EXPECT_EQ(payload["reason"], "id_unknown") << payload.dump();
  EXPECT_EQ(payload["x-medkit"]["peer"], "peer_a") << payload.dump();

  {
    std::lock_guard<std::mutex> lock(stream_mutex);
    closing = true;
  }
  stream_cv.notify_all();
  release_stream(res);
  ctx_->set_aggregation_manager(nullptr);
  peer.stop();
  peer_thread.join();
}

TEST_F(SSEFaultHandlerTest, LocalOnlyClientIsNotToldOfLostPeerEvents) {
  // One local event, then 150 of a peer: the buffer drops the local one and 50
  // of the peer's. A client that asked for the local graph only is owed the
  // first and none of the others.
  std::mutex stream_mutex;
  std::condition_variable stream_cv;
  bool sending = false;
  bool closing = false;
  httplib::Server peer;
  peer.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  peer.Get("/api/v1/faults/stream", [&](const httplib::Request &, httplib::Response & res) {
    res.set_chunked_content_provider("text/event-stream", [&](size_t /*offset*/, httplib::DataSink & sink) {
      std::unique_lock<std::mutex> lock(stream_mutex);
      stream_cv.wait(lock, [&] {
        return sending || closing;
      });
      for (int i = 1; i <= 150 && !closing; ++i) {
        const std::string frame = "id: " + std::to_string(i) +
                                  "\nevent: fault_confirmed\ndata: "
                                  R"({"event_type":"fault_confirmed","fault":{"fault_code":"PEER_)" +
                                  std::to_string(i) + "\"}}\n\n";
        sink.write(frame.data(), frame.size());
      }
      stream_cv.wait(lock, [&closing] {
        return closing;
      });
      return false;
    });
  });
  const int peer_port = peer.bind_to_any_port("127.0.0.1");
  std::thread peer_thread([&peer]() {
    peer.listen_after_bind();
  });
  peer.wait_until_ready();

  ros2_medkit_gateway::AggregationConfig agg_config;
  agg_config.enabled = true;
  agg_config.timeout_ms = 2000;
  ros2_medkit_gateway::AggregationConfig::PeerConfig peer_config;
  peer_config.url = "http://127.0.0.1:" + std::to_string(peer_port);
  peer_config.name = "peer_a";
  agg_config.peers.push_back(peer_config);
  ros2_medkit_gateway::AggregationManager aggregation(agg_config);
  aggregation.check_all_health();
  EXPECT_EQ(aggregation.healthy_peer_endpoints().size(), 1u);
  ctx_->set_aggregation_manager(&aggregation);

  auto relaying_req = make_stream_request("127.0.0.1");
  httplib::Response relaying_res;
  handler_->handle_stream(relaying_req, relaying_res);
  auto local_req = make_stream_request("127.0.0.1");
  local_req.headers.emplace("X-Medkit-No-Fan-Out", "1");
  httplib::Response local_res;
  handler_->handle_stream(local_req, local_res);

  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "LOCAL", 1));
  {
    std::lock_guard<std::mutex> lock(stream_mutex);
    sending = true;
  }
  stream_cv.notify_all();
  EXPECT_TRUE(medkit_test::wait_until(
      [this] {
        return handler_->events_received() == 151u;
      },
      10s));

  EXPECT_EQ(parse_sse_payload(read_stream_once(local_res, 1))["dropped"], 1);
  EXPECT_EQ(parse_sse_payload(read_stream_once(relaying_res, 1))["dropped"], 51);

  {
    std::lock_guard<std::mutex> lock(stream_mutex);
    closing = true;
  }
  stream_cv.notify_all();
  release_stream(local_res);
  release_stream(relaying_res);
  ctx_->set_aggregation_manager(nullptr);
  peer.stop();
  peer_thread.join();
}

TEST_F(SSEFaultHandlerTest, StreamOmitsXMedkitWhenReportingSourcesEmpty) {
  auto event = make_fault_event(FaultEvent::EVENT_CONFIRMED, "ORPHAN", 40);
  event.fault.reporting_sources.clear();
  enqueue_event(event);

  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;
  handler_->handle_stream(req, res);

  auto output = read_stream_once(res, 1);
  auto payload = parse_sse_payload(output);

  EXPECT_FALSE(payload.contains("x-medkit"));

  release_stream(res);
}

TEST_F(SSEFaultHandlerTest, DisconnectReleasesTrackedClientSlot) {
  auto req = make_stream_request("127.0.0.1");
  httplib::Response res;

  handler_->handle_stream(req, res);
  EXPECT_EQ(handler_->connected_clients(), 1u);

  release_stream(res, false);

  EXPECT_EQ(handler_->connected_clients(), 0u);
}

void SSEFaultHandlerTest::expect_idle_socket_disconnect(httplib::Server & server, X509 * trusted_cert) {
  auto tracker = std::make_shared<SSEClientTracker>(1);
  SSEFaultHandler handler(*ctx_, tracker, 30s);
  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "IDLE_DISCONNECT", 10));
  ASSERT_EQ(handler.events_received(), 1u);

  // Exercise the typed route used by RestServer, including its real chunked
  // content provider and the tracker-release guard.
  ros2_medkit_gateway::openapi::RouteRegistry registry;
  registry.sse("/faults/stream", [&handler](ros2_medkit_gateway::http::TypedRequest req) {
    return handler.sse_stream(req);
  });
  registry.register_all(server, "/api/v1");
  const int port = server.bind_to_any_port("127.0.0.1");
  ASSERT_GT(port, 0);
  std::thread server_thread([&server] {
    server.listen_after_bind();
  });
  server.wait_until_ready();

  auto connect_and_disconnect = [&] {
    httplib::Client client(std::string(trusted_cert ? "https://" : "http://") + "127.0.0.1:" + std::to_string(port));
    if (trusted_cert) {
      // Trust just the test's ephemeral certificate; the handshake and peer
      // verification must succeed rather than disabling TLS verification.
      std::unique_ptr<X509_STORE, decltype(&X509_STORE_free)> store(X509_STORE_new(), X509_STORE_free);
      ASSERT_NE(store, nullptr);
      ASSERT_EQ(X509_STORE_add_cert(store.get(), trusted_cert), 1);
      client.set_ca_cert_store(store.release());
    }
    client.set_read_timeout(5, 0);
    int status = 0;
    std::string received;
    // Read a replayed event before disconnecting so the server is already
    // inside the stream loop, rather than racing its first invocation.
    auto result = client.Get(
        "/api/v1/faults/stream",
        [&status](const httplib::Response & response) {
          status = response.status;
          return status == 200;
        },
        [&received](const char * data, size_t size) {
          received.append(data, size);
          // Past the id-only block the stream opens with, to the end of the
          // event frame.
          const auto event = received.find("\nevent: ");
          return event == std::string::npos || received.find("\n\n", event) == std::string::npos;
        });
    // Returning false from the receiver cancels Get and closes the socket.
    // No Client::stop() is needed: its system-library tail-call unlock can
    // also confuse TSan (see tsan_suppressions.txt).
    EXPECT_EQ(status, 200);
    EXPECT_NE(received.find("IDLE_DISCONNECT"), std::string::npos);
    EXPECT_EQ(result.error(), httplib::Error::Canceled);
  };

  auto expect_slot_released = [&] {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (handler.connected_clients() != 0 && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(10ms);
    }
    EXPECT_EQ(handler.connected_clients(), 0u);
  };

  // No further faults are published. A reconnect must succeed well before the
  // 30-second keepalive deadline, even with only one slot.
  connect_and_disconnect();
  expect_slot_released();
  connect_and_disconnect();
  expect_slot_released();

  // Non-fatal assertions above ensure cleanup also runs on the buggy code.
  handler.request_shutdown();
  server.stop();
  server_thread.join();
}

TEST_F(SSEFaultHandlerTest, IdleSocketDisconnectFreesSlotBeforeKeepalive) {
  httplib::Server server;
  expect_idle_socket_disconnect(server);
}

TEST_F(SSEFaultHandlerTest, IdleTlsDisconnectFreesSlotBeforeKeepalive) {
  // Make an ephemeral key/certificate in memory, with the loopback address
  // in its SAN. Both the server and the client use the real TLS transport.
  std::unique_ptr<EVP_PKEY_CTX, decltype(&EVP_PKEY_CTX_free)> key_ctx(EVP_PKEY_CTX_new_id(EVP_PKEY_RSA, nullptr),
                                                                      EVP_PKEY_CTX_free);
  ASSERT_NE(key_ctx, nullptr);
  ASSERT_EQ(EVP_PKEY_keygen_init(key_ctx.get()), 1);
  ASSERT_EQ(EVP_PKEY_CTX_set_rsa_keygen_bits(key_ctx.get(), 2048), 1);
  EVP_PKEY * raw_key = nullptr;
  ASSERT_EQ(EVP_PKEY_keygen(key_ctx.get(), &raw_key), 1);
  std::unique_ptr<EVP_PKEY, decltype(&EVP_PKEY_free)> key(raw_key, EVP_PKEY_free);
  std::unique_ptr<X509, decltype(&X509_free)> cert(X509_new(), X509_free);
  ASSERT_NE(cert, nullptr);
  ASSERT_EQ(X509_set_version(cert.get(), 2), 1);
  ASSERT_EQ(ASN1_INTEGER_set(X509_get_serialNumber(cert.get()), 1), 1);
  ASSERT_NE(X509_gmtime_adj(X509_getm_notBefore(cert.get()), -60), nullptr);
  ASSERT_NE(X509_gmtime_adj(X509_getm_notAfter(cert.get()), 3600), nullptr);
  ASSERT_EQ(X509_set_pubkey(cert.get(), key.get()), 1);
  auto * subject = X509_get_subject_name(cert.get());
  ASSERT_EQ(X509_NAME_add_entry_by_txt(subject, "CN", MBSTRING_ASC,
                                       reinterpret_cast<const unsigned char *>("127.0.0.1"), -1, -1, 0),
            1);
  ASSERT_EQ(X509_set_issuer_name(cert.get(), subject), 1);
  std::unique_ptr<X509_EXTENSION, decltype(&X509_EXTENSION_free)> san(
      X509V3_EXT_conf_nid(nullptr, nullptr, NID_subject_alt_name, "IP:127.0.0.1"), X509_EXTENSION_free);
  ASSERT_NE(san, nullptr);
  ASSERT_EQ(X509_add_ext(cert.get(), san.get(), -1), 1);
  ASSERT_GT(X509_sign(cert.get(), key.get(), EVP_sha256()), 0);

  httplib::SSLServer server(cert.get(), key.get());
  ASSERT_TRUE(server.is_valid());
  expect_idle_socket_disconnect(server, cert.get());
}

TEST_F(SSEFaultHandlerTest, TwoHandlersShareOneSource) {
  // Both handlers subscribe to the node's one fault event source.
  auto second = std::make_unique<SSEFaultHandler>(*ctx_, std::make_shared<SSEClientTracker>(1));

  auto spin_until = [this](auto done) {
    for (int i = 0; i < 500 && !done(); ++i) {  // up to ~5s, generous for sanitizer runs
      executor_->spin_some();
      std::this_thread::sleep_for(10ms);
    }
    return done();
  };

  const uint64_t first_before = handler_->events_received();
  const uint64_t second_before = second->events_received();
  publisher_->publish(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SHARED_ONE", 10));
  EXPECT_TRUE(spin_until([&] {
    return handler_->events_received() > first_before && second->events_received() > second_before;
  })) << "first handler received "
      << handler_->events_received() - first_before << ", second received "
      << second->events_received() - second_before;

  second.reset();

  const uint64_t after_reset = handler_->events_received();
  publisher_->publish(make_fault_event(FaultEvent::EVENT_CONFIRMED, "SHARED_TWO", 11));
  EXPECT_TRUE(spin_until([&] {
    return handler_->events_received() > after_reset;
  })) << "first handler stopped receiving once the second was destroyed";
}

TEST_F(SSEFaultHandlerTest, TransientLocalReplaysEventsPublishedBeforeGatewayStarts) {
  const int late_id = test_counter_++;
  const std::string late_ns = "late_join_sse_" + std::to_string(late_id);
  const std::string topic = "/" + late_ns + "/fault_manager/events_history";

  auto pub_node = std::make_shared<rclcpp::Node>("test_sse_late_join_pub_" + std::to_string(late_id));
  auto pub = pub_node->create_publisher<FaultEvent>(topic, rclcpp::QoS(100).reliable().transient_local());

  // Publish before the gateway node or its SSE handler exists.
  pub->publish(make_fault_event(FaultEvent::EVENT_CONFIRMED, "DOWNTIME_EVENT", 42));

  auto options = rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(false).parameter_overrides({
      {"server.port", 0},
      {"fault_manager.namespace", late_ns},
  });
  auto late_node = std::make_shared<GatewayNode>(options);
  late_node->stop_discovery_refresh_for_testing();

  CorsConfig cors_config;
  AuthConfig auth_config;
  TlsConfig tls_config;
  auto late_ctx = std::make_unique<HandlerContext>(*late_node, cors_config, auth_config, tls_config, nullptr);
  auto late_tracker = std::make_shared<SSEClientTracker>(4);
  auto late_handler = std::make_unique<SSEFaultHandler>(*late_ctx, late_tracker);

  rclcpp::executors::SingleThreadedExecutor local_exec;
  local_exec.add_node(pub_node);
  local_exec.add_node(late_node);

  const bool received = medkit_test::wait_until(
      [&]() {
        local_exec.spin_some();
        return late_handler->events_received() >= 1u;
      },
      std::chrono::milliseconds(5000));
  ASSERT_TRUE(received) << "gateway SSE handler did not receive transient_local event published before start";

  std::string output;
  {
    auto req = make_stream_request("127.0.0.1");
    httplib::Response res;
    late_handler->handle_stream(req, res);
    output = read_stream_once(res, 1);
    release_stream(res);
  }

  EXPECT_NE(output.find("DOWNTIME_EVENT"), std::string::npos) << output;

  local_exec.cancel();
  late_handler.reset();
  late_ctx.reset();
  late_node.reset();
  pub.reset();
  pub_node.reset();
}

TEST_F(SSEFaultHandlerTest, EventsSubscriptionsUseExpectedQoSAndSurviveReplacedPublisher) {
  // GatewayNode separates the two durabilities by topic: the SSE stream source
  // subscribes reliable + transient_local on ~/events_history, while
  // TriggerFaultSubscriber subscribes reliable + volatile on ~/events so
  // startup does not replay historical faults into triggers.
  std::vector<rclcpp::TopicEndpointInfo> history_subs;
  std::vector<rclcpp::TopicEndpointInfo> live_subs;
  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        executor_->spin_some();
        history_subs = node_->get_subscriptions_info_by_topic(fault_events_history_topic_);
        live_subs = node_->get_subscriptions_info_by_topic(fault_events_topic_);
        return history_subs.size() == 1u && live_subs.size() == 1u;
      },
      std::chrono::milliseconds(5000)));
  EXPECT_EQ(history_subs.front().qos_profile().reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(history_subs.front().qos_profile().durability(), rclcpp::DurabilityPolicy::TransientLocal)
      << "expected SSE fault_event_source_ to subscribe reliable + transient_local on ~/events_history";
  EXPECT_EQ(live_subs.front().qos_profile().reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(live_subs.front().qos_profile().durability(), rclcpp::DurabilityPolicy::Volatile)
      << "expected TriggerFaultSubscriber to subscribe reliable + volatile on ~/events";

  enqueue_event(make_fault_event(FaultEvent::EVENT_CONFIRMED, "BEFORE_REPLACE", 10));
  ASSERT_EQ(handler_->events_received(), 1u);

  // Replace the publisher node on ~/events_history while the gateway handler stays alive.
  executor_->remove_node(publisher_node_);
  publisher_.reset();
  publisher_node_.reset();

  auto restarted_pub_node = std::make_shared<rclcpp::Node>("test_sse_restarted_pub_" + std::to_string(test_counter_++));
  auto restarted_pub = restarted_pub_node->create_publisher<FaultEvent>(fault_events_history_topic_,
                                                                        rclcpp::QoS(100).reliable().transient_local());
  executor_->add_node(restarted_pub_node);

  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        executor_->spin_some();
        return restarted_pub->get_subscription_count() >= 1u;
      },
      std::chrono::milliseconds(5000)));
  restarted_pub->publish(make_fault_event(FaultEvent::EVENT_CONFIRMED, "AFTER_REPLACE", 11));

  const bool received = medkit_test::wait_until(
      [&]() {
        executor_->spin_some();
        return handler_->events_received() >= 2u;
      },
      std::chrono::milliseconds(5000));
  ASSERT_TRUE(received) << "live SSE handler did not receive event from replaced publisher";

  std::string output;
  {
    auto req = make_stream_request("127.0.0.1");
    httplib::Response res;
    handler_->handle_stream(req, res);
    output = read_stream_once(res, 2);
    release_stream(res);
  }

  EXPECT_NE(output.find("BEFORE_REPLACE"), std::string::npos) << output;
  EXPECT_NE(output.find("AFTER_REPLACE"), std::string::npos) << output;

  executor_->remove_node(restarted_pub_node);
  restarted_pub.reset();
  restarted_pub_node.reset();
}
