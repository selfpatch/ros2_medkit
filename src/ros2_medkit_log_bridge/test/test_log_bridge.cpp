// Copyright 2026 mfaferek93, bburda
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

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ros2_medkit_log_bridge/log_bridge_node.hpp"
#include "ros2_medkit_msgs/msg/fault.hpp"
#include "ros2_medkit_msgs/srv/report_fault.hpp"

using Fault = ros2_medkit_msgs::msg::Fault;
using ros2_medkit_log_bridge::LogBridgeNode;

namespace {
constexpr uint8_t kDebug = 10;
constexpr uint8_t kInfo = 20;
constexpr uint8_t kWarn = 30;
constexpr uint8_t kError = 40;
constexpr uint8_t kFatal = 50;

// The trailing "_<8 hex>" hash segment is lowercase hex by spec; the prefix and
// node parts must be [A-Z0-9_]. Validate accordingly.
void ExpectWellFormed(const std::string & code) {
  ASSERT_GE(code.size(), 9u);  // at least "_<8hex>"
  const size_t hash_start = code.size() - 8;
  ASSERT_EQ(code[hash_start - 1], '_');
  for (size_t i = 0; i < hash_start - 1; ++i) {
    const char ch = code[i];
    const bool ok = (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '_';
    EXPECT_TRUE(ok) << "bad char in fault_code prefix/node: " << ch;
  }
  for (size_t i = hash_start; i < code.size(); ++i) {
    const char ch = code[i];
    const bool ok = (ch >= 'a' && ch <= 'f') || (ch >= '0' && ch <= '9');
    EXPECT_TRUE(ok) << "bad char in fault_code hash: " << ch;
  }
}
}  // namespace

class LogBridgeTest : public ::testing::Test {
 protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
  }
  void TearDown() override {
    rclcpp::shutdown();
  }

  // Build a node with parameter overrides (declare_parameter reads these).
  static std::shared_ptr<LogBridgeNode> make_node_with(const std::vector<rclcpp::Parameter> & overrides) {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(overrides);
    return std::make_shared<LogBridgeNode>(opts);
  }
};

// --- Level -> severity mapping (default floor WARN) ---

TEST_F(LogBridgeTest, MapLevel_DebugAndInfoDropped) {
  uint8_t sev = 255;
  EXPECT_FALSE(LogBridgeNode::map_level_to_severity(kDebug, kWarn, &sev));
  EXPECT_FALSE(LogBridgeNode::map_level_to_severity(kInfo, kWarn, &sev));
}

TEST_F(LogBridgeTest, MapLevel_WarnErrorFatal) {
  uint8_t sev = 255;
  ASSERT_TRUE(LogBridgeNode::map_level_to_severity(kWarn, kWarn, &sev));
  EXPECT_EQ(sev, Fault::SEVERITY_WARN);
  ASSERT_TRUE(LogBridgeNode::map_level_to_severity(kError, kWarn, &sev));
  EXPECT_EQ(sev, Fault::SEVERITY_ERROR);
  ASSERT_TRUE(LogBridgeNode::map_level_to_severity(kFatal, kWarn, &sev));
  EXPECT_EQ(sev, Fault::SEVERITY_CRITICAL);
}

TEST_F(LogBridgeTest, MapLevel_FloorRaisedToError) {
  // With floor=ERROR, WARN is dropped, ERROR/FATAL still pass.
  uint8_t sev = 255;
  EXPECT_FALSE(LogBridgeNode::map_level_to_severity(kWarn, kError, &sev));
  ASSERT_TRUE(LogBridgeNode::map_level_to_severity(kError, kError, &sev));
  EXPECT_EQ(sev, Fault::SEVERITY_ERROR);
}

TEST_F(LogBridgeTest, MapLevel_UnknownAboveFloorTreatedAsError) {
  uint8_t sev = 255;
  ASSERT_TRUE(LogBridgeNode::map_level_to_severity(45, kWarn, &sev));
  EXPECT_EQ(sev, Fault::SEVERITY_ERROR);
}

// --- Message normalization (stable template across varying numbers) ---

TEST_F(LogBridgeTest, NormalizeMessage_StripsNumbersAndPunctuation) {
  // Same logical message with different numbers must normalize identically.
  const auto a = LogBridgeNode::normalize_message("worldToMap failed: mx,my: 2200,2200");
  const auto b = LogBridgeNode::normalize_message("worldToMap failed: mx,my: 1500,1500");
  EXPECT_EQ(a, b);
  // mx/my are two-char tokens, kept; numbers and punctuation gone.
  EXPECT_EQ(a, "worldtomap failed mx my");
}

TEST_F(LogBridgeTest, NormalizeMessage_CollapsesNumbersAndHex) {
  // Same device, differing only in the trailing index and the hex errno:
  // both collapse to the same template.
  const auto a = LogBridgeNode::normalize_message("Failed to open /dev/ttyACM0 (errno 0x19)");
  const auto b = LogBridgeNode::normalize_message("Failed to open /dev/ttyACM5 (errno 0x05)");
  EXPECT_EQ(a, b);
  // A genuinely different device name stays distinct (ACM vs USB are not noise).
  const auto c = LogBridgeNode::normalize_message("Failed to open /dev/ttyUSB0 (errno 0x19)");
  EXPECT_NE(a, c);
}

TEST_F(LogBridgeTest, NormalizeMessage_DropsIsolatedSingleLetters) {
  // "host A" vs "host B" must normalize to the same template (single letters dropped).
  const auto a = LogBridgeNode::normalize_message("connection lost to host A");
  const auto b = LogBridgeNode::normalize_message("connection lost to host B");
  EXPECT_EQ(a, b);
  EXPECT_EQ(a, "connection lost to host");
}

TEST_F(LogBridgeTest, NormalizeMessage_EmptyForAllPunctOrDigits) {
  EXPECT_EQ(LogBridgeNode::normalize_message(""), "");
  EXPECT_EQ(LogBridgeNode::normalize_message("12345"), "");
  EXPECT_EQ(LogBridgeNode::normalize_message("--- 0x1f ::"), "");
}

TEST_F(LogBridgeTest, NormalizeMessage_KeepsNonLatinWords) {
  // Three different Japanese errors: each keeps its words, so none is empty and
  // no two share a template.
  const auto a = LogBridgeNode::normalize_message("グリッパーの空気圧が低下しました");
  const auto b = LogBridgeNode::normalize_message("コンベアが停止しました");
  const auto c = LogBridgeNode::normalize_message("カメラとの通信が切断されました");
  EXPECT_EQ(a, "グリッパーの空気圧が低下しました");
  EXPECT_NE(a, b);
  EXPECT_NE(a, c);
  EXPECT_NE(b, c);
  // Other scripts too.
  EXPECT_EQ(LogBridgeNode::normalize_message("Ошибка датчика"), "Ошибка датчика");
  EXPECT_EQ(LogBridgeNode::normalize_message("فشل المحرك"), "فشل المحرك");
}

TEST_F(LogBridgeTest, NormalizeMessage_KeepsNonAsciiSymbols) {
  // Every byte >= 0x80 is kept, symbols too: the unit after a number stays in
  // the template. Before non-ASCII bytes were kept, this was
  // "motor temperature exceeds limit".
  EXPECT_EQ(LogBridgeNode::normalize_message("Motor temperature 85°C exceeds limit"),
            "motor temperature °c exceeds limit");
  EXPECT_EQ(LogBridgeNode::normalize_message("Current 12µA → limit ±5"), "current µa → limit ±");
}

TEST_F(LogBridgeTest, NormalizeMessage_NonLatinStillCollapsesNumbers) {
  // Numbers next to non-Latin words are still noise: both collapse to one template.
  const auto a = LogBridgeNode::normalize_message("モーター3の温度が85度です");
  const auto b = LogBridgeNode::normalize_message("モーター5の温度が90度です");
  EXPECT_EQ(a, b);
  EXPECT_EQ(a, "モーター の温度が 度です");
}

TEST_F(LogBridgeTest, NormalizeMessage_MixedAndAccentedKeepTheirLetters) {
  EXPECT_EQ(LogBridgeNode::normalize_message("カメラ 3 lost"), "カメラ lost");
  EXPECT_EQ(LogBridgeNode::normalize_message("Überhitzung am Motor 3"), "Überhitzung am motor");
  EXPECT_NE(LogBridgeNode::normalize_message("Überhitzung am Motor 3"),
            LogBridgeNode::normalize_message("Unterspannung am Motor 3"));
}

TEST_F(LogBridgeTest, NormalizeMessage_OneCharacterNonLatinWordIsKept) {
  // A one-character CJK word is a word, not an enumeration letter: "熱" (heat)
  // and "圧" (pressure) must not both drop to the same template.
  const auto a = LogBridgeNode::normalize_message("センサー 熱 異常");
  const auto b = LogBridgeNode::normalize_message("センサー 圧 異常");
  EXPECT_EQ(a, "センサー 熱 異常");
  EXPECT_NE(a, b);
}

TEST_F(LogBridgeTest, GenerateFaultCode_NonLatinMessagesGetTheirOwnCodes) {
  auto node = std::make_shared<LogBridgeNode>();
  const auto a = node->generate_fault_code("/cell", "グリッパーの空気圧が低下しました");
  const auto b = node->generate_fault_code("/cell", "コンベアが停止しました");
  const auto empty = node->generate_fault_code("/cell", "   ");
  ExpectWellFormed(a);
  ExpectWellFormed(b);
  EXPECT_NE(a, b);
  EXPECT_NE(a, empty);
  EXPECT_NE(b, empty);
}

// --- Stable hash (fixed FNV-1a spec, known constant) ---

TEST_F(LogBridgeTest, Fnv1aHex_KnownConstants) {
  // Fixed FNV-1a 32-bit, 8 lowercase hex. Constants are part of the contract.
  EXPECT_EQ(LogBridgeNode::fnv1a_hex(""), "811c9dc5");
  EXPECT_EQ(LogBridgeNode::fnv1a_hex("a"), "e40c292c");
  EXPECT_EQ(LogBridgeNode::fnv1a_hex("foobar"), "bf9cf968");
}

// --- Fault-code generation ---

TEST_F(LogBridgeTest, GenerateFaultCode_StableAndWellFormed) {
  auto node = std::make_shared<LogBridgeNode>();
  const auto c1 = node->generate_fault_code("/planner_server", "failed to create plan to (100.0, 100.0)");
  const auto c2 = node->generate_fault_code("/planner_server", "failed to create plan to (5.0, 5.0)");
  // Same node + same template -> same code regardless of the coordinates.
  EXPECT_EQ(c1, c2);
  // Prefix + node basename present, charset respected, length bounded.
  EXPECT_EQ(c1.rfind("LOG_PLANNER_SERVER_", 0), 0u);
  EXPECT_LE(c1.size(), 64u);
  ExpectWellFormed(c1);
}

TEST_F(LogBridgeTest, GenerateFaultCode_KnownConstant) {
  auto node = std::make_shared<LogBridgeNode>();
  // Pin the full code for a fixed input: hash of normalize_message("oops 42") =
  // hash of "oops" since the digits drop. fnv1a_hex("oops") asserted below.
  const std::string expected_hash = LogBridgeNode::fnv1a_hex("oops");
  EXPECT_EQ(node->generate_fault_code("/ctrl", "oops 42"), "LOG_CTRL_OOPS_" + expected_hash);
}

// --- Readable codes: words of the message between the node and the hash ---

TEST_F(LogBridgeTest, GenerateFaultCode_ReadableNav2Message) {
  auto node = std::make_shared<LogBridgeNode>();
  // The Nav2 controller line from a 4-robot jam: the code says what is wrong.
  EXPECT_EQ(node->generate_fault_code("/robot3/controller_server", "Failed to make progress"),
            "LOG_ROBOT3_CONTROLLER_SERVER_FAILED_TO_MAKE_PROGRESS_" +
                LogBridgeNode::fnv1a_hex("failed to make progress"));
}

TEST_F(LogBridgeTest, GenerateFaultCode_ReadableKeepsTheHashOfMain) {
  // The hash is made from the same template as before, so the words add no new
  // collisions or splits: same template -> same code, other template -> other code.
  auto node = std::make_shared<LogBridgeNode>();
  const auto c1 = node->generate_fault_code("/planner_server", "failed to create plan to (100.0, 100.0)");
  const auto c2 = node->generate_fault_code("/planner_server", "failed to create plan to (5.0, 5.0)");
  EXPECT_EQ(c1, c2);
  EXPECT_EQ(c1, "LOG_PLANNER_SERVER_FAILED_TO_CREATE_PLAN_TO_" + LogBridgeNode::fnv1a_hex("failed to create plan to"));
  ExpectWellFormed(c1);
}

TEST_F(LogBridgeTest, GenerateFaultCode_ReadableOffGivesTheOldCode) {
  auto node = make_node_with({rclcpp::Parameter("readable_codes", false)});
  EXPECT_EQ(node->generate_fault_code("/ctrl", "oops 42"), "LOG_CTRL_" + LogBridgeNode::fnv1a_hex("oops"));
  EXPECT_EQ(node->generate_fault_code("/robot3/controller_server", "Failed to make progress"),
            "LOG_ROBOT3_CONTROLLER_SERVER_" + LogBridgeNode::fnv1a_hex("failed to make progress"));
}

TEST_F(LogBridgeTest, GenerateFaultCode_LongMessageStopsAtAWholeWordWithin64) {
  auto node = std::make_shared<LogBridgeNode>();
  const std::string msg =
      "controller failed because the costmap around the robot is fully occupied by inflated obstacles";
  const auto code = node->generate_fault_code("/ctrl", msg);
  EXPECT_LE(code.size(), 64u);
  ExpectWellFormed(code);
  EXPECT_EQ(code.substr(code.size() - 8), LogBridgeNode::fnv1a_hex(LogBridgeNode::normalize_message(msg)));
  // Words are whole: the part between LOG_CTRL_ and the hash is a prefix of the
  // full word list that ends on a word boundary.
  const std::string words = code.substr(9, code.size() - 9 - 9);
  const std::string all =
      "CONTROLLER_FAILED_BECAUSE_THE_COSTMAP_AROUND_THE_ROBOT_IS_FULLY_OCCUPIED_BY_INFLATED_OBSTACLES";
  EXPECT_EQ(all.rfind(words, 0), 0u) << words;
  EXPECT_EQ(all[words.size()], '_') << words;
  // And as many words as fit: the next one would pass 64.
  const size_t next_end = all.find('_', words.size() + 1);
  EXPECT_GT(9 + next_end + 9, 64u) << words;
}

TEST_F(LogBridgeTest, GenerateFaultCode_WordsFillExactly64) {
  // LOG_CTRL_ (9) + 46 characters of words + _<HASH> (9) = 64: the last word
  // fits exactly and must be kept.
  auto node = std::make_shared<LogBridgeNode>();
  const std::string msg = "Failed to make progress because costmap is bad";
  const auto code = node->generate_fault_code("/ctrl", msg);
  EXPECT_EQ(code, "LOG_CTRL_FAILED_TO_MAKE_PROGRESS_BECAUSE_COSTMAP_IS_BAD_" +
                      LogBridgeNode::fnv1a_hex(LogBridgeNode::normalize_message(msg)));
  EXPECT_EQ(code.size(), 64u);
  // One more letter and BAD no longer fits.
  const auto longer = node->generate_fault_code("/ctrl", msg + "x");
  EXPECT_EQ(longer.rfind("LOG_CTRL_FAILED_TO_MAKE_PROGRESS_BECAUSE_COSTMAP_IS_", 0), 0u) << longer;
  EXPECT_EQ(longer.size(), 60u) << longer;
  // With no node part (a source that upper-snakes to nothing) the words have
  // 64 - LOG_ - _<HASH> = 51 characters, and 51 exactly fit.
  const std::string msg51 = msg + " okay";
  const auto bare = node->generate_fault_code("/", msg51);
  EXPECT_EQ(bare, "LOG_FAILED_TO_MAKE_PROGRESS_BECAUSE_COSTMAP_IS_BAD_OKAY_" +
                      LogBridgeNode::fnv1a_hex(LogBridgeNode::normalize_message(msg51)));
  EXPECT_EQ(bare.size(), 64u);
}

TEST_F(LogBridgeTest, GenerateFaultCode_NonAsciiWordsAreSkippedNotMangled) {
  auto node = std::make_shared<LogBridgeNode>();
  // "température" has a non-ASCII letter: it is left out, not cut to TEMP_RATURE.
  const std::string msg = "Moteur température trop haute";
  EXPECT_EQ(node->generate_fault_code("/drive", msg),
            "LOG_DRIVE_MOTEUR_TROP_HAUTE_" + LogBridgeNode::fnv1a_hex(LogBridgeNode::normalize_message(msg)));
  // A message with no ASCII word keeps the <PREFIX>_<NODE>_<HASH> form.
  const std::string jp = "グリッパーの空気圧が低下しました";
  EXPECT_EQ(node->generate_fault_code("/cell", jp),
            "LOG_CELL_" + LogBridgeNode::fnv1a_hex(LogBridgeNode::normalize_message(jp)));
}

TEST_F(LogBridgeTest, GenerateFaultCode_NoWordsForEmptyMessage) {
  auto node = std::make_shared<LogBridgeNode>();
  // The _NOMSG sentinel is only hashed, never spelled into the code.
  EXPECT_EQ(node->generate_fault_code("/ctrl", "!!! 42"), "LOG_CTRL_" + LogBridgeNode::fnv1a_hex("_NOMSG"));
}

TEST_F(LogBridgeTest, GenerateFaultCode_ContractionKeepsItsMeaning) {
  // ros2_control's line when the arm controller is inactive. The template drops
  // the lone "t" of "can't", so words from it would read CAN_ACCEPT: the opposite.
  auto node = std::make_shared<LogBridgeNode>();
  const std::string msg = "Can't accept new action goals. Controller is not running.";
  const auto code = node->generate_fault_code("/panda_arm_controller", msg);
  EXPECT_EQ(code, "LOG_PANDA_ARM_CONTROLLER_CANT_ACCEPT_NEW_ACTION_GOALS_" +
                      LogBridgeNode::fnv1a_hex(LogBridgeNode::normalize_message(msg)));
  // The hash is the template's, unchanged: the code main gave this line ends the same.
  EXPECT_EQ(code.substr(code.size() - 8),
            LogBridgeNode::fnv1a_hex("can accept new action goals controller is not running"));
  // The typographic apostrophe joins the same way; the hash differs (the template keeps U+2019).
  const auto curly = node->generate_fault_code("/panda_arm_controller", "Can\u2019t accept new action goals");
  EXPECT_EQ(curly.rfind("LOG_PANDA_ARM_CONTROLLER_CANT_ACCEPT_NEW_ACTION_GOALS_", 0), 0u) << curly;
  // "can" without the contraction is a different code, though the hash is shared.
  const auto plain = node->generate_fault_code("/panda_arm_controller", msg.substr(0, 3) + msg.substr(5));
  EXPECT_NE(plain, code);
  EXPECT_EQ(plain.substr(plain.size() - 8), code.substr(code.size() - 8));
}

TEST_F(LogBridgeTest, JoinContractions_OnlyAfterTwoLettersAndBeforeOne) {
  EXPECT_EQ(LogBridgeNode::join_contractions("can't"), "cant");
  EXPECT_EQ(LogBridgeNode::join_contractions("isn\u2019t"), "isnt");
  EXPECT_EQ(LogBridgeNode::join_contractions("'quoted' text"), "'quoted' text");
  EXPECT_EQ(LogBridgeNode::join_contractions("robots' state"), "robots' state");
  EXPECT_EQ(LogBridgeNode::join_contractions("value '5'"), "value '5'");
  EXPECT_EQ(LogBridgeNode::join_contractions("\u2019x"), "\u2019x");
  // A lone letter before the apostrophe is not joined: it varies per occurrence.
  EXPECT_EQ(LogBridgeNode::join_contractions("Host A's link"), "Host A's link");
  EXPECT_EQ(LogBridgeNode::join_contractions("Host B\u2019s link"), "Host B\u2019s link");
  EXPECT_EQ(LogBridgeNode::join_contractions("I'm"), "I'm");
  EXPECT_EQ(LogBridgeNode::join_contractions("it's"), "its");
}

TEST_F(LogBridgeTest, GenerateFaultCode_LoneLetterPossessiveKeepsOneCode) {
  // From /net_monitor: the host letter varies, the message format does not.
  auto node = std::make_shared<LogBridgeNode>();
  const auto a = node->generate_fault_code("/net_monitor", "Host A's link is down");
  const auto b = node->generate_fault_code("/net_monitor", "Host B's link is down");
  const auto c = node->generate_fault_code("/net_monitor", "Host C\u2019s link is down");
  EXPECT_EQ(a, b);
  EXPECT_EQ(a, "LOG_NET_MONITOR_HOST_LINK_IS_DOWN_" + LogBridgeNode::fnv1a_hex("host link is down"));
  // Main's code for these lines ends in the same hash.
  auto old = make_node_with({rclcpp::Parameter("readable_codes", false)});
  EXPECT_EQ(old->generate_fault_code("/net_monitor", "Host A's link is down"),
            "LOG_NET_MONITOR_" + LogBridgeNode::fnv1a_hex("host link is down"));
  // The typographic apostrophe is not joined either, so no host letter is
  // spelled into the words. Its hash is main's: the template keeps U+2019 as a
  // non-ASCII byte, so "c\u2019s" is a word there and main already gives one
  // hash per host for this spelling. This change does not alter that.
  EXPECT_EQ(c.rfind("LOG_NET_MONITOR_HOST_LINK_IS_DOWN_", 0), 0u) << c;
  const auto old_c = old->generate_fault_code("/net_monitor", "Host C\u2019s link is down");
  EXPECT_EQ(c.substr(c.size() - 8), old_c.substr(old_c.size() - 8));
}

TEST_F(LogBridgeTest, CodeWords_WholeWordsWithinTheBudget) {
  EXPECT_EQ(LogBridgeNode::code_words("failed to make progress", 64), "FAILED_TO_MAKE_PROGRESS");
  EXPECT_EQ(LogBridgeNode::code_words("failed to make progress", 23), "FAILED_TO_MAKE_PROGRESS");
  EXPECT_EQ(LogBridgeNode::code_words("failed to make progress", 22), "FAILED_TO_MAKE");
  EXPECT_EQ(LogBridgeNode::code_words("failed to make progress", 5), "");
  EXPECT_EQ(LogBridgeNode::code_words("", 64), "");
  EXPECT_EQ(LogBridgeNode::code_words("°c motor", 64), "MOTOR");
}

TEST_F(LogBridgeTest, GenerateFaultCode_DifferentMessagesDiffer) {
  auto node = std::make_shared<LogBridgeNode>();
  const auto a = node->generate_fault_code("/ctrl", "command interface not available");
  const auto b = node->generate_fault_code("/ctrl", "could not find controller");
  EXPECT_NE(a, b);
}

TEST_F(LogBridgeTest, GenerateFaultCode_EmptyMessageGetsSentinel) {
  auto node = std::make_shared<LogBridgeNode>();
  // All-punct and empty messages share the _NOMSG sentinel hash, but two
  // genuinely different real messages must not collide with it.
  const auto a = node->generate_fault_code("/ctrl", "");
  const auto b = node->generate_fault_code("/ctrl", "!!!");
  const auto real = node->generate_fault_code("/ctrl", "actual failure");
  EXPECT_EQ(a, b);
  EXPECT_NE(a, real);
}

TEST_F(LogBridgeTest, GenerateFaultCode_NamespaceDisambiguates) {
  auto node = std::make_shared<LogBridgeNode>();
  // Same node name under different namespaces must not collide.
  const auto a = node->generate_fault_code("/robot1/planner_server", "no plan");
  const auto b = node->generate_fault_code("/robot2/planner_server", "no plan");
  EXPECT_NE(a, b);
  EXPECT_EQ(a.rfind("LOG_ROBOT1_PLANNER_SERVER_", 0), 0u);
  EXPECT_EQ(b.rfind("LOG_ROBOT2_PLANNER_SERVER_", 0), 0u);
}

TEST_F(LogBridgeTest, GenerateFaultCode_NeverTruncatesHash_LongNode) {
  auto node = std::make_shared<LogBridgeNode>();
  const std::string long_ns = "/" + std::string(200, 'x') + "/planner_server";
  const auto code = node->generate_fault_code(long_ns, "boom");
  EXPECT_LE(code.size(), 64u);
  ExpectWellFormed(code);
  // The full 8-hex hash survives intact at the tail.
  EXPECT_EQ(code.substr(code.size() - 8), LogBridgeNode::fnv1a_hex("boom"));
}

// --- Healing: a listed code that stays out of /rosout is reported PASSED ---

namespace {

using ros2_medkit_msgs::srv::ReportFault;

// Stands in for the fault manager's ReportFault service and records what reaches it.
struct FakeFaultManager {
  rclcpp::Node::SharedPtr node;
  rclcpp::Service<ReportFault>::SharedPtr service;
  std::vector<std::pair<std::string, uint8_t>> events;  // (fault_code, event_type)

  FakeFaultManager() : node(std::make_shared<rclcpp::Node>("fake_fault_manager")) {
    service = node->create_service<ReportFault>(
        "/fault_manager/report_fault",
        [this](const ReportFault::Request::SharedPtr req, ReportFault::Response::SharedPtr res) {
          events.emplace_back(req->fault_code, req->event_type);
          res->accepted = true;
        });
  }

  size_t passed(const std::string & code) const {
    return static_cast<size_t>(
        std::count(events.begin(), events.end(), std::make_pair(code, ReportFault::Request::EVENT_PASSED)));
  }
};

// Spin both nodes from this thread until pred holds or the deadline passes.
template <typename Pred>
bool pump_until(rclcpp::executors::SingleThreadedExecutor & exec, Pred pred, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some(std::chrono::milliseconds(20));
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return pred();
}

}  // namespace

TEST_F(LogBridgeTest, CodeMatches_ExactAndStar) {
  EXPECT_TRUE(LogBridgeNode::code_matches("LOG_X_aaaa1111", "LOG_X_aaaa1111"));
  EXPECT_FALSE(LogBridgeNode::code_matches("LOG_X_aaaa1111", "LOG_X_aaaa11112"));
  EXPECT_TRUE(LogBridgeNode::code_matches("LOG_LIDAR_*", "LOG_LIDAR_aaaa1111"));
  EXPECT_FALSE(LogBridgeNode::code_matches("LOG_LIDAR_*", "LOG_LIDAR"));
  EXPECT_TRUE(LogBridgeNode::code_matches("*", "LOG_X_aaaa1111"));
  EXPECT_TRUE(LogBridgeNode::code_matches("*_SCAN_*", "LOG_LIDAR_SCAN_aaaa1111"));
  EXPECT_FALSE(LogBridgeNode::code_matches("*_SCAN_*", "LOG_LIDAR_SCANNER_aaaa1111"));
  EXPECT_TRUE(LogBridgeNode::code_matches("LOG_*_*_aaaa1111", "LOG_A_B_C_aaaa1111"));
  EXPECT_TRUE(LogBridgeNode::code_matches("LOG_**X", "LOG_X"));
  EXPECT_FALSE(LogBridgeNode::code_matches("", "LOG_X"));
}

TEST_F(LogBridgeTest, Heal_OffByDefaultTracksNothing) {
  auto node = std::make_shared<LogBridgeNode>();
  const rclcpp::Time t0(0, 0, RCL_ROS_TIME);
  node->note_seen("LOG_X_aaaa1111", "/x", t0);
  EXPECT_EQ(node->tracked_seen_count(), 0u);
  EXPECT_EQ(node->heal_quiet_codes(t0 + rclcpp::Duration::from_seconds(1000.0)), 0u);
}

TEST_F(LogBridgeTest, Heal_OnlyListedCodesAreTracked) {
  // An ERROR logged once, or a node that crashed, also goes quiet: only codes
  // the user lists as "repeats while the problem lasts" may heal.
  auto node =
      make_node_with({rclcpp::Parameter("heal_after_sec", 10.0),
                      rclcpp::Parameter("heal_codes", std::vector<std::string>{"LOG_LIDAR_*", "LOG_X_aaaa1111"})});
  const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
  node->note_seen("LOG_LIDAR_bbbb2222", "/lidar", t0);
  node->note_seen("LOG_X_aaaa1111", "/x", t0);
  node->note_seen("LOG_ARM_cccc3333", "/arm", t0);
  EXPECT_EQ(node->tracked_seen_count(), 2u);
  EXPECT_TRUE(node->heals("LOG_LIDAR_bbbb2222"));
  EXPECT_FALSE(node->heals("LOG_ARM_cccc3333"));
}

TEST_F(LogBridgeTest, Heal_EmptyHealCodesHealsNothing) {
  auto node = make_node_with({rclcpp::Parameter("heal_after_sec", 10.0)});
  node->note_seen("LOG_X_aaaa1111", "/x", rclcpp::Time(0, 0, RCL_ROS_TIME));
  EXPECT_EQ(node->tracked_seen_count(), 0u);
  // heal_codes without heal_after_sec: off as well.
  auto node2 = make_node_with({rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"})});
  node2->note_seen("LOG_X_aaaa1111", "/x", rclcpp::Time(0, 0, RCL_ROS_TIME));
  EXPECT_EQ(node2->tracked_seen_count(), 0u);
}

TEST_F(LogBridgeTest, Heal_QuietCodeIsQuietAfterTheWindowNotBefore) {
  auto node = make_node_with(
      {rclcpp::Parameter("heal_after_sec", 10.0), rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"})});
  const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
  node->note_seen("LOG_X_aaaa1111", "/x", t0);
  EXPECT_TRUE(node->quiet_codes(t0 + rclcpp::Duration::from_seconds(9.9)).empty());
  const auto quiet = node->quiet_codes(t0 + rclcpp::Duration::from_seconds(10.0));
  ASSERT_EQ(quiet.size(), 1u);
  EXPECT_EQ(quiet[0].first, "LOG_X_aaaa1111");
  EXPECT_EQ(quiet[0].second, "/x");
}

TEST_F(LogBridgeTest, Heal_ARepeatInsideTheWindowKeepsTheCodeOpen) {
  // Nav2 repeats "Failed to make progress" every 10 s while robots stay stuck:
  // with a 15 s window the code must never be quiet between two repeats.
  auto node = make_node_with(
      {rclcpp::Parameter("heal_after_sec", 15.0), rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"})});
  const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
  for (int i = 0; i <= 6; ++i) {
    const auto t = t0 + rclcpp::Duration::from_seconds(10.0 * i);
    EXPECT_TRUE(node->quiet_codes(t).empty()) << "quiet between repeats at +" << 10 * i << " s";
    node->note_seen("LOG_X_aaaa1111", "/x", t);
  }
  EXPECT_EQ(node->quiet_codes(t0 + rclcpp::Duration::from_seconds(75.0)).size(), 1u);
}

TEST_F(LogBridgeTest, Heal_CodesAreQuietOnTheirOwnClock) {
  auto node = make_node_with(
      {rclcpp::Parameter("heal_after_sec", 5.0), rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"})});
  const rclcpp::Time t0(100, 0, RCL_ROS_TIME);
  node->note_seen("LOG_A_aaaa1111", "/a", t0);
  node->note_seen("LOG_B_bbbb2222", "/b", t0 + rclcpp::Duration::from_seconds(3.0));
  const auto quiet = node->quiet_codes(t0 + rclcpp::Duration::from_seconds(6.0));
  ASSERT_EQ(quiet.size(), 1u);
  EXPECT_EQ(quiet[0].first, "LOG_A_aaaa1111");
}

TEST_F(LogBridgeTest, Heal_KeptWhileTheFaultManagerIsAway) {
  // No ReportFault service: the reporter would drop the PASSED, so the code
  // stays tracked and is sent once the service is there.
  auto node = make_node_with(
      {rclcpp::Parameter("heal_after_sec", 100.0), rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"})});
  const rclcpp::Time t0 = node->now();
  const auto later = t0 + rclcpp::Duration::from_seconds(101.0);
  node->note_seen("LOG_X_aaaa1111", "/x", t0);
  EXPECT_EQ(node->heal_quiet_codes(later), 0u);
  EXPECT_EQ(node->tracked_seen_count(), 1u);

  // The fault manager (re)starts: the next pass delivers the one PASSED.
  FakeFaultManager fm;
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(fm.node);
  size_t sent = 0;
  ASSERT_TRUE(pump_until(
      exec,
      [&]() {
        return (sent += node->heal_quiet_codes(later)) > 0;
      },
      std::chrono::seconds(10)));
  EXPECT_EQ(sent, 1u);
  EXPECT_EQ(node->tracked_seen_count(), 0u);
  ASSERT_TRUE(pump_until(
      exec,
      [&]() {
        return fm.passed("LOG_X_aaaa1111") >= 1;
      },
      std::chrono::seconds(5)));
  EXPECT_EQ(fm.passed("LOG_X_aaaa1111"), 1u);
}

TEST_F(LogBridgeTest, Heal_EachHealSendsExactlyOnePassed) {
  // Two heals of one code inside the reporter's filter window (10 s): with
  // healing_threshold above 0 a second batch of default_threshold PASSED would
  // heal a fault that one PASSED leaves open.
  auto node = make_node_with(
      {rclcpp::Parameter("heal_after_sec", 100.0), rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"})});
  FakeFaultManager fm;
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(fm.node);
  const std::string code = "LOG_X_aaaa1111";
  const rclcpp::Time t0 = node->now();
  for (int round = 1; round <= 2; ++round) {
    const auto seen_at = t0 + rclcpp::Duration::from_seconds(200.0 * (round - 1));
    node->note_seen(code, "/x", seen_at);
    const auto later = seen_at + rclcpp::Duration::from_seconds(101.0);
    size_t sent = 0;
    ASSERT_TRUE(pump_until(
        exec,
        [&]() {
          return (sent += node->heal_quiet_codes(later)) > 0;
        },
        std::chrono::seconds(10)));
    EXPECT_EQ(sent, 1u);
    ASSERT_TRUE(pump_until(
        exec,
        [&]() {
          return fm.passed(code) >= static_cast<size_t>(round);
        },
        std::chrono::seconds(5)));
  }
  // Let any extra report arrive, then count what the service got.
  pump_until(
      exec,
      []() {
        return false;
      },
      std::chrono::milliseconds(700));
  EXPECT_EQ(fm.passed(code), 2u);
}

TEST_F(LogBridgeTest, Heal_TheTimerPathHealsAtTheWindowNotBefore) {
  // heal_quiet_codes itself, not quiet_codes: nothing at 9.9 s, the PASSED at 10.0 s.
  auto node = make_node_with(
      {rclcpp::Parameter("heal_after_sec", 10.0), rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"})});
  FakeFaultManager fm;
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(fm.node);
  const rclcpp::Time t0 = node->now();
  // Quiet long ago, from the same source: once it heals, the reporter sees the service.
  node->note_seen("LOG_READY_bbbb2222", "/x", t0 - rclcpp::Duration::from_seconds(100.0));
  node->note_seen("LOG_X_aaaa1111", "/x", t0);
  size_t sent = 0;
  ASSERT_TRUE(pump_until(
      exec,
      [&]() {
        return (sent += node->heal_quiet_codes(t0 + rclcpp::Duration::from_seconds(9.9))) > 0;
      },
      std::chrono::seconds(10)));
  EXPECT_EQ(sent, 1u) << "only the code quiet for 100 s heals at 9.9 s";
  EXPECT_EQ(node->heal_quiet_codes(t0 + rclcpp::Duration::from_seconds(10.0)), 1u);
  ASSERT_TRUE(pump_until(
      exec,
      [&]() {
        return fm.passed("LOG_X_aaaa1111") >= 1u;
      },
      std::chrono::seconds(5)));
}

TEST_F(LogBridgeTest, Heal_ForgetsTheCooldownSoAReturnReportsAtOnce) {
  // Cooldown 300 s, heal 100 s: without the reset, the line coming back after
  // the heal would be suppressed and the fault would stay HEALED while the
  // problem is back.
  auto node = make_node_with({rclcpp::Parameter("heal_after_sec", 100.0),
                              rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"}),
                              rclcpp::Parameter("report_cooldown_sec", 300.0)});
  FakeFaultManager fm;
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(fm.node);
  const rclcpp::Time t0 = node->now();
  const std::string code = "LOG_X_aaaa1111";
  // A code that starts with the healed one must not lose its cooldown.
  const std::string other = "LOG_X_aaaa1111_LONGER";
  EXPECT_TRUE(node->cooldown_allows(code, Fault::SEVERITY_ERROR, t0));
  EXPECT_TRUE(node->cooldown_allows(other, Fault::SEVERITY_ERROR, t0));
  node->note_seen(code, "/x", t0);
  EXPECT_FALSE(node->cooldown_allows(code, Fault::SEVERITY_ERROR, t0 + rclcpp::Duration::from_seconds(1.0)));
  const auto later = t0 + rclcpp::Duration::from_seconds(101.0);
  size_t sent = 0;
  ASSERT_TRUE(pump_until(
      exec,
      [&]() {
        return (sent += node->heal_quiet_codes(later)) > 0;
      },
      std::chrono::seconds(10)));
  const auto back = t0 + rclcpp::Duration::from_seconds(102.0);
  EXPECT_TRUE(node->cooldown_allows(code, Fault::SEVERITY_ERROR, back));
  EXPECT_FALSE(node->cooldown_allows(other, Fault::SEVERITY_ERROR, back));
}

TEST_F(LogBridgeTest, Heal_NonFiniteOrNegativeStaysOff) {
  for (const double bad : {-1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    auto node = make_node_with(
        {rclcpp::Parameter("heal_after_sec", bad), rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"})});
    node->note_seen("LOG_X_aaaa1111", "/x", rclcpp::Time(0, 0, RCL_ROS_TIME));
    EXPECT_EQ(node->tracked_seen_count(), 0u) << bad;
  }
}

TEST_F(LogBridgeTest, Heal_ValuesADurationCannotHoldAreRefused) {
  // from_seconds(1.0e10) overflows int64 nanoseconds to a negative window: every
  // listed code would be quiet at the next check. Refused, healing stays off.
  auto node = make_node_with(
      {rclcpp::Parameter("heal_after_sec", 1.0e10), rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"})});
  node->note_seen("LOG_X_aaaa1111", "/x", rclcpp::Time(0, 0, RCL_ROS_TIME));
  EXPECT_EQ(node->tracked_seen_count(), 0u);
  // The bound itself is accepted, and a code is not quiet a day later.
  auto at_bound = make_node_with(
      {rclcpp::Parameter("heal_after_sec", 1.0e9), rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"})});
  const rclcpp::Time t0 = at_bound->now();
  at_bound->note_seen("LOG_X_aaaa1111", "/x", t0);
  EXPECT_EQ(at_bound->tracked_seen_count(), 1u);
  EXPECT_TRUE(at_bound->quiet_codes(t0 + rclcpp::Duration::from_seconds(86400.0)).empty());
}

TEST_F(LogBridgeTest, Cooldown_ValuesADurationCannotHoldFallBackToTheDefault) {
  // With 1.0e10 the overflowed window is negative and lets every repeat through;
  // the default 5 s holds a repeat 1 s later and lets one 6 s later through.
  auto node = make_node_with({rclcpp::Parameter("report_cooldown_sec", 1.0e10)});
  const uint8_t error = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
  const rclcpp::Time t0 = node->now();
  EXPECT_TRUE(node->cooldown_allows("LOG_X_aaaa1111", error, t0));
  EXPECT_FALSE(node->cooldown_allows("LOG_X_aaaa1111", error, t0 + rclcpp::Duration::from_seconds(1.0)));
  EXPECT_TRUE(node->cooldown_allows("LOG_X_aaaa1111", error, t0 + rclcpp::Duration::from_seconds(6.0)));
}

TEST_F(LogBridgeTest, Heal_APassedTheReporterDropsKeepsTheCode) {
  // max_pending 1: the first PASSED waits for its answer, so the reporter drops
  // the second code's PASSED in the same pass. That code must stay tracked and
  // get its PASSED in a later pass, else its fault stays CONFIRMED.
  auto node = make_node_with({rclcpp::Parameter("heal_after_sec", 100.0),
                              rclcpp::Parameter("heal_codes", std::vector<std::string>{"*"}),
                              rclcpp::Parameter("fault_reporter.delivery.max_pending", 1)});
  FakeFaultManager fm;
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(fm.node);
  const rclcpp::Time t0 = node->now();
  node->note_seen("LOG_X_FIRST_aaaa1111", "/x", t0);
  node->note_seen("LOG_X_SECOND_bbbb2222", "/x", t0);
  auto * reporter = node->reporter_for("/x");
  ASSERT_TRUE(pump_until(
      exec,
      [&]() {
        return reporter->is_service_ready();
      },
      std::chrono::seconds(10)));
  const auto later = t0 + rclcpp::Duration::from_seconds(101.0);
  // No spin in between: the first PASSED is still waiting when the second comes.
  EXPECT_EQ(node->heal_quiet_codes(later), 1u);
  EXPECT_EQ(node->tracked_seen_count(), 1u);
  size_t sent = 0;
  ASSERT_TRUE(pump_until(
      exec,
      [&]() {
        return (sent += node->heal_quiet_codes(later)) > 0;
      },
      std::chrono::seconds(10)));
  EXPECT_EQ(sent, 1u);
  EXPECT_EQ(node->tracked_seen_count(), 0u);
  ASSERT_TRUE(pump_until(
      exec,
      [&]() {
        return fm.passed("LOG_X_FIRST_aaaa1111") == 1 && fm.passed("LOG_X_SECOND_bbbb2222") == 1;
      },
      std::chrono::seconds(5)));
}

TEST_F(LogBridgeTest, Heal_ACheckForAnEvictedReporterEvictsNoOther) {
  // max_tracked_nodes 2: /a is evicted by /b and /c. A heal check for /a must
  // not evict /b, which still logs and holds LocalFilter counts.
  auto node = make_node_with({rclcpp::Parameter("max_tracked_nodes", 2)});
  node->reporter_for("/a");
  auto * b = node->reporter_for("/b");
  auto * c = node->reporter_for("/c");  // evicts /a
  ASSERT_EQ(node->tracked_reporter_count(), 2u);
  node->reporter_for("/a", /*touch=*/false);
  EXPECT_EQ(node->tracked_reporter_count(), 3u);
  EXPECT_EQ(node->reporter_for("/b", /*touch=*/false), b);
  EXPECT_EQ(node->reporter_for("/c", /*touch=*/false), c);
  EXPECT_EQ(node->tracked_reporter_count(), 3u);
  // The next node that logs brings the map back to the cap, the heal-check
  // reporter first, then the least-recently-used node that logs (/b).
  node->reporter_for("/d");
  EXPECT_EQ(node->tracked_reporter_count(), 2u);
  EXPECT_EQ(node->reporter_for("/c", /*touch=*/false), c);
}

// --- Node eligibility (include/exclude) ---

TEST_F(LogBridgeTest, NodeEligibility_DefaultAllows) {
  auto node = std::make_shared<LogBridgeNode>();
  EXPECT_TRUE(node->node_is_eligible("/any_node"));
}

TEST_F(LogBridgeTest, NodeEligibility_ExcludeSubstring) {
  auto node = make_node_with({rclcpp::Parameter("exclude_nodes", std::vector<std::string>{"chatty"})});
  EXPECT_FALSE(node->node_is_eligible("/chatty_logger"));
  EXPECT_TRUE(node->node_is_eligible("/planner_server"));
}

TEST_F(LogBridgeTest, NodeEligibility_IncludeOnlySubstring) {
  auto node = make_node_with({rclcpp::Parameter("include_only_nodes", std::vector<std::string>{"planner"})});
  EXPECT_TRUE(node->node_is_eligible("/planner_server"));
  EXPECT_FALSE(node->node_is_eligible("/amcl"));
}

// Matched on the raw logger name (msg->name), which is what log_callback feeds
// it - including the namespaced form "robot1.fault_manager" that node_source_id
// would otherwise collapse to "/robot1".
TEST_F(LogBridgeTest, MedkitStackLogger_MatchesOwnInfra) {
  EXPECT_TRUE(LogBridgeNode::is_medkit_stack_logger("fault_manager"));
  EXPECT_TRUE(LogBridgeNode::is_medkit_stack_logger("robot1.fault_manager"));
  EXPECT_TRUE(LogBridgeNode::is_medkit_stack_logger("ros2_medkit_gateway"));
  EXPECT_TRUE(LogBridgeNode::is_medkit_stack_logger("diagnostic_bridge"));
  EXPECT_TRUE(LogBridgeNode::is_medkit_stack_logger("action_status_bridge"));
}

TEST_F(LogBridgeTest, MedkitStackLogger_AllowsApplicationNodes) {
  EXPECT_FALSE(LogBridgeNode::is_medkit_stack_logger("bt_navigator"));
  EXPECT_FALSE(LogBridgeNode::is_medkit_stack_logger("robot1.controller_server"));
  EXPECT_FALSE(LogBridgeNode::is_medkit_stack_logger("amcl"));
}

// The exclude_medkit_stack toggle gates the skip in log_callback (mirrors
// Cooldown_ZeroDisables for the param path).
TEST_F(LogBridgeTest, MedkitStack_SkippedByDefault) {
  auto node = make_node_with({});
  EXPECT_TRUE(node->skips_medkit_stack("fault_manager"));
  EXPECT_TRUE(node->skips_medkit_stack("robot1.fault_manager"));
  EXPECT_FALSE(node->skips_medkit_stack("bt_navigator"));
}

TEST_F(LogBridgeTest, MedkitStack_ToggleDisables) {
  auto node = make_node_with({rclcpp::Parameter("exclude_medkit_stack", false)});
  EXPECT_FALSE(node->skips_medkit_stack("fault_manager"));
}

// --- source_id normalization to node FQN (entity association) ---

TEST_F(LogBridgeTest, NodeSourceId_PrependsLeadingSlash) {
  EXPECT_EQ(LogBridgeNode::node_source_id("bt_navigator"), "/bt_navigator");
  EXPECT_EQ(LogBridgeNode::node_source_id("planner_server"), "/planner_server");
}

TEST_F(LogBridgeTest, NodeSourceId_KeepsExistingSlash) {
  EXPECT_EQ(LogBridgeNode::node_source_id("/amcl"), "/amcl");
}

TEST_F(LogBridgeTest, NodeSourceId_StripsSubLoggerSuffix) {
  // A logger name with a sub-logger suffix maps to the node FQN.
  EXPECT_EQ(LogBridgeNode::node_source_id("controller_manager.resource_manager"), "/controller_manager");
}

// --- resolve_namespaced_nodes: the node of a log line from the ROS graph ---

namespace {
// Poll source_id_for until it returns `want` or the deadline passes. The graph
// sees a new node after discovery, and the bridge reloads the node list at most
// once a second, so a single call right after the node starts can still miss.
std::string resolve_within(LogBridgeNode & bridge, const std::string & log_name, const std::string & want) {
  std::string got;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline) {
    got = bridge.source_id_for(log_name);
    if (got == want) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return got;
}
}  // namespace

TEST_F(LogBridgeTest, SourceIdFor_OffKeepsTheFirstSegment) {
  auto bridge = make_node_with({rclcpp::Parameter("resolve_namespaced_nodes", false)});
  auto station = std::make_shared<rclcpp::Node>("qa_edge", "/cell_7/line_b");
  // Wait until the bridge's graph has the node, so the check below is made
  // while the node is in the graph.
  bool in_graph = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!in_graph && std::chrono::steady_clock::now() < deadline) {
    const auto names = bridge->get_node_names();
    in_graph = std::find(names.begin(), names.end(), "/cell_7/line_b/qa_edge") != names.end();
    if (!in_graph) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  ASSERT_TRUE(in_graph);
  // Off: the namespaced node is still collapsed to its namespace, even though
  // it is in the graph.
  EXPECT_EQ(bridge->source_id_for("cell_7.line_b.qa_edge"), "/cell_7");
  EXPECT_EQ(bridge->source_id_for("controller_manager.resource_manager"), "/controller_manager");
}

TEST_F(LogBridgeTest, SourceIdFor_ResolvesANamespacedNodeByDefault) {
  auto bridge = std::make_shared<LogBridgeNode>();
  auto station3 = std::make_shared<rclcpp::Node>("qa_edge", "/cell_7/line_b/station_03");
  auto station4 = std::make_shared<rclcpp::Node>("qa_edge", "/cell_7/line_b/station_04");

  EXPECT_EQ(resolve_within(*bridge, "cell_7.line_b.station_03.qa_edge", "/cell_7/line_b/station_03/qa_edge"),
            "/cell_7/line_b/station_03/qa_edge");
  EXPECT_EQ(resolve_within(*bridge, "cell_7.line_b.station_04.qa_edge.sub", "/cell_7/line_b/station_04/qa_edge"),
            "/cell_7/line_b/station_04/qa_edge");
  // The two same-named nodes now get different codes for the same message.
  EXPECT_NE(bridge->generate_fault_code(bridge->source_id_for("cell_7.line_b.station_03.qa_edge"), "camera lost"),
            bridge->generate_fault_code(bridge->source_id_for("cell_7.line_b.station_04.qa_edge"), "camera lost"));
}

TEST_F(LogBridgeTest, SourceIdFor_LongerNodeThatJoinsLaterWins) {
  auto bridge = std::make_shared<LogBridgeNode>();
  auto robot = std::make_shared<rclcpp::Node>("robot1");
  EXPECT_EQ(resolve_within(*bridge, "robot1.arm", "/robot1"), "/robot1");
  // /robot1/arm starts after the list was loaded. robot1.arm still matches
  // /robot1, so only the graph change makes the bridge reload and find it.
  auto arm = std::make_shared<rclcpp::Node>("arm", "/robot1");
  EXPECT_EQ(resolve_within(*bridge, "robot1.arm", "/robot1/arm"), "/robot1/arm");
}

TEST_F(LogBridgeTest, SourceIdFor_NoMatchFallsBackToTheFirstSegment) {
  auto bridge = make_node_with({rclcpp::Parameter("resolve_namespaced_nodes", true)});
  // No such node in the graph: same answer as with the option off.
  EXPECT_EQ(bridge->source_id_for("ghost_ns.gone_node"), "/ghost_ns");
  EXPECT_EQ(bridge->source_id_for("plain_node"), "/plain_node");
}

// --- Per-code forward cooldown ---

TEST_F(LogBridgeTest, Cooldown_FirstPassesThenSuppressedThenReopens) {
  auto node = std::make_shared<LogBridgeNode>();
  const rclcpp::Time t0(0, 0, RCL_ROS_TIME);
  // First occurrence forwarded; same code+severity within the 5s window suppressed.
  EXPECT_TRUE(node->cooldown_allows("LOG_X_aaaa1111", Fault::SEVERITY_ERROR, t0));
  EXPECT_FALSE(
      node->cooldown_allows("LOG_X_aaaa1111", Fault::SEVERITY_ERROR, t0 + rclcpp::Duration::from_seconds(1.0)));
  // A different code is independent.
  EXPECT_TRUE(node->cooldown_allows("LOG_X_bbbb2222", Fault::SEVERITY_ERROR, t0 + rclcpp::Duration::from_seconds(1.0)));
  // After the window the original code reopens.
  EXPECT_TRUE(node->cooldown_allows("LOG_X_aaaa1111", Fault::SEVERITY_ERROR, t0 + rclcpp::Duration::from_seconds(6.0)));
}

TEST_F(LogBridgeTest, Cooldown_KeyedBySeverity_EscalationNotSuppressed) {
  auto node = std::make_shared<LogBridgeNode>();
  const rclcpp::Time t0(0, 0, RCL_ROS_TIME);
  // A same-code escalation to a higher severity is a distinct (code, severity)
  // and must pass even within the window.
  EXPECT_TRUE(node->cooldown_allows("LOG_X_aaaa1111", Fault::SEVERITY_ERROR, t0));
  EXPECT_TRUE(
      node->cooldown_allows("LOG_X_aaaa1111", Fault::SEVERITY_CRITICAL, t0 + rclcpp::Duration::from_seconds(1.0)));
  // ...but a repeat of the same (code, severity) is still bounded.
  EXPECT_FALSE(
      node->cooldown_allows("LOG_X_aaaa1111", Fault::SEVERITY_ERROR, t0 + rclcpp::Duration::from_seconds(1.0)));
}

TEST_F(LogBridgeTest, Cooldown_ZeroDisables) {
  auto node = make_node_with({rclcpp::Parameter("report_cooldown_sec", 0.0)});
  const rclcpp::Time t0(0, 0, RCL_ROS_TIME);
  // With cooldown disabled, every occurrence passes.
  EXPECT_TRUE(node->cooldown_allows("LOG_X_aaaa1111", Fault::SEVERITY_ERROR, t0));
  EXPECT_TRUE(node->cooldown_allows("LOG_X_aaaa1111", Fault::SEVERITY_ERROR, t0));
}

// --- Per-node reporter lifecycle (reuse + bounded LRU eviction) ---

TEST_F(LogBridgeTest, ReporterReuse_SameSourceReturnsSameInstance) {
  auto node = std::make_shared<LogBridgeNode>();
  auto * a = node->reporter_for("/planner_server");
  auto * b = node->reporter_for("/planner_server");
  EXPECT_EQ(a, b);
  EXPECT_EQ(node->tracked_reporter_count(), 1u);
  auto * c = node->reporter_for("/amcl");
  EXPECT_NE(a, c);
  EXPECT_EQ(node->tracked_reporter_count(), 2u);
}

TEST_F(LogBridgeTest, ReporterBound_LruEviction) {
  auto node = make_node_with({rclcpp::Parameter("max_tracked_nodes", 2)});
  node->reporter_for("/n1");
  node->reporter_for("/n2");
  // Touch n1 so n2 becomes least-recently-used.
  node->reporter_for("/n1");
  node->reporter_for("/n3");  // evicts n2
  EXPECT_EQ(node->tracked_reporter_count(), 2u);
  // n1 survived the eviction: fetching it again returns the cached reporter
  // without growing the count.
  auto * n1_again = node->reporter_for("/n1");
  EXPECT_NE(n1_again, nullptr);
  EXPECT_EQ(node->tracked_reporter_count(), 2u);
}

TEST_F(LogBridgeTest, NodeCreation) {
  auto node = std::make_shared<LogBridgeNode>();
  EXPECT_NE(node, nullptr);
  EXPECT_STREQ(node->get_name(), "log_bridge");
}

int main(int argc, char ** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
