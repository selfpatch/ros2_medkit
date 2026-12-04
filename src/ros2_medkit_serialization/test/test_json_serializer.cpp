// Copyright 2026 Selfpatch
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

#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <test_msgs/msg/arrays.hpp>
#include <test_msgs/msg/basic_types.hpp>
#include <test_msgs/msg/unbounded_sequences.hpp>

#include <cmath>
#include <cstdint>
#include <limits>

#include "ros2_medkit_serialization/json_serializer.hpp"
#include "ros2_medkit_serialization/type_cache.hpp"
#include "ros2_medkit_serialization/vendored/dynmsg/msg_parser.hpp"

namespace ros2_medkit_serialization {

class JsonSerializerTest : public ::testing::Test {
 protected:
  void SetUp() override {
    TypeCache::instance().clear();
  }

  JsonSerializer serializer_;
};

// YAML ↔ JSON conversion tests

TEST_F(JsonSerializerTest, YamlToJsonNull) {
  YAML::Node yaml;
  auto json = JsonSerializer::yaml_to_json(yaml);
  EXPECT_TRUE(json.is_null());
}

TEST_F(JsonSerializerTest, YamlToJsonBool) {
  YAML::Node yaml;
  yaml = true;
  auto json = JsonSerializer::yaml_to_json(yaml);
  EXPECT_TRUE(json.is_boolean());
  EXPECT_TRUE(json.get<bool>());
}

TEST_F(JsonSerializerTest, YamlToJsonInteger) {
  YAML::Node yaml;
  yaml = 42;
  auto json = JsonSerializer::yaml_to_json(yaml);
  EXPECT_TRUE(json.is_number_integer());
  EXPECT_EQ(json.get<int>(), 42);
}

TEST_F(JsonSerializerTest, YamlToJsonFloat) {
  YAML::Node yaml;
  yaml = 3.14;
  auto json = JsonSerializer::yaml_to_json(yaml);
  EXPECT_TRUE(json.is_number_float());
  EXPECT_NEAR(json.get<double>(), 3.14, 0.001);
}

TEST_F(JsonSerializerTest, YamlToJsonString) {
  YAML::Node yaml;
  yaml = "hello";
  auto json = JsonSerializer::yaml_to_json(yaml);
  EXPECT_TRUE(json.is_string());
  EXPECT_EQ(json.get<std::string>(), "hello");
}

TEST_F(JsonSerializerTest, YamlToJsonArray) {
  YAML::Node yaml;
  yaml.push_back(1);
  yaml.push_back(2);
  yaml.push_back(3);
  auto json = JsonSerializer::yaml_to_json(yaml);
  EXPECT_TRUE(json.is_array());
  EXPECT_EQ(json.size(), 3U);
  EXPECT_EQ(json[0].get<int>(), 1);
  EXPECT_EQ(json[1].get<int>(), 2);
  EXPECT_EQ(json[2].get<int>(), 3);
}

TEST_F(JsonSerializerTest, YamlToJsonObject) {
  YAML::Node yaml;
  yaml["name"] = "test";
  yaml["value"] = 123;
  auto json = JsonSerializer::yaml_to_json(yaml);
  EXPECT_TRUE(json.is_object());
  EXPECT_EQ(json["name"].get<std::string>(), "test");
  EXPECT_EQ(json["value"].get<int>(), 123);
}

TEST_F(JsonSerializerTest, JsonToYamlNull) {
  nlohmann::json json = nullptr;
  auto yaml = JsonSerializer::json_to_yaml(json);
  EXPECT_TRUE(yaml.IsNull());
}

TEST_F(JsonSerializerTest, JsonToYamlBool) {
  nlohmann::json json = true;
  auto yaml = JsonSerializer::json_to_yaml(json);
  EXPECT_TRUE(yaml.IsScalar());
  EXPECT_TRUE(yaml.as<bool>());
}

TEST_F(JsonSerializerTest, JsonToYamlInteger) {
  nlohmann::json json = 42;
  auto yaml = JsonSerializer::json_to_yaml(json);
  EXPECT_TRUE(yaml.IsScalar());
  EXPECT_EQ(yaml.as<int>(), 42);
}

TEST_F(JsonSerializerTest, JsonToYamlFloat) {
  nlohmann::json json = 3.14;
  auto yaml = JsonSerializer::json_to_yaml(json);
  EXPECT_TRUE(yaml.IsScalar());
  EXPECT_NEAR(yaml.as<double>(), 3.14, 0.001);
}

TEST_F(JsonSerializerTest, JsonToYamlString) {
  nlohmann::json json = "hello";
  auto yaml = JsonSerializer::json_to_yaml(json);
  EXPECT_TRUE(yaml.IsScalar());
  EXPECT_EQ(yaml.as<std::string>(), "hello");
}

TEST_F(JsonSerializerTest, JsonToYamlArray) {
  nlohmann::json json = {1, 2, 3};
  auto yaml = JsonSerializer::json_to_yaml(json);
  EXPECT_TRUE(yaml.IsSequence());
  EXPECT_EQ(yaml.size(), 3U);
}

TEST_F(JsonSerializerTest, JsonToYamlObject) {
  nlohmann::json json = {{"name", "test"}, {"value", 123}};
  auto yaml = JsonSerializer::json_to_yaml(json);
  EXPECT_TRUE(yaml.IsMap());
  EXPECT_EQ(yaml["name"].as<std::string>(), "test");
  EXPECT_EQ(yaml["value"].as<int>(), 123);
}

// Message serialization tests

TEST_F(JsonSerializerTest, ToJsonStdMsgsString) {
  std_msgs::msg::String msg;
  msg.data = "hello world";

  auto type_info = TypeCache::instance().get_message_type_info("std_msgs", "String");
  ASSERT_NE(type_info, nullptr);

  auto json = serializer_.to_json(type_info, &msg);
  EXPECT_TRUE(json.is_object());
  EXPECT_EQ(json["data"].get<std::string>(), "hello world");
}

TEST_F(JsonSerializerTest, ToJsonStdMsgsInt32) {
  std_msgs::msg::Int32 msg;
  msg.data = 42;

  auto type_info = TypeCache::instance().get_message_type_info("std_msgs", "Int32");
  ASSERT_NE(type_info, nullptr);

  auto json = serializer_.to_json(type_info, &msg);
  EXPECT_TRUE(json.is_object());
  EXPECT_EQ(json["data"].get<int>(), 42);
}

TEST_F(JsonSerializerTest, ToJsonGeometryMsgsPoint) {
  geometry_msgs::msg::Point msg;
  msg.x = 1.0;
  msg.y = 2.0;
  msg.z = 3.0;

  auto type_info = TypeCache::instance().get_message_type_info("geometry_msgs", "Point");
  ASSERT_NE(type_info, nullptr);

  auto json = serializer_.to_json(type_info, &msg);
  EXPECT_TRUE(json.is_object());
  EXPECT_NEAR(json["x"].get<double>(), 1.0, 0.001);
  EXPECT_NEAR(json["y"].get<double>(), 2.0, 0.001);
  EXPECT_NEAR(json["z"].get<double>(), 3.0, 0.001);
}

TEST_F(JsonSerializerTest, ToJsonWithTypeString) {
  std_msgs::msg::String msg;
  msg.data = "test";

  auto json = serializer_.to_json("std_msgs/msg/String", &msg);
  EXPECT_EQ(json["data"].get<std::string>(), "test");
}

TEST_F(JsonSerializerTest, FromJsonStdMsgsString) {
  nlohmann::json json = {{"data", "hello"}};

  auto type_info = TypeCache::instance().get_message_type_info("std_msgs", "String");
  ASSERT_NE(type_info, nullptr);

  auto ros_msg = serializer_.from_json(type_info, json);
  ASSERT_NE(ros_msg.data, nullptr);

  auto * msg = reinterpret_cast<std_msgs::msg::String *>(ros_msg.data);
  EXPECT_EQ(msg->data, "hello");

  // Clean up
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);
}

TEST_F(JsonSerializerTest, FromJsonGeometryMsgsPoint) {
  nlohmann::json json = {{"x", 1.5}, {"y", 2.5}, {"z", 3.5}};

  auto ros_msg = serializer_.from_json("geometry_msgs/msg/Point", json);
  ASSERT_NE(ros_msg.data, nullptr);

  auto * msg = reinterpret_cast<geometry_msgs::msg::Point *>(ros_msg.data);
  EXPECT_NEAR(msg->x, 1.5, 0.001);
  EXPECT_NEAR(msg->y, 2.5, 0.001);
  EXPECT_NEAR(msg->z, 3.5, 0.001);

  // Clean up
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);
}

// --- Reads follow the type of each member (#798) ---

TEST_F(JsonSerializerTest, ToJsonStringThatLooksLikeANumberStaysAString) {
  auto type_info = TypeCache::instance().get_message_type_info("std_msgs", "String");
  ASSERT_NE(type_info, nullptr);
  for (const std::string text : {"123", "-4.5", "true", "no", "", "~", "null"}) {
    std_msgs::msg::String msg;
    msg.data = text;
    auto json = serializer_.to_json(type_info, &msg);
    ASSERT_TRUE(json["data"].is_string()) << "'" << text << "' read as " << json["data"].dump();
    EXPECT_EQ(json["data"].get<std::string>(), text);
  }
}

TEST_F(JsonSerializerTest, ToJsonEmptyArrayIsAnEmptyArray) {
  test_msgs::msg::UnboundedSequences msg;
  msg.int32_values = {};
  msg.basic_types_values = {};
  msg.string_values = {};
  auto json = serializer_.to_json("test_msgs/msg/UnboundedSequences", &msg);
  EXPECT_EQ(json["int32_values"], nlohmann::json::array());
  EXPECT_EQ(json["basic_types_values"], nlohmann::json::array());
  EXPECT_EQ(json["string_values"], nlohmann::json::array());
}

TEST_F(JsonSerializerTest, ToJsonIntegersAreExactIntegers) {
  test_msgs::msg::BasicTypes msg;
  msg.uint64_value = std::numeric_limits<uint64_t>::max();
  msg.int64_value = std::numeric_limits<int64_t>::min();
  msg.uint8_value = 255;
  msg.int8_value = -128;
  msg.byte_value = 200;
  auto json = serializer_.to_json("test_msgs/msg/BasicTypes", &msg);
  ASSERT_TRUE(json["uint64_value"].is_number_unsigned()) << json["uint64_value"].dump();
  EXPECT_EQ(json["uint64_value"].get<uint64_t>(), std::numeric_limits<uint64_t>::max());
  ASSERT_TRUE(json["int64_value"].is_number_integer());
  EXPECT_EQ(json["int64_value"].get<int64_t>(), std::numeric_limits<int64_t>::min());
  EXPECT_EQ(json["uint8_value"], 255);
  EXPECT_EQ(json["int8_value"], -128);
  EXPECT_EQ(json["byte_value"], 200);
}

TEST_F(JsonSerializerTest, ToJsonFloatIsANumberAndNonFiniteIsAString) {
  test_msgs::msg::UnboundedSequences msg;
  msg.float64_values = {1.0, -2.5, std::nan(""), std::numeric_limits<double>::infinity(),
                        -std::numeric_limits<double>::infinity()};
  auto json = serializer_.to_json("test_msgs/msg/UnboundedSequences", &msg);
  const auto & values = json["float64_values"];
  ASSERT_EQ(values.size(), 5u);
  // A float is a JSON number with a fraction, also when the value is whole.
  EXPECT_TRUE(values[0].is_number_float());
  EXPECT_EQ(values[0].get<double>(), 1.0);
  EXPECT_EQ(values[1].get<double>(), -2.5);
  // JSON has no number for these; they stay the strings they were before.
  EXPECT_EQ(values[2], ".nan");
  EXPECT_EQ(values[3], ".inf");
  EXPECT_EQ(values[4], "-.inf");
}

TEST_F(JsonSerializerTest, ToJsonBoolIsABool) {
  test_msgs::msg::BasicTypes msg;
  msg.bool_value = true;
  auto json = serializer_.to_json("test_msgs/msg/BasicTypes", &msg);
  EXPECT_EQ(json["bool_value"], true);
}

TEST_F(JsonSerializerTest, GetDefaultsHaveTheTypesOfTheMembers) {
  // The default_value template: an array is an array, empty or not.
  auto json = serializer_.get_defaults("test_msgs/msg/UnboundedSequences");
  EXPECT_EQ(json["int32_values"], nlohmann::json::array());
  EXPECT_EQ(json["basic_types_values"], nlohmann::json::array());
  EXPECT_EQ(json["int32_values_default"], nlohmann::json::array({0, 2147483647, -2147483648LL}));
  EXPECT_EQ(json["string_values_default"], nlohmann::json::array({"", "max value", "min value"}));
}

TEST_F(JsonSerializerTest, ToJsonRoundTripsThroughFromJson) {
  test_msgs::msg::UnboundedSequences msg;
  msg.string_values = {"123", "true"};
  msg.uint64_values = {std::numeric_limits<uint64_t>::max()};
  auto json = serializer_.to_json("test_msgs/msg/UnboundedSequences", &msg);

  auto ros_msg = serializer_.from_json("test_msgs/msg/UnboundedSequences", json);
  ASSERT_NE(ros_msg.data, nullptr);
  auto * back = reinterpret_cast<test_msgs::msg::UnboundedSequences *>(ros_msg.data);
  EXPECT_EQ(back->string_values, msg.string_values);
  EXPECT_EQ(back->uint64_values, msg.uint64_values);
  EXPECT_TRUE(back->int32_values.empty());

  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);
}

// test_msgs/msg/Arrays has `BasicTypes[3] basic_types_values`: a fixed array of
// nested messages, followed by more members.
TEST_F(JsonSerializerTest, FromJsonFixedArrayOfMessagesFillsEverySlot) {
  nlohmann::json json = {
      {"basic_types_values", {{{"int32_value", 1}}, {{"int32_value", 2}}, {{"int32_value", 3}}}},
      {"alignment_check", 42},
  };

  auto ros_msg = serializer_.from_json("test_msgs/msg/Arrays", json);
  ASSERT_NE(ros_msg.data, nullptr);

  auto * msg = reinterpret_cast<test_msgs::msg::Arrays *>(ros_msg.data);
  EXPECT_EQ(msg->basic_types_values[0].int32_value, 1);
  EXPECT_EQ(msg->basic_types_values[1].int32_value, 2);
  EXPECT_EQ(msg->basic_types_values[2].int32_value, 3);
  EXPECT_EQ(msg->alignment_check, 42);

  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);
}

TEST_F(JsonSerializerTest, FromJsonFixedArrayOfMessagesRefusesMoreElementsThanTheArray) {
  // A fourth element was written past the end of the array, over the members
  // that follow it, and a PUT with it crashed the gateway (#798).
  nlohmann::json json = {
      {"basic_types_values", {{{"int32_value", 1}}, {{"int32_value", 2}}, {{"int32_value", 3}}, {{"int32_value", 4}}}},
  };

  EXPECT_THROW(serializer_.from_json("test_msgs/msg/Arrays", json), JsonConversionError);
}

TEST_F(JsonSerializerTest, DynmsgFixedArrayOfMessagesDoesNotWritePastTheArray) {
  // from_json frees the message when dynmsg throws, so the tests above also
  // pass for a parser that writes the extra element first and throws after it.
  // This one calls dynmsg itself and looks at the members after the array:
  // without the bound check a fourth element {int32_value: 777} changed
  // defaults_values[0] to 9, 3 and 0. It also keeps the bound check covered
  // once from_json refuses such data before dynmsg runs.
  const auto * type_info = TypeCache::instance().get_message_type_info("test_msgs", "Arrays");
  ASSERT_NE(type_info, nullptr);
  test_msgs::msg::Arrays msg;
  ASSERT_EQ(msg.defaults_values[0].int8_value, -50);
  ASSERT_EQ(msg.defaults_values[0].uint8_value, 200);
  ASSERT_EQ(msg.defaults_values[0].int16_value, -1000);

  const std::string yaml =
      "basic_types_values: [{int32_value: 1}, {int32_value: 2}, {int32_value: 3}, {int32_value: 777}]";
  EXPECT_THROW(dynmsg::cpp::yaml_and_typeinfo_to_rosmsg(type_info, yaml, &msg), std::runtime_error);

  EXPECT_EQ(msg.defaults_values[0].int8_value, -50);
  EXPECT_EQ(msg.defaults_values[0].uint8_value, 200);
  EXPECT_EQ(msg.defaults_values[0].int16_value, -1000);
}

TEST_F(JsonSerializerTest, SerializeFixedArrayOfMessagesRefusesMoreElementsThanTheArray) {
  // The path of a topic write: refused with a SerializationError, which the
  // gateway answers with an error response.
  nlohmann::json json = {
      {"basic_types_values", {{{"int32_value", 1}}, {{"int32_value", 2}}, {{"int32_value", 3}}, {{"int32_value", 4}}}},
  };

  EXPECT_THROW(serializer_.serialize("test_msgs/msg/Arrays", json), SerializationError);
}

TEST_F(JsonSerializerTest, FromJsonToExistingMessage) {
  nlohmann::json json = {{"data", "populated"}};
  std_msgs::msg::String msg;

  auto type_info = TypeCache::instance().get_message_type_info("std_msgs", "String");
  ASSERT_NE(type_info, nullptr);

  serializer_.from_json_to_message(type_info, json, &msg);
  EXPECT_EQ(msg.data, "populated");
}

// Schema tests

TEST_F(JsonSerializerTest, GetSchemaStdMsgsString) {
  auto schema = serializer_.get_schema("std_msgs/msg/String");
  EXPECT_EQ(schema["type"].get<std::string>(), "object");
  EXPECT_TRUE(schema.contains("properties"));
  EXPECT_TRUE(schema["properties"].contains("data"));
  EXPECT_EQ(schema["properties"]["data"]["type"].get<std::string>(), "string");
}

TEST_F(JsonSerializerTest, GetSchemaGeometryMsgsPoint) {
  auto schema = serializer_.get_schema("geometry_msgs/msg/Point");
  EXPECT_EQ(schema["type"].get<std::string>(), "object");
  EXPECT_TRUE(schema["properties"].contains("x"));
  EXPECT_TRUE(schema["properties"].contains("y"));
  EXPECT_TRUE(schema["properties"].contains("z"));
  EXPECT_EQ(schema["properties"]["x"]["type"].get<std::string>(), "number");
}

// Default values tests

TEST_F(JsonSerializerTest, GetSchemaCarriesTheLimitsOfTheType) {
  // string<=22
  auto strings = serializer_.get_schema("test_msgs/msg/Strings");
  EXPECT_EQ(strings["properties"]["bounded_string_value"]["maxLength"], 22);
  EXPECT_FALSE(strings["properties"]["string_value"].contains("maxLength"));

  // T[<=3]: maxItems only
  auto bounded = serializer_.get_schema("test_msgs/msg/BoundedSequences");
  EXPECT_EQ(bounded["properties"]["int32_values"]["type"], "array");
  EXPECT_EQ(bounded["properties"]["int32_values"]["maxItems"], 3);
  EXPECT_FALSE(bounded["properties"]["int32_values"].contains("minItems"));
  EXPECT_EQ(bounded["properties"]["basic_types_values"]["maxItems"], 3);

  // T[3]: minItems and maxItems; T[]: neither
  auto arrays = serializer_.get_schema("test_msgs/msg/Arrays");
  EXPECT_EQ(arrays["properties"]["int32_values"]["minItems"], 3);
  EXPECT_EQ(arrays["properties"]["int32_values"]["maxItems"], 3);
  auto unbounded = serializer_.get_schema("test_msgs/msg/UnboundedSequences");
  EXPECT_FALSE(unbounded["properties"]["int32_values"].contains("maxItems"));

  // The range of each integer type; byte and char are integers like uint8.
  auto basic = serializer_.get_schema("test_msgs/msg/BasicTypes");
  const auto & p = basic["properties"];
  EXPECT_EQ(p["int8_value"]["minimum"], -128);
  EXPECT_EQ(p["int8_value"]["maximum"], 127);
  EXPECT_EQ(p["uint8_value"]["minimum"], 0);
  EXPECT_EQ(p["uint8_value"]["maximum"], 255);
  EXPECT_EQ(p["byte_value"]["type"], "integer");
  EXPECT_EQ(p["byte_value"]["maximum"], 255);
  EXPECT_EQ(p["char_value"]["type"], "integer");
  EXPECT_EQ(p["char_value"]["maximum"], 255);
  EXPECT_EQ(p["uint16_value"]["maximum"], 65535);
  EXPECT_EQ(p["int32_value"]["minimum"], std::numeric_limits<int32_t>::min());
  EXPECT_EQ(p["uint32_value"]["maximum"], std::numeric_limits<uint32_t>::max());
  EXPECT_EQ(p["int64_value"]["minimum"], std::numeric_limits<int64_t>::min());
  EXPECT_EQ(p["uint64_value"]["maximum"], std::numeric_limits<uint64_t>::max());
  EXPECT_EQ(p["float64_value"]["type"], "number");
  EXPECT_FALSE(p["float64_value"].contains("maximum"));
}

TEST_F(JsonSerializerTest, GetDefaultsStdMsgsString) {
  auto defaults = serializer_.get_defaults("std_msgs/msg/String");
  EXPECT_TRUE(defaults.is_object());
  EXPECT_TRUE(defaults.contains("data"));
  EXPECT_EQ(defaults["data"].get<std::string>(), "");
}

TEST_F(JsonSerializerTest, GetDefaultsStdMsgsInt32) {
  auto defaults = serializer_.get_defaults("std_msgs/msg/Int32");
  EXPECT_TRUE(defaults.is_object());
  EXPECT_TRUE(defaults.contains("data"));
  EXPECT_EQ(defaults["data"].get<int>(), 0);
}

// Error handling tests

TEST_F(JsonSerializerTest, ToJsonNullTypeInfoThrows) {
  int dummy = 0;
  EXPECT_THROW(serializer_.to_json(nullptr, &dummy), JsonConversionError);
}

TEST_F(JsonSerializerTest, ToJsonNullDataThrows) {
  auto type_info = TypeCache::instance().get_message_type_info("std_msgs", "String");
  ASSERT_NE(type_info, nullptr);
  EXPECT_THROW(serializer_.to_json(type_info, nullptr), JsonConversionError);
}

TEST_F(JsonSerializerTest, FromJsonNullTypeInfoThrows) {
  nlohmann::json json = {{"data", "test"}};
  EXPECT_THROW(serializer_.from_json(nullptr, json), JsonConversionError);
}

TEST_F(JsonSerializerTest, InvalidTypeStringThrows) {
  std_msgs::msg::String msg;
  EXPECT_THROW(serializer_.to_json("invalid/type/Name", &msg), TypeNotFoundError);
}

// Round-trip tests

TEST_F(JsonSerializerTest, RoundTripStdMsgsString) {
  std_msgs::msg::String original;
  original.data = "round trip test";

  auto json = serializer_.to_json("std_msgs/msg/String", &original);
  auto ros_msg = serializer_.from_json("std_msgs/msg/String", json);

  auto * restored = reinterpret_cast<std_msgs::msg::String *>(ros_msg.data);
  EXPECT_EQ(restored->data, original.data);

  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);
}

TEST_F(JsonSerializerTest, RoundTripGeometryMsgsPoint) {
  geometry_msgs::msg::Point original;
  original.x = 1.234;
  original.y = 5.678;
  original.z = 9.012;

  auto json = serializer_.to_json("geometry_msgs/msg/Point", &original);
  auto ros_msg = serializer_.from_json("geometry_msgs/msg/Point", json);

  auto * restored = reinterpret_cast<geometry_msgs::msg::Point *>(ros_msg.data);
  EXPECT_NEAR(restored->x, original.x, 0.0001);
  EXPECT_NEAR(restored->y, original.y, 0.0001);
  EXPECT_NEAR(restored->z, original.z, 0.0001);

  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);
}

}  // namespace ros2_medkit_serialization

int main(int argc, char ** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
