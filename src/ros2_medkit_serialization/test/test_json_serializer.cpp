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
#include <test_msgs/msg/bounded_sequences.hpp>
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

  EXPECT_THROW(serializer_.from_json("test_msgs/msg/Arrays", json), InvalidMessageError);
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

// --- Writes are checked against the type before conversion (#798) ---

namespace {

/// "field: message" for each error, to compare in one assertion.
std::vector<std::string> describe(const std::vector<FieldError> & errors) {
  std::vector<std::string> out;
  out.reserve(errors.size());
  for (const auto & e : errors) {
    out.push_back(e.field + ": " + e.message);
  }
  return out;
}

}  // namespace

TEST_F(JsonSerializerTest, ValidateAcceptsWhatToJsonWrites) {
  // Whatever a read gives back can be written back unchanged.
  test_msgs::msg::BasicTypes basic;
  basic.uint64_value = std::numeric_limits<uint64_t>::max();
  basic.int8_value = -128;
  basic.float32_value = 1.5f;
  EXPECT_TRUE(serializer_.validate("test_msgs/msg/BasicTypes", serializer_.to_json("test_msgs/msg/BasicTypes", &basic))
                  .empty());

  // FLT_MAX reads as 3.40282347e+38, which as a double is a little above FLT_MAX.
  for (const float extreme : {std::numeric_limits<float>::max(), std::numeric_limits<float>::lowest()}) {
    test_msgs::msg::BasicTypes at_the_limit;
    at_the_limit.float32_value = extreme;
    EXPECT_EQ(describe(serializer_.validate("test_msgs/msg/BasicTypes",
                                            serializer_.to_json("test_msgs/msg/BasicTypes", &at_the_limit))),
              std::vector<std::string>{})
        << extreme;
  }

  test_msgs::msg::UnboundedSequences seq;
  seq.float64_values = {std::nan(""), std::numeric_limits<double>::infinity()};
  EXPECT_TRUE(
      serializer_
          .validate("test_msgs/msg/UnboundedSequences", serializer_.to_json("test_msgs/msg/UnboundedSequences", &seq))
          .empty());

  for (const char * type : {"test_msgs/msg/Arrays", "test_msgs/msg/BoundedSequences", "test_msgs/msg/Strings",
                            "test_msgs/msg/MultiNested"}) {
    EXPECT_EQ(describe(serializer_.validate(type, serializer_.get_defaults(type))), std::vector<std::string>{}) << type;
  }
}

TEST_F(JsonSerializerTest, ValidateLetsALeftOutFieldKeepItsDefault) {
  EXPECT_TRUE(serializer_.validate("test_msgs/msg/BasicTypes", nlohmann::json::object()).empty());
  EXPECT_TRUE(serializer_.validate("test_msgs/msg/BasicTypes", {{"int32_value", 5}}).empty());
}

TEST_F(JsonSerializerTest, ValidateRefusesAFieldTheTypeDoesNotHave) {
  auto errors = serializer_.validate("std_msgs/msg/String", {{"date", "x"}});
  EXPECT_EQ(describe(errors), std::vector<std::string>{"date: is not a field of std_msgs/msg/String"});

  // Also inside a nested message, named by its path.
  errors = serializer_.validate("geometry_msgs/msg/Pose", {{"position", {{"x", 1.0}, {"w", 1.0}}}});
  EXPECT_EQ(describe(errors), std::vector<std::string>{"position.w: is not a field of geometry_msgs/msg/Point"});
}

TEST_F(JsonSerializerTest, ValidateRefusesTheWrongJsonType) {
  auto errors = serializer_.validate(
      "test_msgs/msg/BasicTypes",
      {{"bool_value", "true"}, {"int32_value", "5"}, {"float64_value", "1.5"}, {"uint8_value", nullptr}});
  EXPECT_EQ(describe(errors), (std::vector<std::string>{
                                  "bool_value: must be a boolean, not a string",
                                  "float64_value: must be a number, not a string",
                                  "int32_value: must be an integer, not a string",
                                  "uint8_value: must be an integer, not null",
                              }));

  errors = serializer_.validate("test_msgs/msg/Strings", {{"string_value", 5}});
  EXPECT_EQ(describe(errors), std::vector<std::string>{"string_value: must be a string, not an integer"});

  errors = serializer_.validate("test_msgs/msg/UnboundedSequences", {{"int32_values", 5}, {"basic_types_values", {1}}});
  EXPECT_EQ(describe(errors), (std::vector<std::string>{
                                  "basic_types_values[0]: must be an object (test_msgs/msg/BasicTypes), not an integer",
                                  "int32_values: must be an array, not an integer",
                              }));

  errors = serializer_.validate("std_msgs/msg/String", nlohmann::json::array());
  EXPECT_EQ(describe(errors), std::vector<std::string>{": must be an object (std_msgs/msg/String), not an array"});
}

TEST_F(JsonSerializerTest, ValidateRefusesAnIntegerOutsideItsType) {
  auto errors =
      serializer_.validate("test_msgs/msg/BasicTypes", {{"uint8_value", 300},
                                                        {"int8_value", -129},
                                                        {"byte_value", -1},
                                                        {"uint32_value", 4294967296LL},
                                                        {"int64_value", std::numeric_limits<uint64_t>::max()}});
  EXPECT_EQ(describe(errors), (std::vector<std::string>{
                                  "byte_value: is -1, outside byte (0 to 255)",
                                  "int64_value: is 18446744073709551615, outside int64 "
                                  "(-9223372036854775808 to 9223372036854775807)",
                                  "int8_value: is -129, outside int8 (-128 to 127)",
                                  "uint32_value: is 4294967296, outside uint32 (0 to 4294967295)",
                                  "uint8_value: is 300, outside uint8 (0 to 255)",
                              }));

  // The ends of each range fit.
  EXPECT_TRUE(serializer_
                  .validate("test_msgs/msg/BasicTypes", {{"uint8_value", 255},
                                                         {"int8_value", -128},
                                                         {"uint64_value", std::numeric_limits<uint64_t>::max()},
                                                         {"int64_value", std::numeric_limits<int64_t>::min()}})
                  .empty());
}

TEST_F(JsonSerializerTest, ValidateTakesAWholeFloatForAnInteger) {
  EXPECT_TRUE(serializer_.validate("test_msgs/msg/BasicTypes", {{"int32_value", 2.0}, {"uint8_value", 255.0}}).empty());

  auto errors = serializer_.validate("test_msgs/msg/BasicTypes", {{"int32_value", 2.5}, {"uint8_value", 256.0}});
  EXPECT_EQ(describe(errors), (std::vector<std::string>{
                                  "int32_value: must be an integer, not 2.5",
                                  "uint8_value: is 256.0, outside uint8 (0 to 255)",
                              }));

  // 2^63 is one past int64, 2^64 one past uint64; both are exact doubles.
  errors = serializer_.validate("test_msgs/msg/BasicTypes",
                                {{"int64_value", 9223372036854775808.0}, {"uint64_value", 18446744073709551616.0}});
  ASSERT_EQ(errors.size(), 2u);
  EXPECT_EQ(errors[0].field, "int64_value");
  EXPECT_EQ(errors[1].field, "uint64_value");

  // The whole float is written as the integer.
  auto ros_msg = serializer_.from_json("test_msgs/msg/BasicTypes", {{"int32_value", 2.0}, {"uint8_value", 255.0}});
  auto * msg = reinterpret_cast<test_msgs::msg::BasicTypes *>(ros_msg.data);
  EXPECT_EQ(msg->int32_value, 2);
  EXPECT_EQ(msg->uint8_value, 255);
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);
}

TEST_F(JsonSerializerTest, ValidateChecksFloatsAndTheirStrings) {
  EXPECT_TRUE(serializer_
                  .validate("test_msgs/msg/BasicTypes",
                            {{"float32_value", 1}, {"float64_value", 1e300}})  // an integer is a number
                  .empty());
  EXPECT_TRUE(serializer_.validate("test_msgs/msg/UnboundedSequences", {{"float64_values", {".nan", ".inf", "-.inf"}}})
                  .empty());

  auto errors = serializer_.validate("test_msgs/msg/BasicTypes", {{"float32_value", 1e39}, {"float64_value", "nan"}});
  EXPECT_EQ(describe(errors), (std::vector<std::string>{
                                  "float32_value: is 1e+39, outside the range of float32",
                                  "float64_value: must be a number, not a string",
                              }));

  // Refused only from 2^128 - 2^103, where a double stops rounding to a finite
  // float32; numpy's 3.4028235e+38 and the double just below the bound round
  // to FLT_MAX.
  const double limit = std::ldexp(1.0, 128) - std::ldexp(1.0, 103);
  for (const double fits : {3.4028235e+38, -3.4028235e+38, std::nextafter(limit, 0.0), -std::nextafter(limit, 0.0)}) {
    EXPECT_TRUE(serializer_.validate("test_msgs/msg/BasicTypes", {{"float32_value", fits}}).empty()) << fits;
  }
  for (const double over : {limit, -limit}) {
    EXPECT_EQ(serializer_.validate("test_msgs/msg/BasicTypes", {{"float32_value", over}}).size(), 1U) << over;
  }
}

TEST_F(JsonSerializerTest, FromJsonWritesBackFloat32AtItsLimits) {
  for (const float extreme : {std::numeric_limits<float>::max(), std::numeric_limits<float>::lowest()}) {
    test_msgs::msg::BasicTypes read;
    read.float32_value = extreme;
    const auto json = serializer_.to_json("test_msgs/msg/BasicTypes", &read);

    auto written = serializer_.from_json("test_msgs/msg/BasicTypes", json);
    ASSERT_NE(written.data, nullptr);
    EXPECT_EQ(reinterpret_cast<test_msgs::msg::BasicTypes *>(written.data)->float32_value, extreme);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    dynmsg::cpp::ros_message_destroy_with_allocator(&written, &allocator);
  }
}

TEST_F(JsonSerializerTest, ValidateChecksTheLengthOfAStringInBytes) {
  // string<=22
  EXPECT_TRUE(serializer_.validate("test_msgs/msg/Strings", {{"bounded_string_value", std::string(22, 'a')}}).empty());

  auto errors = serializer_.validate("test_msgs/msg/Strings", {{"bounded_string_value", std::string(23, 'a')}});
  EXPECT_EQ(describe(errors), std::vector<std::string>{"bounded_string_value: has 23 bytes, the limit is 22"});

  // 12 characters, 24 bytes of UTF-8: over the limit.
  std::string twelve_e_acute;
  for (int i = 0; i < 12; ++i) {
    twelve_e_acute += "\xc3\xa9";  // é
  }
  errors = serializer_.validate("test_msgs/msg/Strings", {{"bounded_string_value", twelve_e_acute}});
  EXPECT_EQ(describe(errors), std::vector<std::string>{"bounded_string_value: has 24 bytes, the limit is 22"});

  // Before, the text was written whole into a field that cannot hold it.
  EXPECT_THROW(serializer_.from_json("test_msgs/msg/Strings", {{"bounded_string_value", std::string(23, 'a')}}),
               InvalidMessageError);
}

TEST_F(JsonSerializerTest, ValidateChecksTheLengthOfAnArray) {
  // T[<=3]
  EXPECT_TRUE(serializer_.validate("test_msgs/msg/BoundedSequences", {{"int32_values", {1, 2, 3}}}).empty());
  auto errors = serializer_.validate("test_msgs/msg/BoundedSequences",
                                     {{"int32_values", {1, 2, 3, 4}}, {"basic_types_values", {{}, {}, {}, {}}}});
  EXPECT_EQ(describe(errors), (std::vector<std::string>{
                                  "basic_types_values: has 4 items, the limit is 3",
                                  "int32_values: has 4 items, the limit is 3",
                              }));

  // T[3]: exactly 3, as the schema's minItems and maxItems say.
  EXPECT_TRUE(serializer_.validate("test_msgs/msg/Arrays", {{"int32_values", {1, 2, 3}}}).empty());
  errors =
      serializer_.validate("test_msgs/msg/Arrays", {{"int32_values", {1, 2}}, {"string_values", {"a", "b", "c", "d"}}});
  EXPECT_EQ(describe(errors), (std::vector<std::string>{
                                  "int32_values: has 2 items, the array has exactly 3",
                                  "string_values: has 4 items, the array has exactly 3",
                              }));

  // Each item is checked, named by its index.
  errors = serializer_.validate("test_msgs/msg/Arrays", {{"uint8_values", {1, 256, 3}}});
  EXPECT_EQ(describe(errors), std::vector<std::string>{"uint8_values[1]: is 256, outside uint8 (0 to 255)"});
}

TEST_F(JsonSerializerTest, ValidateStopsAfterTheMostErrorsItReports) {
  std::vector<int> values(1000, 300);
  auto errors = serializer_.validate("test_msgs/msg/UnboundedSequences", {{"uint8_values", values}});
  EXPECT_EQ(errors.size(), JsonSerializer::kMaxFieldErrors);
}

TEST_F(JsonSerializerTest, FromJsonReplacesTheDefaultOfASequence) {
  // `int32[] int32_values_default [0, 2147483647, -2147483648]`: the items
  // written were appended to the default.
  auto ros_msg = serializer_.from_json("test_msgs/msg/UnboundedSequences",
                                       {{"int32_values_default", {7}}, {"bool_values_default", {true}}});
  ASSERT_NE(ros_msg.data, nullptr);
  auto * unbounded = reinterpret_cast<test_msgs::msg::UnboundedSequences *>(ros_msg.data);
  EXPECT_EQ(unbounded->int32_values_default, std::vector<int32_t>{7});
  EXPECT_EQ(unbounded->bool_values_default, std::vector<bool>{true});
  // A field left out keeps its default.
  EXPECT_EQ(unbounded->int64_values_default.size(), 3u);
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);

  // `int32[<=3] int32_values_default` has 3 items by default: 2 more went
  // past its bound.
  ros_msg = serializer_.from_json("test_msgs/msg/BoundedSequences", {{"int32_values_default", {7, 8}}});
  ASSERT_NE(ros_msg.data, nullptr);
  auto * bounded = reinterpret_cast<test_msgs::msg::BoundedSequences *>(ros_msg.data);
  EXPECT_EQ(std::vector<int32_t>(bounded->int32_values_default.begin(), bounded->int32_values_default.end()),
            (std::vector<int32_t>{7, 8}));
  dynmsg::cpp::ros_message_destroy_with_allocator(&ros_msg, &allocator);
}

TEST_F(JsonSerializerTest, FromJsonAndSerializeThrowInvalidMessageErrorWithEveryField) {
  const nlohmann::json bad = {{"uint8_value", 300}, {"nope", 1}};
  try {
    serializer_.from_json("test_msgs/msg/BasicTypes", bad);
    FAIL() << "from_json took data that does not fit";
  } catch (const InvalidMessageError & e) {
    EXPECT_EQ(e.type_name(), "test_msgs/msg/BasicTypes");
    EXPECT_EQ(describe(e.errors()), (std::vector<std::string>{
                                        "nope: is not a field of test_msgs/msg/BasicTypes",
                                        "uint8_value: is 300, outside uint8 (0 to 255)",
                                    }));
    EXPECT_STREQ(e.what(),
                 "Data does not fit test_msgs/msg/BasicTypes: nope is not a field of test_msgs/msg/BasicTypes; "
                 "uint8_value is 300, outside uint8 (0 to 255)");
  }
  // serialize() goes through from_json; the error is a SerializationError, as before.
  EXPECT_THROW(serializer_.serialize("test_msgs/msg/BasicTypes", bad), InvalidMessageError);
  EXPECT_THROW(serializer_.serialize("test_msgs/msg/BasicTypes", bad), SerializationError);
}

TEST_F(JsonSerializerTest, InvalidMessageErrorTextIsOneLineAndBounded) {
  // The fields are the client's JSON keys. A newline in one must not start a
  // second line in a log, and a long one must not make the text as long as the
  // request.
  const InvalidMessageError forged("std_msgs/msg/String",
                                   {{"x\n[WARN] [gateway]: forged\r\t\x01", "is not a field of std_msgs/msg/String"}});
  EXPECT_STREQ(forged.what(),
               "Data does not fit std_msgs/msg/String: x\\n[WARN] [gateway]: forged\\r\\t\\u0001 is not a field of "
               "std_msgs/msg/String");
  // errors() keeps the key as sent: it only ever leaves as JSON, which escapes it.
  EXPECT_EQ(forged.errors()[0].field, "x\n[WARN] [gateway]: forged\r\t\x01");

  const InvalidMessageError long_key("std_msgs/msg/String", {{std::string(10000, 'k'), "is not a field"}});
  const std::string text = long_key.what();
  EXPECT_EQ(text.size(), InvalidMessageError::kMaxMessageLength);
  EXPECT_EQ(text.substr(text.size() - 3), "...");

  // Cut on a character boundary, for every position of the limit inside a
  // two-byte and a four-byte character: the 400 is dumped as JSON, and a cut
  // character makes dump() throw.
  for (size_t pad = 0; pad < 4; ++pad) {
    for (const std::string & wide : {std::string("\xc3\xa9"), std::string("\xf0\x9f\x98\x80")}) {
      std::string key(pad, 'p');
      for (int i = 0; i < 300; ++i) {
        key += wide;
      }
      const InvalidMessageError error("std_msgs/msg/String", {{key, "is not a field"}});
      const std::string cut = error.what();
      EXPECT_LE(cut.size(), InvalidMessageError::kMaxMessageLength);
      EXPECT_NO_THROW(static_cast<void>(nlohmann::json(cut).dump())) << pad;
    }
  }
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
  EXPECT_FALSE(p["float64_value"].contains("exclusiveMaximum"));

  // float32: the range validate() accepts, which holds a read of FLT_MAX.
  const double limit = std::ldexp(1.0, 128) - std::ldexp(1.0, 103);
  EXPECT_EQ(p["float32_value"]["exclusiveMinimum"], -limit);
  EXPECT_EQ(p["float32_value"]["exclusiveMaximum"], limit);
  EXPECT_LT(static_cast<double>(std::numeric_limits<float>::max()), limit);

  // A key the type does not have is refused, at every level.
  EXPECT_EQ(basic["additionalProperties"], false);
  auto pose = serializer_.get_schema("geometry_msgs/msg/Pose");
  EXPECT_EQ(pose["additionalProperties"], false);
  EXPECT_EQ(pose["properties"]["position"]["additionalProperties"], false);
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
