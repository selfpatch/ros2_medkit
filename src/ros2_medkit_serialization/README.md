# ros2_medkit_serialization

Runtime JSON ↔ ROS 2 message serialization library for the ros2_medkit gateway.

## Overview

This package provides dynamic message serialization using [dynmsg](https://github.com/osrf/dynamic_message_introspection), enabling JSON ↔ ROS 2 message conversion at runtime without compile-time type dependencies. It eliminates CLI fallbacks in the gateway by providing native C++ APIs for all message operations.

## Features

- **JSON Serialization**: Convert ROS 2 messages to/from JSON (via YAML bridge)
- **CDR Serialization**: Serialize JSON to CDR format for `GenericPublisher` and `GenericClient`
- **CDR Deserialization**: Deserialize CDR data from `GenericSubscription` to JSON
- **Type Caching**: Thread-safe caching of type introspection data with LRU eviction
- **Service/Action Types**: Helper functions for request/response/goal type derivation
- **Schema Generation**: Generate JSON schemas for ROS 2 message types

## Dependencies

- `dynmsg` - OSRF dynamic message introspection library
- `nlohmann_json` - JSON library
- `yaml_cpp_vendor` - YAML library (for dynmsg compatibility)
- `rclcpp` - ROS 2 client library (for SerializedMessage)

## Usage

```cpp
#include "ros2_medkit_serialization/json_serializer.hpp"
#include "ros2_medkit_serialization/type_cache.hpp"

// Get type info (cached)
auto& cache = ros2_medkit_serialization::TypeCache::instance();
auto type_info = cache.get("std_msgs", "String");

// Create serializer
ros2_medkit_serialization::JsonSerializer serializer;

// Serialize JSON to CDR for GenericPublisher
nlohmann::json msg_json = {{"data", "Hello World"}};
auto serialized = serializer.serialize("std_msgs/msg/String", msg_json);
// Use with: generic_publisher->publish(serialized);

// Deserialize CDR to JSON from GenericSubscription
nlohmann::json result = serializer.deserialize("std_msgs/msg/String", serialized_msg);

// Convert in-memory message to JSON
nlohmann::json json = serializer.to_json(type_info, message_ptr);

// Generate schema for a type
nlohmann::json schema = serializer.get_schema("geometry_msgs/msg/Twist");

// Check a write against its type without converting it
auto errors = serializer.validate("std_msgs/msg/String", {{"data", 5}});
// errors[0].field == "data", errors[0].message == "must be a string, not an integer"
```

## API Reference

### JsonSerializer

| Method | Description |
|--------|-------------|
| `serialize(type, json)` | Serialize JSON to CDR `SerializedMessage` |
| `deserialize(type, msg)` | Deserialize CDR to JSON |
| `to_json(type_info, ptr)` | Convert in-memory message to JSON |
| `from_json(type, json)` | Create message from JSON; throws `InvalidMessageError` when the JSON does not fit the type |
| `validate(type, json)` | Check JSON against the type without converting it; returns a `FieldError` (`field`, `message`) for each field that does not fit, at most 20 |
| `get_schema(type)` | Get JSON schema for type |
| `get_defaults(type)` | Get default values as JSON |
| `yaml_to_json(yaml)` | Convert YAML node to JSON (static) |

`serialize()`, `from_json()` and `from_json_to_message()` call `validate()`
first, so data that does not fit is refused before anything is converted.

### Exceptions

| Exception | Thrown when |
|-----------|-------------|
| `SerializationError` | Base class of the exceptions below |
| `TypeNotFoundError` | The message type cannot be loaded |
| `JsonConversionError` | The conversion itself fails |
| `InvalidMessageError` | The JSON does not fit the type; `type_name()` and `errors()` (the `FieldError`s of `validate()`), `what()` names every field |

### TypeCache

| Method | Description |
|--------|-------------|
| `instance()` | Get singleton instance |
| `get(pkg, name)` | Get cached type info |
| `get(type_string)` | Get cached type info from full type string |
| `clear()` | Clear all cached entries |

## Building

```bash
cd /path/to/ros2_medkit
colcon build --packages-select ros2_medkit_serialization
```

## Testing

```bash
colcon test --packages-select ros2_medkit_serialization
colcon test-result --verbose
```

## Design Documentation

See the [design documentation](https://selfpatch.github.io/ros2_medkit/design/ros2_medkit_serialization/index.html) for architecture details.

## License

Apache-2.0
