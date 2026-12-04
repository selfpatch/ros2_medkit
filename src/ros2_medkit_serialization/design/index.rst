ros2_medkit_serialization
=========================

This section contains design documentation for the ros2_medkit_serialization package.

Overview
--------

The ``ros2_medkit_serialization`` package provides runtime JSON ↔ ROS 2 message conversion
using the `dynmsg <https://github.com/osrf/dynamic_message_introspection>`_ library.
It enables the gateway to work with any ROS 2 message type without compile-time dependencies.

Architecture
------------

The following diagram shows the relationships between the main components.

.. plantuml::
   :caption: ROS 2 Medkit Serialization Class Architecture

   @startuml ros2_medkit_serialization_architecture

   skinparam linetype ortho
   skinparam classAttributeIconSize 0

   title ROS 2 Medkit Serialization - Class Architecture

   package "External Libraries" {
       class "dynmsg" {
           +get_type_info()
           +ros_message_with_typeinfo_init()
           +yaml_and_typeinfo_to_rosmsg()
           +message_to_yaml()
           +ros_message_destroy_with_allocator()
       }

       class "rmw" {
           +rmw_serialize()
           +rmw_deserialize()
       }

       class "nlohmann::json" as JSON

       class "YAML::Node" as YAML

       class "rclcpp::SerializedMessage" as SerializedMessage
   }

   package "ros2_medkit_serialization" {

       class JsonSerializer {
           + to_json(type_info, data): json
           + to_json(type_string, data): json
           + from_json(type_info, json): RosMessage_Cpp
           + from_json(type_string, json): RosMessage_Cpp
           + from_json_to_message(type_info, json, data): void
           + validate(type_info, json): vector<FieldError>
           + validate(type_string, json): vector<FieldError>
           + serialize(type_string, json): SerializedMessage
           + deserialize(type_string, msg): json
           + get_schema(type_string): json
           + get_defaults(type_string): json
           + {static} yaml_to_json(yaml): json
           + {static} json_to_yaml(json): YAML::Node
       }

       class TypeCache <<singleton>> {
           + {static} instance(): TypeCache&
           + get(pkg, name): TypeInfo_Cpp*
           + get(type_string): TypeInfo_Cpp*
           + clear(): void
           - cache_: map<string, TypeInfo_Cpp*>
           - mutex_: shared_mutex
       }

       class ServiceActionTypes <<utility>> {
           + {static} get_request_type(srv_type): string
           + {static} get_response_type(srv_type): string
           + {static} get_goal_type(action_type): string
           + {static} get_result_type(action_type): string
           + {static} get_feedback_type(action_type): string
           + {static} is_service_type(type): bool
           + {static} is_action_type(type): bool
       }

       class SerializationError <<exception>> {
           + what(): string
       }

       class TypeNotFoundError <<exception>> {
           + what(): string
       }

       class JsonConversionError <<exception>> {
           + what(): string
       }

       class InvalidMessageError <<exception>> {
           + type_name(): string
           + errors(): vector<FieldError>
           + what(): string
       }

       class FieldError {
           + field: string
           + message: string
       }
   }

   ' Relationships

   ' JsonSerializer uses TypeCache
   JsonSerializer --> TypeCache : uses

   ' JsonSerializer uses dynmsg
   JsonSerializer --> "dynmsg" : uses
   JsonSerializer --> "rmw" : CDR

   ' JsonSerializer converts between formats
   JsonSerializer ..> JSON : produces/consumes
   JsonSerializer ..> YAML : internal conversion
   JsonSerializer ..> SerializedMessage : produces/consumes

   ' TypeCache caches dynmsg type info
   TypeCache --> "dynmsg" : caches TypeInfo_Cpp

   ' Exception hierarchy
   TypeNotFoundError -up-|> SerializationError : extends
   JsonConversionError -up-|> SerializationError : extends
   InvalidMessageError -up-|> SerializationError : extends
   InvalidMessageError *-- FieldError : one per field

   ' JsonSerializer throws exceptions
   JsonSerializer ..> SerializationError : throws
   JsonSerializer ..> TypeNotFoundError : throws
   JsonSerializer ..> JsonConversionError : throws
   JsonSerializer ..> InvalidMessageError : throws

   @enduml

Main Components
---------------

1. **JsonSerializer** - The main API for JSON ↔ ROS 2 message conversion
   - Stateless and thread-safe design
   - Provides ``serialize()`` / ``deserialize()`` for CDR format (used with GenericPublisher/GenericSubscription)
   - Provides ``to_json()`` / ``from_json()`` for in-memory message conversion
   - Uses dynmsg YAML bridge internally (JSON ↔ YAML ↔ ROS 2 message)
   - Reads each value as the type of its field, taken from the type introspection (``TypeInfo_Cpp``), not from how the value looks in the YAML text
   - Generates JSON schemas and default values for any message type
   - Static utilities for YAML ↔ JSON conversion

2. **TypeCache** - Thread-safe singleton cache for type introspection data
   - Caches ``TypeInfo_Cpp*`` pointers from dynmsg
   - Uses ``std::shared_mutex`` for concurrent read access
   - Automatic cache miss loading via dynmsg ``ros_type_info_get()``
   - Key format: ``"package/msg/Type"`` or ``"package/srv/Type"``

3. **ServiceActionTypes** - Utility functions for service/action type manipulation
   - Derives request/response types from service type (e.g., ``std_srvs/srv/SetBool`` → ``std_srvs/srv/SetBool_Request``)
   - Derives goal/result/feedback types from action type
   - Type validation helpers (``is_service_type()``, ``is_action_type()``)

4. **Exception Classes** - Typed exceptions for error handling
   - ``SerializationError`` - Base class for all serialization errors
   - ``TypeNotFoundError`` - Message type not found in ROS 2 type system
   - ``JsonConversionError`` - JSON/YAML conversion failed
   - ``InvalidMessageError`` - The JSON of a write does not fit the type; ``errors()`` holds a
     ``FieldError`` (path of the field, what does not fit) per field, and ``what()`` names them all,
     with control characters escaped and cut at 512 bytes

Data Flow
---------

Publishing (JSON → CDR)
~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: text

   JSON → validate() → json_to_yaml() → YAML::Node → dynmsg yaml_and_typeinfo_to_rosmsg() → rmw_serialize() → SerializedMessage → GenericPublisher
           └─ does not fit: InvalidMessageError, nothing converted

Subscribing (CDR → JSON)
~~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: text

   GenericSubscription → SerializedMessage → rmw_deserialize() → dynmsg message_to_yaml() → YAML::Node
     → each value read as its field's type (TypeInfo_Cpp) → JSON

Service Calls (JSON → CDR → JSON)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: text

   Request:  JSON → validate() → defaults merged → serialize() → SerializedMessage → GenericClient
   Response: GenericClient → SerializedMessage → deserialize() → JSON

Design Decisions
----------------

YAML Bridge
~~~~~~~~~~~

The package uses dynmsg's YAML interface rather than direct binary manipulation because:

1. **Stability**: dynmsg's YAML API is well-tested and handles complex nested types
2. **Debugging**: YAML is human-readable for troubleshooting
3. **Performance**: Conversion overhead is negligible compared to network I/O

The JSON ↔ YAML conversion layer adds minimal overhead since both formats
have similar data models (objects, arrays, scalars).

The YAML text does not keep the type of a value. dynmsg writes the string
``"123"`` and the number ``123`` alike, and an empty sequence comes back as a
node that ``yaml_to_json()`` turns into ``null``, so the JSON type of a value
cannot be guessed from the text. A read
takes it from the field instead: ``to_json()`` and ``deserialize()`` walk the
YAML together with the ``TypeInfo_Cpp`` of the message and use each member's
``type_id_`` (a ``string`` member gives a JSON string, a ``uint64`` an exact
unsigned integer, a ``float64`` a number, and an array always a JSON array).
NaN and infinity have no JSON number and stay the strings ``".nan"``,
``".inf"`` and ``"-.inf"``. ``yaml_to_json()`` guesses from the text and is used
only for a value that does not parse as its field's type.

Singleton TypeCache
~~~~~~~~~~~~~~~~~~~

The TypeCache uses the singleton pattern because:

1. **Memory Efficiency**: Type introspection data is shared across all serializers
2. **Thread Safety**: Single mutex protects all cache operations
3. **Lifetime Management**: Cache lives for the process duration, matching dynmsg's design

Thread Safety
~~~~~~~~~~~~~

- ``JsonSerializer`` is stateless and can be used from multiple threads
- ``TypeCache`` uses ``std::shared_mutex`` for concurrent reads
- All public methods are safe to call from any thread

Usage in Gateway
----------------

The serialization package is used by:

1. **DataAccessManager** - Publishing to topics via ``GenericPublisher``
2. **OperationManager** - Calling services/actions via ``GenericClient``
3. **Ros2TopicDataProvider** - Deserializing messages from per-topic subscription pool entries

Example: Publishing to a Topic
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: cpp

   JsonSerializer serializer;

   // Create publisher
   auto publisher = node->create_generic_publisher(
       "/cmd_vel", "geometry_msgs/msg/Twist", qos);

   // Serialize JSON to CDR
   nlohmann::json twist_json = {
       {"linear", {{"x", 1.0}, {"y", 0.0}, {"z", 0.0}}},
       {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", 0.5}}}
   };
   auto serialized = serializer.serialize("geometry_msgs/msg/Twist", twist_json);

   // Publish
   publisher->publish(serialized);

Example: Deserializing from Subscription
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. code-block:: cpp

   JsonSerializer serializer;

   auto callback = [&](std::shared_ptr<rclcpp::SerializedMessage> msg) {
       nlohmann::json json = serializer.deserialize(
           "sensor_msgs/msg/LaserScan", *msg);
       // Process json...
   };

   auto subscription = node->create_generic_subscription(
       "/scan", "sensor_msgs/msg/LaserScan", qos, callback);
