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

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

namespace ros2_medkit_gateway {

/// Deepest nesting of arrays and objects accepted in a JSON body a peer sends.
///
/// Parsing a body is safe at any depth - the parser and the destructor of the
/// JSON library this gateway builds against (nlohmann/json 3.11.3) keep their
/// own stacks on the heap - but copying, comparing and serializing a value
/// recurse once per level, and so does anything here that walks one. A peer
/// answering with a few hundred thousand nested arrays would overflow the
/// stack of the thread handling the request and take the gateway down. A body
/// a gateway serves nests a few levels - an entity detail five - and the
/// deepest carry ROS message values, which nest as deep as their message
/// types do; 64 is far above any of them and keeps every walk shallow. The text
/// is judged before it is parsed (judge_peer_json), so no deep value is ever
/// built either.
inline constexpr size_t kMaxPeerJsonDepth = 64;

/// Most values - array elements and object members, counted at every level -
/// accepted in a JSON body a peer sends.
///
/// The JSON library builds a 16-byte value for each, and an object or a
/// string costs more on the heap, so a parsed body costs many times its text:
/// a list of three million empty objects, 9 MB, parsed to some 0.6 GB, and the
/// size limit alone lets a body hold five million values. The largest answers
/// a gateway gives are its collections, at most MAX_ENTITIES_PER_COLLECTION
/// (1000) items a peer, and the largest item of a gateway serving the demo
/// nodes holds about 160 values (a data item with its message schema), the
/// largest body (225 parameters) about 3000. 1000 items of 1000 values each
/// is far above both. A body at the bound made of the costliest values there
/// are, a million empty objects, parses to some 250 MB, against some 600 MB
/// for the 9 MB list. Judged on the text before it is parsed
/// (judge_peer_json), like the depth.
inline constexpr size_t kMaxPeerJsonValues = 1000 * 1000;

/// What the text of a peer's JSON body was judged to be, before it is parsed.
enum class PeerJsonShape : uint8_t {
  kAcceptable,     ///< Within both bounds; it may still fail to parse.
  kTooDeep,        ///< Nests deeper than the depth bound.
  kTooManyValues,  ///< Holds more values than the value bound.
};

/// Judge `text`, a JSON body a peer sent, before anything is built from it.
///
/// Scans the text once, outside string literals: `[` and `{` against `]` and
/// `}` for the depth, and every array element and object member - the first
/// in a container and each one after a `,` - for the count. Text that is not
/// valid JSON is judged the same way and then fails to parse.
PeerJsonShape judge_peer_json(const std::string & text, size_t max_depth = kMaxPeerJsonDepth,
                              size_t max_values = kMaxPeerJsonValues);

/// What a body judge_peer_json refused does, for an error message that
/// follows the body's name: "nests deeper than 64 levels" or "holds more than
/// 1000000 values". Empty for kAcceptable.
std::string describe_peer_json_shape(PeerJsonShape shape);

/// Where a member of an object or an element of an array is in a JSON text:
/// from its first byte (the opening quote of a member's key) to one past the
/// last byte of its value.
struct PeerJsonSpan {
  size_t begin{0};
  size_t end{0};
};

/// The values a JSON text holds at given paths, read off the text by
/// outline_peer_json without building the rest of it.
struct PeerJsonOutline {
  /// A string at the end of a path.
  struct String {
    nlohmann::json::json_pointer at;  ///< Where it is in `values`
    std::string value;                ///< Unescaped
    size_t container{0};              ///< The object or array holding it, an index into `containers`
    size_t entry{0};                  ///< Its member or element there
    PeerJsonSpan literal;             ///< The string literal, quotes included
  };
  /// The text cut down to the paths: an object keeps its members on a path,
  /// an array keeps every element, null for one on no path.
  nlohmann::json values;
  /// The spans of every member or element of each object and array on a path.
  std::vector<std::vector<PeerJsonSpan>> containers;
  /// The strings at the end of a path, in the order of the text.
  std::vector<String> strings;
};

/// Read the strings of `text`, a JSON object a peer sent, at `paths`, and the
/// objects and arrays that lead to them, without building anything else: the
/// rest of the text is scanned the way judge_peer_json scans it.
///
/// A path is its keys joined by `/`; `[]` stands for every element of an
/// array, `*` for every member of an object (`items/[]/x-medkit/entity_id`).
/// Empty when `text` is not valid JSON or not an object, when an object on a
/// path holds a member on a path twice, or when the objects and arrays on a
/// path hold more than `max_values` members and elements.
std::optional<PeerJsonOutline> outline_peer_json(const std::string & text, const std::vector<std::string_view> & paths,
                                                 size_t max_values = kMaxPeerJsonValues);

/// Most bytes of a peer's own text quoted in a log line or an error message,
/// as quote_peer_text writes it: the length of the longest entity ID.
inline constexpr size_t kMaxQuotedPeerTextBytes = 256;

/// `text`, a string a peer sent (an ID, a type), as it may go into a log line
/// or an error message: printable ASCII as it is, a backslash and every other
/// byte as `\xHH`, so a newline cannot start a log line of its own. Cut to
/// kMaxQuotedPeerTextBytes, never inside an escape, with `...` after a cut.
std::string quote_peer_text(const std::string & text);

/// True when `content_type`, a Content-Type header a peer sent, names a JSON
/// body: its subtype is `json` or ends in `+json` (`application/json`,
/// `application/problem+json`), in any case (RFC 9110, RFC 6839).
bool is_json_media_type(const std::string & content_type);

}  // namespace ros2_medkit_gateway
