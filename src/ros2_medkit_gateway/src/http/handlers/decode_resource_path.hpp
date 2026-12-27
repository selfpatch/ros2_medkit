// Copyright 2026 foreverbeing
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

#include <charconv>
#include <cstddef>
#include <string>

namespace ros2_medkit_gateway::handlers {

/// Match cpp-httplib's request path decoding for resource URIs in request bodies.
/// Decode both percent escapes and cpp-httplib's legacy four-digit Unicode
/// escapes. Leave literal '+' and incomplete escapes intact.
inline std::string decode_resource_path(const std::string & path) {
  std::string decoded;
  decoded.reserve(path.size());
  for (std::size_t offset = 0; offset < path.size();) {
    if (path[offset] != '%' || offset + 1 == path.size()) {
      decoded += path[offset++];
      continue;
    }

    const bool unicode_escape = path[offset + 1] == 'u';
    const std::size_t start = offset + (unicode_escape ? 2 : 1);
    const std::size_t count = unicode_escape ? 4 : 2;
    if (count > path.size() - start) {
      decoded += path[offset++];
      continue;
    }
    const auto * end = path.data() + start + count;
    unsigned int value = 0;
    if (std::from_chars(path.data() + start, end, value, 16).ptr != end) {
      decoded += path[offset++];
      continue;
    }

    offset = start + count;
    if (!unicode_escape || value < 0x80) {
      decoded += static_cast<char>(value);
    } else if (value < 0x800) {
      decoded += static_cast<char>(0xc0 | (value >> 6));
      decoded += static_cast<char>(0x80 | (value & 0x3f));
    } else if (value < 0xd800 || value > 0xdfff) {
      decoded += static_cast<char>(0xe0 | (value >> 12));
      decoded += static_cast<char>(0x80 | ((value >> 6) & 0x3f));
      decoded += static_cast<char>(0x80 | (value & 0x3f));
    }
  }
  return decoded;
}

}  // namespace ros2_medkit_gateway::handlers
