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
#include <string>

#include <nlohmann/json.hpp>

namespace ros2_medkit_gateway {

/// The first `limit` bytes of `text`, as UTF-8. For text the gateway did not write (the output of a script, the
/// message of a plugin): the JSON writer refuses text that is not UTF-8.
inline std::string utf8_prefix(const std::string & text, size_t limit) {
  size_t cut = text.size();
  if (cut > limit) {
    // Back off to the start of the character the cut would split: a byte
    // 10xxxxxx continues one, and a character has at most three of them.
    cut = limit;
    while (cut > 0 && limit - cut < 3 && (static_cast<unsigned char>(text[cut]) & 0xC0u) == 0x80u) {
      --cut;
    }
  }
  // Bytes that are not UTF-8 become U+FFFD.
  const nlohmann::json prefix = text.substr(0, cut);
  return nlohmann::json::parse(prefix.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace))
      .get<std::string>();
}

}  // namespace ros2_medkit_gateway
