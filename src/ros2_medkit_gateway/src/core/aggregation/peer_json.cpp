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

#include "ros2_medkit_gateway/core/aggregation/peer_json.hpp"

#include <algorithm>
#include <cctype>
#include <numeric>
#include <string_view>
#include <unordered_set>
#include <utility>

namespace ros2_medkit_gateway {

namespace {

constexpr std::string_view kAnyElement = "[]";
constexpr std::string_view kAnyMember = "*";

bool is_json_space(char c) {
  return c == ' ' || c == '\t' || c == '\n' || c == '\r';
}

/// The scan outline_peer_json makes over a text that is valid JSON. It
/// descends only into objects and arrays on a path, so it recurses no deeper
/// than the longest path; every other value is skipped without recursion.
class Outliner {
 public:
  Outliner(std::string_view text, const std::vector<std::string_view> & paths, size_t max_values)
    : text_(text), max_values_(max_values) {
    for (const auto path : paths) {
      std::vector<std::string_view> keys;
      size_t start = 0;
      for (size_t slash = path.find('/'); slash != std::string_view::npos; slash = path.find('/', start)) {
        keys.push_back(path.substr(start, slash - start));
        start = slash + 1;
      }
      keys.push_back(path.substr(start));
      paths_.push_back(std::move(keys));
    }
  }

  std::optional<PeerJsonOutline> run() {
    space();
    if (at_ >= text_.size() || text_[at_] != '{') {
      return std::nullopt;
    }
    std::vector<size_t> all(paths_.size());
    std::iota(all.begin(), all.end(), size_t{0});
    outline_.values = nlohmann::json::object();
    if (!object(outline_.values, nlohmann::json::json_pointer{}, all, 0)) {
      return std::nullopt;
    }
    return std::move(outline_);
  }

 private:
  /// The paths that go on through a member or an element, and whether one
  /// ends at it.
  struct Match {
    std::vector<size_t> deeper;
    bool ends{false};

    bool any() const {
      return ends || !deeper.empty();
    }
  };

  enum class Read : uint8_t {
    kKept,
    kSkipped,
    kGiveUp,
  };

  /// What of `active`, the paths whose first `depth` keys led to the object
  /// or array being read, the member `key` is on; an element when `key` is
  /// nullptr.
  Match match(const std::vector<size_t> & active, size_t depth, const std::string * key) const {
    Match m;
    for (const size_t path : active) {
      const std::string_view step = paths_[path][depth];
      const bool on = key == nullptr ? step == kAnyElement
                                     : step != kAnyElement && (step == kAnyMember || step == std::string_view(*key));
      if (!on) {
        continue;
      }
      if (paths_[path].size() == depth + 1) {
        m.ends = true;
      } else {
        m.deeper.push_back(path);
      }
    }
    return m;
  }

  /// True when one of `paths` goes on, after `depth` keys, into the elements
  /// of an array (`elements`) or into the members of an object.
  bool goes_into(const std::vector<size_t> & paths, size_t depth, bool elements) const {
    return std::any_of(paths.begin(), paths.end(), [this, depth, elements](size_t path) {
      return (paths_[path][depth] == kAnyElement) == elements;
    });
  }

  bool count() {
    return ++values_ <= max_values_;
  }

  void space() {
    while (at_ < text_.size() && is_json_space(text_[at_])) {
      ++at_;
    }
  }

  void skip_string() {
    ++at_;
    while (at_ < text_.size() && text_[at_] != '"') {
      at_ += text_[at_] == '\\' ? size_t{2} : size_t{1};
    }
    ++at_;
  }

  /// The string literal at at_, unescaped; at_ moves past it.
  std::string string() {
    const size_t begin = at_;
    skip_string();
    const std::string_view literal = text_.substr(begin, at_ - begin);
    if (literal.find('\\') == std::string_view::npos) {
      return std::string(literal.substr(1, literal.size() - 2));
    }
    return nlohmann::json::parse(literal.begin(), literal.end()).get<std::string>();
  }

  /// Move at_ past the value there.
  void skip() {
    const char first = text_[at_];
    if (first == '"') {
      skip_string();
      return;
    }
    if (first != '{' && first != '[') {
      while (at_ < text_.size() && !is_json_space(text_[at_]) && text_[at_] != ',' && text_[at_] != ']' &&
             text_[at_] != '}') {
        ++at_;
      }
      return;
    }
    size_t depth = 0;
    do {
      const char c = text_[at_];
      if (c == '"') {
        skip_string();
        continue;
      }
      if (c == '{' || c == '[') {
        ++depth;
      } else if (c == '}' || c == ']') {
        --depth;
      }
      ++at_;
    } while (depth > 0 && at_ < text_.size());
  }

  /// The value at at_, member or element `entry` of `container`, which `m`
  /// says the paths through it of: a string where a path ends, an object or
  /// array a path goes on into. Anything else is skipped.
  Read value(nlohmann::json & kept, const nlohmann::json::json_pointer & at, const Match & m, size_t depth,
             size_t container, size_t entry) {
    const char c = text_[at_];
    if (c == '"' && m.ends) {
      const size_t begin = at_;
      std::string unescaped = string();
      kept = unescaped;
      outline_.strings.push_back(PeerJsonOutline::String{at, std::move(unescaped), container, entry, {begin, at_}});
      return Read::kKept;
    }
    if (c == '{' && goes_into(m.deeper, depth, false)) {
      kept = nlohmann::json::object();
      return object(kept, at, m.deeper, depth) ? Read::kKept : Read::kGiveUp;
    }
    if (c == '[' && goes_into(m.deeper, depth, true)) {
      kept = nlohmann::json::array();
      return array(kept, at, m.deeper, depth) ? Read::kKept : Read::kGiveUp;
    }
    skip();
    return Read::kSkipped;
  }

  /// The object at at_, reached by `depth` keys of `active`, kept in `out`.
  /// False to give up.
  bool object(nlohmann::json & out, const nlohmann::json::json_pointer & at, const std::vector<size_t> & active,
              size_t depth) {
    const size_t container = outline_.containers.size();
    outline_.containers.emplace_back();
    std::unordered_set<std::string> on_path;
    ++at_;
    space();
    if (text_[at_] == '}') {
      ++at_;
      return true;
    }
    for (size_t entry = 0;; ++entry) {
      space();
      const size_t begin = at_;
      std::string key = string();
      space();
      ++at_;  // ':'
      space();
      if (!count()) {
        return false;
      }
      const Match m = match(active, depth, &key);
      if (m.any()) {
        // Duplicate keys: a reader keeps one of them, and which one is not
        // the same for every reader.
        if (!on_path.insert(key).second) {
          return false;
        }
        nlohmann::json kept;
        const Read read = value(kept, at / key, m, depth + 1, container, entry);
        if (read == Read::kGiveUp) {
          return false;
        }
        if (read == Read::kKept) {
          out[key] = std::move(kept);
        }
      } else {
        skip();
      }
      outline_.containers[container].push_back(PeerJsonSpan{begin, at_});
      space();
      if (text_[at_++] == '}') {
        return true;
      }
    }
  }

  /// The array at at_, reached by `depth` keys of `active`, kept in `out`.
  /// False to give up.
  bool array(nlohmann::json & out, const nlohmann::json::json_pointer & at, const std::vector<size_t> & active,
             size_t depth) {
    const size_t container = outline_.containers.size();
    outline_.containers.emplace_back();
    const Match m = match(active, depth, nullptr);
    ++at_;
    space();
    if (text_[at_] == ']') {
      ++at_;
      return true;
    }
    for (size_t entry = 0;; ++entry) {
      space();
      const size_t begin = at_;
      if (!count()) {
        return false;
      }
      nlohmann::json kept;
      if (m.any()) {
        if (value(kept, at / entry, m, depth + 1, container, entry) == Read::kGiveUp) {
          return false;
        }
      } else {
        skip();
      }
      out.push_back(std::move(kept));
      outline_.containers[container].push_back(PeerJsonSpan{begin, at_});
      space();
      if (text_[at_++] == ']') {
        return true;
      }
    }
  }

  std::string_view text_;
  size_t max_values_;
  std::vector<std::vector<std::string_view>> paths_;
  size_t at_{0};
  size_t values_{0};
  PeerJsonOutline outline_;
};

}  // namespace

PeerJsonShape judge_peer_json(const std::string & text, size_t max_depth, size_t max_values) {
  size_t depth = 0;
  size_t values = 0;
  bool in_string = false;
  bool escaped = false;
  // Set by `[` or `{`: the next character that is not white space either
  // closes the container or starts its first value.
  bool opened = false;
  for (const char c : text) {
    if (in_string) {
      if (escaped) {
        escaped = false;
      } else if (c == '\\') {
        escaped = true;
      } else if (c == '"') {
        in_string = false;
      }
      continue;
    }
    if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
      continue;
    }
    if (opened) {
      opened = false;
      if (c != ']' && c != '}' && ++values > max_values) {
        return PeerJsonShape::kTooManyValues;
      }
    }
    switch (c) {
      case '"':
        in_string = true;
        break;
      case '[':
      case '{':
        if (++depth > max_depth) {
          return PeerJsonShape::kTooDeep;
        }
        opened = true;
        break;
      case ']':
      case '}':
        if (depth > 0) {
          --depth;
        }
        break;
      case ',':
        if (++values > max_values) {
          return PeerJsonShape::kTooManyValues;
        }
        break;
      default:
        break;
    }
  }
  return PeerJsonShape::kAcceptable;
}

std::optional<PeerJsonOutline> outline_peer_json(const std::string & text, const std::vector<std::string_view> & paths,
                                                 size_t max_values) {
  // The scan reads a valid text only: accept() checks it without building a
  // value, and keeps its own stack on the heap, as parse() does.
  if (!nlohmann::json::accept(text)) {
    return std::nullopt;
  }
  return Outliner(text, paths, max_values).run();
}

std::string describe_peer_json_shape(PeerJsonShape shape) {
  switch (shape) {
    case PeerJsonShape::kTooDeep:
      return "nests deeper than " + std::to_string(kMaxPeerJsonDepth) + " levels";
    case PeerJsonShape::kTooManyValues:
      return "holds more than " + std::to_string(kMaxPeerJsonValues) + " values";
    case PeerJsonShape::kAcceptable:
      break;
  }
  return {};
}

std::string quote_peer_text(const std::string & text) {
  static constexpr char kHex[] = "0123456789abcdef";
  std::string quoted;
  quoted.reserve(std::min(text.size(), kMaxQuotedPeerTextBytes) + 3);
  for (const char c : text) {
    const auto byte = static_cast<unsigned char>(c);
    const bool printable = byte >= 0x20 && byte < 0x7f && c != '\\';
    if (quoted.size() + (printable ? 1 : 4) > kMaxQuotedPeerTextBytes) {
      quoted += "...";
      break;
    }
    if (printable) {
      quoted += c;
    } else {
      quoted += "\\x";
      quoted += kHex[byte >> 4];
      quoted += kHex[byte & 0x0f];
    }
  }
  return quoted;
}

bool is_json_media_type(const std::string & content_type) {
  // The media type is the text before any parameter (`; charset=...`).
  std::string type = content_type.substr(0, content_type.find(';'));
  while (!type.empty() && (type.back() == ' ' || type.back() == '\t')) {
    type.pop_back();
  }
  std::transform(type.begin(), type.end(), type.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  const size_t slash = type.find('/');
  if (slash == std::string::npos) {
    return false;
  }
  const std::string_view subtype = std::string_view(type).substr(slash + 1);
  static constexpr std::string_view kSuffix = "+json";
  return subtype == "json" ||
         (subtype.size() > kSuffix.size() && subtype.substr(subtype.size() - kSuffix.size()) == kSuffix);
}

}  // namespace ros2_medkit_gateway
