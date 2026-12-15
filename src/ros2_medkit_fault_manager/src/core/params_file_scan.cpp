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

#include "ros2_medkit_fault_manager/core/params_file_scan.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <exception>
#include <utility>

namespace ros2_medkit_fault_manager::core {

namespace {

std::string joined(const std::string & prefix, const char * separator, const std::string & key) {
  std::string name = prefix;
  if (!prefix.empty()) {
    name += separator;
  }
  name += key;
  return name;
}

int line_of(const YAML::Node & key) {
  return static_cast<int>(key.Mark().line) + 1;
}

/// Names already produced in this file, as section and name.
using Seen = std::set<std::pair<std::string, std::string>>;

void collect_params(const YAML::Node & map, const std::string & prefix, const std::string & section, Seen & seen,
                    ParamsFileReading & reading) {
  for (const auto & entry : map) {
    if (!entry.first.IsScalar()) {
      continue;
    }
    const std::string & key = entry.first.Scalar();
    const std::string name = joined(prefix, ".", key);
    if (!entry.second.IsMap()) {
      if (seen.insert({section, name}).second) {
        reading.sections[section].push_back({name, line_of(entry.first)});
      }
      continue;
    }
    if (entry.second.size() == 0 || key.find('.') != std::string::npos) {
      reading.suspects[section].push_back({key, line_of(entry.first)});
    }
    collect_params(entry.second, name, section, seen, reading);
  }
}

/// rcl joins nested node keys with a `/` and drops the one a namespace key ends with.
std::string section_name(const std::string & prefix, const std::string & key) {
  return !prefix.empty() && prefix.back() == '/' ? prefix + key : joined(prefix, "/", key);
}

void collect_sections(const YAML::Node & map, const std::string & prefix, Seen & seen, ParamsFileReading & reading) {
  for (const auto & entry : map) {
    if (!entry.first.IsScalar() || !entry.second.IsMap() || entry.first.Scalar() == "ros__parameters") {
      continue;
    }
    const std::string name = section_name(prefix, entry.first.Scalar());
    const YAML::Node params = entry.second["ros__parameters"];
    if (params && params.IsMap()) {
      reading.sections[name];
      collect_params(params, "", name, seen, reading);
    }
    // A key can hold ros__parameters and child node keys at once.
    collect_sections(entry.second, name, seen, reading);
  }
}

}  // namespace

ParamsFileReading read_params_file(const std::string & path) {
  ParamsFileReading reading;
  Seen seen;  // rcl keeps one parameter for every repeat, across documents and spellings.
  try {
    for (const YAML::Node & document : YAML::LoadAllFromFile(path)) {
      if (document.IsMap()) {
        collect_sections(document, "", seen, reading);
      }
    }
  } catch (const std::exception & e) {
    reading = ParamsFileReading{};
    reading.readable = false;
    reading.error = e.what();
  }
  return reading;
}

std::vector<Difference> find_differences(const ParamsFileReading & reading, const RclSections & loader,
                                         const std::set<std::string> & applying) {
  std::vector<Difference> differences;
  static const std::vector<ReadParam> kNone;
  static const std::vector<std::string> kNoNames;
  for (const auto & section : applying) {
    const auto rcl_found = loader.find(section);
    const auto read_found = reading.sections.find(section);
    const std::vector<std::string> & theirs = rcl_found == loader.end() ? kNoNames : rcl_found->second;
    const std::vector<ReadParam> & ours = read_found == reading.sections.end() ? kNone : read_found->second;

    std::map<std::string, std::pair<int, int>> counts;  // name -> {loader, file}
    for (const auto & name : theirs) {
      ++counts[name].first;
    }
    for (const auto & param : ours) {
      counts[param.name].second = 1;
    }
    // The first file parameter the loader lost marks where it went wrong.
    int first_lost = 0;
    for (const auto & param : ours) {
      if (counts[param.name].first == 0 && (first_lost == 0 || param.line < first_lost)) {
        first_lost = param.line;
      }
    }
    SuspectKey cause;
    const auto suspects = reading.suspects.find(section);
    if (suspects != reading.suspects.end() && first_lost != 0) {
      for (const auto & suspect : suspects->second) {
        if (suspect.line < first_lost && suspect.line > cause.line) {
          cause = suspect;
        }
      }
    }
    for (const auto & [name, count] : counts) {
      // rcl merges every genuine repeat, so a name it produced twice was moved onto an existing name.
      if ((count.first > 0) != (count.second > 0) || count.first > 1) {
        differences.push_back({section, name, count.first, count.second, cause.key, cause.line});
      }
    }
  }
  return differences;
}

}  // namespace ros2_medkit_fault_manager::core
