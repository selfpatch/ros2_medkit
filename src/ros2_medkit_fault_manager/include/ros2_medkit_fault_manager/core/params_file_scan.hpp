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

#include <map>
#include <set>
#include <string>
#include <vector>

namespace ros2_medkit_fault_manager::core {

/// A parameter our reading of a file produces, and the line of its last key.
struct ReadParam {
  std::string name;
  int line{0};  ///< 1-based.
};

/// A mapping key the loader may mishandle: an empty mapping, or a key with a `.` and a mapping value.
struct SuspectKey {
  std::string key;  ///< As written.
  int line{0};
};

/// What a correct loader produces from a ROS parameters file, per node section. A section is named the
/// way rcl names it: nested node keys joined with `/`. Below `ros__parameters` nested keys are joined
/// with `.`, a key with a dot is a namespace, and an empty mapping produces nothing.
struct ParamsFileReading {
  bool readable{true};
  std::string error;  ///< Set when the file could not be read or parsed.
  std::map<std::string, std::vector<ReadParam>> sections;
  std::map<std::string, std::vector<SuspectKey>> suspects;
};

/// Read every document of the file with yaml-cpp.
ParamsFileReading read_params_file(const std::string & path);

/// Parameter names per section as the rcl loader produced them, in its order and with repeats.
using RclSections = std::map<std::string, std::vector<std::string>>;

/// A name only one of the loader and a correct reading of the file produces in a section, or that the loader
/// produced more than once.
struct Difference {
  std::string section;
  std::string name;
  int loader_count{0};
  int file_count{0};
  std::string key;  ///< The key as written that probably caused it; empty when none was found.
  int line{0};
};

/// Compare, for each section in @p applying, the names the loader produced with those of @p reading as sets.
/// rcl merges every genuine repeat (two documents, two spellings), so a name it produced twice was moved onto a
/// name its section already had.
std::vector<Difference> find_differences(const ParamsFileReading & reading, const RclSections & loader,
                                         const std::set<std::string> & applying);

}  // namespace ros2_medkit_fault_manager::core
