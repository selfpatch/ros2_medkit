#!/usr/bin/env bash
# Copyright 2026 bburda
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# shellcheck shell=bash

# Stand-in for `ros2` in a test of entry.sh's stop handling. `ros2 pkg prefix` answers with
# /tmp/fake/prefix, where fault_manager_node and gateway_node are executables that run as real
# child processes. The fault manager is in a recording from the first moment. FAKE_FM_MODE:
#   never     never logs "Bag file completed"
#   complete  logs it 2 s after the start
#   die       logs it once the stop has ended the gateway, then exits 3 on the stop
#   failstore the stand-in gateway logs that storing the recording failed when it gets the stop
#   latefail  no recording until the stop; the stand-in gateway then logs one that fails to store
#   swap      FAULT_A is open; at the stop it completes and FAULT_B starts and stays open
#   termfail  no recording until the fault manager gets the stop; it then starts one and fails to store it
#   termopen  the same, and the recording never ends
#   discard   logs that the bag was discarded 2 s after the start
#   failopen  a first attempt fails to open its bag (two failure lines), a second one never completes
# Every other ros2 call sleeps. With FAKE_SLOW_TEE=1 the `tee` of /tmp/fake/bin is first on the PATH:
# it writes each line to its file FAKE_TEE_DELAY_S seconds after it passed it on. With
# FAKE_TEE_HANG=1 it does not end at the end of its input.
[ "${FAKE_SLOW_TEE:-}" != 1 ] || export PATH=/tmp/fake/bin:$PATH
ros2() {
  case "$*" in
    "pkg prefix"*) echo /tmp/fake/prefix ;;
    *) sleep infinity ;;
  esac
}
