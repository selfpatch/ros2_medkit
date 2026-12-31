#!/usr/bin/env python3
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

"""
The snapshot grouping cases of test_fault_snapshot_grouping, with rosbag capture on.

With rosbag on, every joined record still has a pool job, for its recording. That job must
record the bag only: the shared capture already wrote the record's snapshots, so a job that
sampled again would give the record a second capture with another captured_at.
"""

import importlib.util
import os
import shutil
import tempfile

import launch_testing

_SPEC = importlib.util.spec_from_file_location(
    'snapshot_grouping_cases',
    os.path.join(os.path.dirname(os.path.abspath(__file__)),
                 'test_fault_snapshot_grouping.test.py'))
_CASES = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_CASES)

ROSBAG_DIR = tempfile.mkdtemp(prefix='snapshot_grouping_rosbag_')

TestSnapshotGrouping = _CASES.TestSnapshotGrouping


def generate_test_description():
    return _CASES.make_test_description(rosbag_dir=ROSBAG_DIR)


@launch_testing.post_shutdown_test()
class TestSnapshotGroupingRosbagShutdown(_CASES.TestSnapshotGroupingShutdown):

    def test_exit_code(self, proc_info):
        super().test_exit_code(proc_info)
        shutil.rmtree(ROSBAG_DIR, ignore_errors=True)
