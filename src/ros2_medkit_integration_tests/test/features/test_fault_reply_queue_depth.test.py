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

"""fault_manager.reply_queue_depth at the real gateway process.

Six gateways start with the parameter unset, 1, 65536, 0, -1 and 65537. Each
logs the depth its fault service clients use. 0, -1 and 65537 are refused with
a WARN that names the default 10, which is then used.
"""

import re
import unittest

from launch import LaunchDescription
import launch_testing
import launch_testing.actions

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_test_port
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

# (requested value or None, depth in use)
CASES = [(None, 10), (1, 1), (65536, 65536), (0, 10), (-1, 10), (65537, 10)]
MAX_DEPTH = 65536
LOG_TIMEOUT_SEC = 30
# The whole line up to its newline: a process can write a line in more than one piece.
INITIALIZED_LINE = re.compile(r'Ros2FaultServiceTransport initialized \([^\n]*\)\n')


def _refused(value):
    return f'fault_manager.reply_queue_depth {value} must be in [1, 65536]. Using default 10.'


def generate_test_description():
    gateways = {}
    for index, (value, _depth) in enumerate(CASES):
        params = {} if value is None else {'fault_manager.reply_queue_depth': value}
        gateways[f'gw_{index}'] = create_gateway_node(
            port=get_test_port(index), name=f'gateway_reply_queue_{index}', extra_params=params)
    return (
        LaunchDescription([*gateways.values(), launch_testing.actions.ReadyToTest()]),
        gateways,
    )


def _text(proc_output, process):
    return ''.join(io.text.decode(errors='replace') for io in proc_output[process])


class TestFaultReplyQueueDepth(unittest.TestCase):
    """Each gateway uses the depth it was given, or 10 when the value is refused."""

    def _check(self, proc_output, process, index):
        value, depth = CASES[index]
        proc_output.assertWaitFor(INITIALIZED_LINE, process=process, timeout=LOG_TIMEOUT_SEC)
        text = _text(proc_output, process)
        self.assertIn(f'reply_queue_depth={depth})', text)
        if value is not None and not 1 <= value <= MAX_DEPTH:
            self.assertEqual(text.count(_refused(value)), 1, text[-2000:])
        else:
            self.assertNotIn('fault_manager.reply_queue_depth', text)

    def test_unset_is_ten(self, proc_output, gw_0):
        self._check(proc_output, gw_0, 0)

    def test_one_is_used(self, proc_output, gw_1):
        self._check(proc_output, gw_1, 1)

    def test_max_is_used(self, proc_output, gw_2):
        self._check(proc_output, gw_2, 2)

    def test_zero_is_refused(self, proc_output, gw_3):
        self._check(proc_output, gw_3, 3)

    def test_negative_is_refused(self, proc_output, gw_4):
        self._check(proc_output, gw_4, 4)

    def test_above_max_is_refused(self, proc_output, gw_5):
        self._check(proc_output, gw_5, 5)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES, f'{info.process_name}')
