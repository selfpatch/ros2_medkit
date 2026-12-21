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

# Fixtures for exemptions.yml (CI runs it with --disable-nosem).
import time


def no_reason():
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosemgrep: medkit-test-sleep
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosemgrep: medkit-test-sleep --
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosemgrep
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosem
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosem: medkit-test-sleep
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosemgrep -- x
    # ok: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosemgrep: medkit-test-sleep -- paces the fake
    # ok: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosem: medkit-test-sleep -- paces the fake
