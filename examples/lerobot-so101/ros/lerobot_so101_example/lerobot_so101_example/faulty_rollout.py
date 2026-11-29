# Copyright 2026 ahmedsleem109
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

"""`lerobot-medkit-rollout` with an injected fault, for the example's fault scenarios.

The episode runner starts this instead of `lerobot-medkit-rollout` while one of
its injections is on. Every argument is passed on unchanged.

- INFERENCE_DELAY_MS (`inference_delay_ms`): a sleep inside the policy's
  `predict_action_chunk`, put on before lerobot-medkit attaches, so the
  monitor times it as part of the inference.
- ROBOT_FAILURE_AFTER_STEPS (`robot_failure_after_steps`): the robot's
  `send_action` raises ConnectionError from that step on, like a driver that
  went away. LeRobot records it as the robot's failure and the run ends.
- INFERENCE_FAILURE_AFTER (`inference_failure_after`): the policy's
  `predict_action_chunk` raises RuntimeError from that inference on, like a
  model that runs out of GPU memory. The runner starts such a run on LeRobot's
  asynchronous engine (`--inference.type=rtc`, chunk mode for ACT), which
  records the failure with its traceback as the engine's terminal fault; the run
  then ends with status 1.
"""

import functools
import os
import time


def _add_delay(rollout_module, delay_ms):
    original = rollout_module.build_rollout_context

    def build_rollout_context(*args, **kwargs):
        ctx = original(*args, **kwargs)
        policy = ctx.policy.policy
        if policy is not None:
            inference = policy.predict_action_chunk

            @functools.wraps(inference)
            def slow(*a, **kw):
                result = inference(*a, **kw)
                time.sleep(delay_ms / 1000.0)
                return result

            policy.predict_action_chunk = slow
        return ctx

    rollout_module.build_rollout_context = build_rollout_context


def _fail_robot(rollout_module, after_steps):
    original = rollout_module.build_rollout_context

    def build_rollout_context(*args, **kwargs):
        ctx = original(*args, **kwargs)
        robot = ctx.hardware.robot_wrapper.inner
        send_action = robot.send_action
        sent = [0]

        @functools.wraps(send_action)
        def failing(*a, **kw):
            sent[0] += 1
            if sent[0] > after_steps:
                raise ConnectionError(f'injected: the driver went away after {after_steps} steps')
            return send_action(*a, **kw)

        robot.send_action = failing
        return ctx

    rollout_module.build_rollout_context = build_rollout_context


def _fail_inference(rollout_module, after):
    original = rollout_module.build_rollout_context

    def build_rollout_context(*args, **kwargs):
        ctx = original(*args, **kwargs)
        policy = ctx.policy.policy
        if policy is not None:
            inference = policy.predict_action_chunk
            count = [0]

            @functools.wraps(inference)
            def failing(*a, **kw):
                count[0] += 1
                if count[0] > after:
                    raise RuntimeError(f'injected: the model failed at inference {count[0]}')
                return inference(*a, **kw)

            policy.predict_action_chunk = failing
        return ctx

    rollout_module.build_rollout_context = build_rollout_context


def main():
    from lerobot.scripts import lerobot_rollout
    from lerobot_medkit import rollout

    # Before rollout.install(): lerobot-medkit then attaches to what these return.
    delay_ms = float(os.environ.get('INFERENCE_DELAY_MS', '0'))
    if delay_ms > 0:
        _add_delay(lerobot_rollout, delay_ms)
    after_steps = int(os.environ.get('ROBOT_FAILURE_AFTER_STEPS', '0'))
    if after_steps > 0:
        _fail_robot(lerobot_rollout, after_steps)
    fail_after = int(os.environ.get('INFERENCE_FAILURE_AFTER', '0'))
    if fail_after > 0:
        _fail_inference(lerobot_rollout, fail_after)
    rollout.main()


if __name__ == '__main__':
    main()
