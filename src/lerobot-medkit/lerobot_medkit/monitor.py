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

"""Watches a LeRobot policy from inside LeRobot.

`attach()` describes the setup (entities.py) so that ros2_medkit shows this
LeRobot, its policy and the monitor as entities, next to the ROS 2 part of
the robot, and wraps three methods every LeRobot policy (`PreTrainedPolicy`)
has and LeRobot's loops call:

- `reset()`: a new episode.
- `select_action(batch)`: one control step. Timed (slow_inference, measure
  'step'); its camera frames are checked (frozen_camera).
- `predict_action_chunk(batch)`: one model inference. Timed (measure 'chunk').

In lerobot 0.7, 23 policies run their model from `select_action` through
`predict_action_chunk`; SmolVLA, gaussian_actor, lingbot_va and longwam do
not, so for them only the `select_action` checks work (one warning says so).
Loops that call `predict_action_chunk` without `select_action` (lerobot's
chunk and RTC engines) do so from their own thread: their frames and
inference time are checked there, and the monitor's state is behind a lock.

Each fault is reported on the entity it is about:

- `<PREFIX>_INFERENCE_SLOW`: the policy app, `<component>-policy`.
- `<PREFIX>_CAMERA_<NAME>_FROZEN`: the camera's entity. `frozen_camera.sources`,
  else `robot.camera_sources` (for the example's robot, the ROS 2 node that
  publishes the images), else the component. Frames the robot marks as a
  repeat of its last observation (`robot.observation_repeated`) are not
  counted: a stalled driver is not a frozen camera.
- `<PREFIX>_ROLLOUT_FAILED`: the component (rollout.py).

The wrappers call the original method first and never change what it
returns. Each check runs on its own: an error inside one is logged once and
reaches neither the other checks nor the policy's caller.
"""

import functools
import logging
import re
import sys
import threading
import time

from lerobot_medkit import entities
from lerobot_medkit.checks import FrozenFrames, SlowInference

IMAGE_PREFIX = 'observation.images.'
logger = logging.getLogger('lerobot_medkit')


def _camera_code(name):
    return re.sub(r'[^A-Z0-9]+', '_', name.upper()).strip('_')


def _frames_equal(a, b):
    if a.shape != b.shape:
        return False
    try:
        import torch

        if isinstance(a, torch.Tensor):
            return bool(torch.equal(a, b))
    except ImportError:
        pass
    import numpy as np

    return bool(np.array_equal(a, b))


class PolicyMonitor:
    """Monitors `policy` (driving `robot`, if given) with `config`, through `transport`."""

    def __init__(self, policy, config, transport, robot=None, clock=time.monotonic):
        from lerobot_medkit import __version__

        self._policy = policy
        self._config = config
        self._transport = transport
        self._robot = robot
        self._clock = clock
        self.setup = entities.describe(policy, config, robot, version=__version__)
        self._prefix = entities.code_prefix(config, self.component_id)
        self._slow = SlowInference(
            config.slow_inference.max_ms,
            config.slow_inference.window,
            config.slow_inference.clear_ratio,
        )
        self._cameras = {}  # image key -> FrozenFrames, or None when its code collides
        self._camera_codes = {}  # fault code -> image key
        self._originals = {}
        self._lock = threading.RLock()
        self._local = threading.local()  # in_step, chunk_in_step: per thread
        self._failures = {}  # where -> count
        # select_action calls, until one reaches predict_action_chunk
        self._steps_without_chunk = 0
        self._chunk_in_step_seen = False
        self._warned_no_chunk = False
        self._logs = []  # (level, message, exc_info), logged once the lock is released
        self._attached = False
        self.episode = 0
        self.step = 0

    @property
    def attached(self):
        return self._attached

    @property
    def component_id(self):
        return self.setup['component']['id']

    def code(self, suffix):
        """Return the fault code `<prefix>_<suffix>`, the prefix unique to this component."""
        return f'{self._prefix}_{suffix}'

    @property
    def policy_id(self):
        return f'{self.component_id}-policy'

    @property
    def transport(self):
        return self._transport

    def camera_source(self, name):
        """Return the entity a frozen `name` camera is reported on."""
        configured = self._config.frozen_camera.sources.get(name)
        if configured:
            return configured
        sources = getattr(self._robot, 'camera_sources', None) or {}
        return sources.get(name) or self.component_id

    def attach(self):
        if self._attached:
            raise RuntimeError('already attached')
        self._transport.describe(self.setup)
        # A run that starts passes what the previous run of this component left raised.
        self._transport.clear_fault(self.code('ROLLOUT_FAILED'), self.component_id)
        self._warn_on_window()
        for name, wrapper in (
            ('reset', self._wrap_reset),
            ('select_action', self._wrap_select_action),
            ('predict_action_chunk', self._wrap_predict_action_chunk),
        ):
            original = getattr(self._policy, name, None)
            if original is None:
                continue
            # An instance attribute (torch.compile puts one on predict_action_chunk)
            # is put back on detach; a method from the class is uncovered again.
            own = vars(self._policy).get(name)
            self._originals[name] = own
            setattr(self._policy, name, wrapper(original))
        self._attached = True
        return self

    def detach(self):
        self._attached = False
        for name, own in self._originals.items():
            if own is None:
                delattr(self._policy, name)
            else:
                setattr(self._policy, name, own)
        self._originals.clear()

    def report_rollout_failed(self, description):
        """Raise `<PREFIX>_ROLLOUT_FAILED` on the component: LeRobot's loop ended on a fault."""
        self._transport.report_fault(
            self.code('ROLLOUT_FAILED'), 'error', description, self.component_id
        )

    def close(self, flush_timeout_sec=1.0):
        self.detach()
        if self._failures:
            logger.warning('lerobot_medkit: monitor failures: %s', self._failures)
        if not self._transport.flush(flush_timeout_sec):
            logger.warning('lerobot_medkit: closing before every fault report was delivered')
        self._transport.close()

    def _warn_on_window(self):
        slow = self._config.slow_inference
        steps = getattr(getattr(self._policy, 'config', None), 'n_action_steps', None)
        if (
            slow.max_ms > 0
            and slow.measure == 'step'
            and isinstance(steps, int)
            and slow.window < steps
        ):
            logger.warning(
                'lerobot_medkit: slow_inference.window %d is shorter than n_action_steps %d: '
                'a slow model makes the fault come and go with each inference. Use '
                'measure: chunk, or a window of at least %d',
                slow.window,
                steps,
                steps,
            )

    # Wrappers

    def _wrap_reset(self, original):
        @functools.wraps(original)
        def reset(*args, **kwargs):
            result = original(*args, **kwargs)
            with self._lock:
                self._guard('reset', self._on_reset)
            self._flush_logs()
            return result

        return reset

    def _wrap_select_action(self, original):
        @functools.wraps(original)
        def select_action(batch, *args, **kwargs):
            self._local.in_step = True
            self._local.chunk_in_step = False
            start = self._clock()
            try:
                result = original(batch, *args, **kwargs)
            finally:
                self._local.in_step = False
            elapsed_ms = (self._clock() - start) * 1000.0
            with self._lock:
                self._guard('frozen_camera', self._check_frames, batch)
                if self._config.slow_inference.measure == 'step':
                    self._guard('slow_inference', self._check_slow, elapsed_ms)
                self._note_chunk_in_step(self._local.chunk_in_step)
                self.step += 1
            self._flush_logs()
            return result

        return select_action

    def _wrap_predict_action_chunk(self, original):
        @functools.wraps(original)
        def predict_action_chunk(batch, *args, **kwargs):
            start = self._clock()
            result = original(batch, *args, **kwargs)
            elapsed_ms = (self._clock() - start) * 1000.0
            in_step = getattr(self._local, 'in_step', False)
            if in_step:
                self._local.chunk_in_step = True
            with self._lock:
                if not in_step:  # chunk or RTC engine: no select_action sees the frames
                    self._guard('frozen_camera', self._check_frames, batch)
                if self._config.slow_inference.measure == 'chunk':
                    self._guard('slow_inference', self._check_slow, elapsed_ms)
            self._flush_logs()
            return result

        return predict_action_chunk

    def _note_chunk_in_step(self, called):
        """Warn once when select_action never reaches predict_action_chunk."""
        if called:
            self._chunk_in_step_seen = True
            return
        if self._chunk_in_step_seen or self._warned_no_chunk:
            return
        self._steps_without_chunk += 1
        steps = getattr(getattr(self._policy, 'config', None), 'n_action_steps', None)
        limit = 2 * steps if isinstance(steps, int) and steps > 0 else 200
        if self._steps_without_chunk >= limit:
            self._warned_no_chunk = True
            self._log(
                logging.WARNING,
                f'lerobot_medkit: {type(self._policy).__name__}.select_action ran '
                f'{self._steps_without_chunk} times without calling predict_action_chunk: '
                'slow_inference measure: chunk sees nothing. Use measure: step for this policy',
            )

    def _guard(self, where, fn, *args):
        try:
            fn(*args)
        except Exception:  # noqa: B902 - the monitor must never break the policy
            count = self._failures.get(where, 0)
            self._failures[where] = count + 1
            if count == 0:
                self._log(
                    logging.ERROR, f'lerobot_medkit: {where} failed (logged once)', sys.exc_info()
                )

    def _log(self, level, message, exc_info=None):
        """Queue a log line; called with the lock held."""
        self._logs.append((level, message, exc_info))

    def _flush_logs(self):
        """Write queued log lines, outside the lock."""
        with self._lock:
            logs, self._logs = self._logs, []
        for level, message, exc_info in logs:
            logger.log(level, message, exc_info=exc_info)

    # What each call means

    def _on_reset(self):
        self.episode += 1
        self.step = 0
        self._slow.reset_window()

    def _check_slow(self, elapsed_ms):
        change = self._slow.update(elapsed_ms)
        if change is None:
            return
        code = self.code('INFERENCE_SLOW')
        if change:
            what = 'steps' if self._config.slow_inference.measure == 'step' else 'inferences'
            self._transport.report_fault(
                code,
                self._config.slow_inference.severity,
                f'mean time {self._slow.mean_ms:.0f} ms over the last {self._slow.window} '
                f'{what}, limit {self._slow.max_ms:.0f} ms',
                self.policy_id,
            )
        else:
            self._transport.clear_fault(code, self.policy_id)

    def _camera_check(self, key):
        if key in self._cameras:
            return self._cameras[key]
        name = key[len(IMAGE_PREFIX):]
        code = self.code(f'CAMERA_{_camera_code(name)}_FROZEN')
        other = self._camera_codes.get(code)
        if other is not None:
            self._log(
                logging.ERROR,
                f'lerobot_medkit: {other!r} and {key!r} both map to {code}: '
                f'{key!r} is not checked',
            )
            self._cameras[key] = None
            return None
        self._camera_codes[code] = key
        check = FrozenFrames(self._config.frozen_camera.identical_frames, _frames_equal)
        check.code = code
        check.name = name
        self._cameras[key] = check
        return check

    def _check_frames(self, batch):
        if self._config.frozen_camera.identical_frames <= 0 or not isinstance(batch, dict):
            return
        # A robot that sends its last observation again (its driver stalled) says so:
        # those frames are the same on purpose, and not a frozen camera.
        if getattr(self._robot, 'observation_repeated', False):
            return
        for key, frame in batch.items():
            if not key.startswith(IMAGE_PREFIX) or not hasattr(frame, 'shape'):
                continue
            check = self._camera_check(key)
            if check is None:
                continue
            # Keep a copy: the caller may reuse the buffer for the next frame.
            change = check.update(frame.clone() if hasattr(frame, 'clone') else frame.copy())
            if change is None:
                continue
            # Looked up at each report: the robot may learn the camera's node late.
            source = self.camera_source(check.name)
            if change:
                self._transport.report_fault(
                    check.code,
                    self._config.frozen_camera.severity,
                    f'{key}: {check.identical_frames} identical frames in a row, '
                    'as the policy received them',
                    source,
                )
            else:
                self._transport.clear_fault(check.code, source)


def make_transport(config, component_id):
    """Build the transport `config` names."""
    if config.transport == 'none':
        from lerobot_medkit.transport import NullTransport

        return NullTransport()
    from lerobot_medkit.rclpy_transport import RclpyTransport

    node_name = config.rclpy.node_name or f"_lerobot_medkit_{component_id.replace('-', '_')}"
    return RclpyTransport(
        node_name=node_name,
        setup_topic=config.rclpy.setup_topic,
        report_service=config.rclpy.report_service,
    )


def attach(policy, config, robot=None, transport=None):
    """Monitor `policy`. `config`: a MedkitConfig, a dict, or a YAML path.

    `robot`: the LeRobot `Robot` the policy drives, if any; its `id` names the
    component (`<robot id>-lerobot`) unless `component_id` is set, and its
    `camera_sources`, if it has them, name the entity of each camera.
    `transport`: a Transport to use instead of the one `config` names, for
    example `RclpyTransport(node=my_node)` to report through a node of your own.
    """
    from lerobot_medkit import config as config_module

    if isinstance(config, str):
        config = config_module.load(config)
    elif isinstance(config, dict):
        config = config_module.from_dict(config)
    if transport is None:
        transport = make_transport(config, entities.component_id(config, robot))
    return PolicyMonitor(policy, config, transport, robot=robot).attach()
