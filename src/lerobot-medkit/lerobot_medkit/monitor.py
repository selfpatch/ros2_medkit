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

With `topics.enabled`, what the policy got and did goes on topics of the
policy app (entities.topic_names), for the fault manager's recordings:

- each observation as the policy got it, after LeRobot's preprocessing, from
  `select_action`, or from `predict_action_chunk` when an engine calls it
  without `select_action` (lerobot's asynchronous engine, on its own thread).
  The state goes every time; each camera image at most once per
  `topics.image_period_sec`, taken down (every n-th row and column, on the
  tensor, before it is copied) so that all cameras together stay under
  `topics.image_bytes_per_sec`, and only while something subscribes;
- the action, in robot units: what LeRobot's inference engine handed the
  robot (`actions_from_engine`, set by lerobot-medkit-rollout, for the sync
  and the asynchronous engine alike), else what `select_action` returned,
  through `postprocess` (the policy's postprocessor);
- the time of each model inference.

`attach()` makes the publishers of these topics. `wait_for_recorder()` waits,
at most `topics.wait_for_recorder_sec`, until the fault manager is found and
its subscriptions match them: what a new run publishes before that is not
recorded. lerobot-medkit-rollout calls it after the strategy's setup, before
LeRobot's loop, with LeRobot's shutdown event as `stop`.

The inferences an engine runs to warm up (`warming_up`, set by
lerobot-medkit-rollout for the asynchronous engine) are neither timed nor
published: their actions are thrown away.

Each fault is reported on the entity it is about:

- `INFERENCE_SLOW`: the policy app, `<component>-policy`.
- `CAMERA_<NAME>_FROZEN`: the camera's entity. `frozen_camera.sources`,
  else `robot.camera_sources` (for the example's robot, the ROS 2 node that
  publishes the images), else the component. Frames the robot marks as a
  repeat of its last observation (`robot.observation_repeated`) are not
  counted: a stalled driver is not a frozen camera.
- `ROLLOUT_FAILED`: the component (rollout.py).

The code names the fault and the entity (`source_id`) says where it is, so
the same fault has the same code on every robot. `code_prefix`, when set, goes
in front of each code (`<PREFIX>_INFERENCE_SLOW`).

On a GPU a policy call can return once its work is queued. When the policy's
parameters are on CUDA (or MPS), the monitor waits for that device before it
takes the end time of a call it times, so the time is the device's work, not
the launch. LeRobot's sync engine copies the action to the CPU right after
`select_action` (`.cpu()`), which waits for the device as well.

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


def _reraise(error):
    raise error


def device_synchronizer(policy):
    """Return a function that waits for the device the policy runs on, or None (CPU)."""
    try:
        import torch
    except ImportError:
        return None
    device = None
    parameters = getattr(policy, 'parameters', None)
    if callable(parameters):
        try:
            device = next(iter(parameters())).device
        except (StopIteration, TypeError, AttributeError):
            device = None
    if device is None:
        configured = getattr(getattr(policy, 'config', None), 'device', None)
        try:
            device = torch.device(configured) if configured else None
        except (RuntimeError, TypeError):
            device = None
    if device is None:
        return None
    if device.type == 'cuda':
        # This device, not the current one: a policy on cuda:1 is waited for on cuda:1.
        return lambda: torch.cuda.synchronize(device)
    if device.type == 'mps':
        return torch.mps.synchronize
    return None


def _downsampled(value, max_bytes):
    """Return the first image of a batch (C, H, W) as float32, every n-th row and column.

    n is the smallest stride that keeps it within `max_bytes`; it is applied to
    the tensor before anything is copied off it. None if one pixel is too much.
    """
    import numpy as np

    if value.ndim == 4:
        value = value[0]
    if value.ndim != 3:
        return None
    channels, height, width = (int(n) for n in value.shape)
    stride = 1
    while channels * -(-height // stride) * -(-width // stride) * 4 > max_bytes:
        if stride >= max(height, width):
            return None
        stride += 1
    small = value[:, ::stride, ::stride]
    if hasattr(small, 'detach'):
        small = small.detach().float().cpu().numpy()
    return np.ascontiguousarray(small, dtype=np.float32)


def _first(value):
    """Return the first item of a batch, as a float32 numpy array."""
    import numpy as np

    if hasattr(value, 'detach'):
        value = value.detach().float().cpu().numpy()
    array = np.asarray(value, dtype=np.float32)
    return array[0] if array.ndim in (2, 4) else array


class PolicyMonitor:
    """Monitors `policy` (driving `robot`, if given) with `config`, through `transport`."""

    def __init__(
        self,
        policy,
        config,
        transport,
        robot=None,
        postprocess=None,
        clock=time.monotonic,
        synchronize='auto',
    ):
        from lerobot_medkit import __version__

        self._policy = policy
        self._config = config
        self._transport = transport
        self._robot = robot
        self._postprocess = postprocess
        self._clock = clock
        # Waits for the policy's device before an end time is taken (None: CPU).
        self._synchronize = device_synchronizer(policy) if synchronize == 'auto' else synchronize
        self.setup = entities.describe(policy, config, robot, version=__version__)
        features = getattr(getattr(policy, 'config', None), 'input_features', None) or {}
        self._topics, clashes = entities.topic_names(config, self.component_id, features)
        if clashes:
            logger.error(
                'lerobot_medkit: %s give the same topic name as another key: not published',
                clashes,
            )
        cameras = [key for key in self._topics if str(key).startswith(IMAGE_PREFIX)]
        topics = config.topics
        # Each image's share of the budget: all cameras together stay under it.
        self._image_bytes = int(
            topics.image_bytes_per_sec * topics.image_period_sec / max(1, len(cameras))
        )
        self._image_sent = {}  # image key -> clock time of its last image
        # Set by lerobot-medkit-rollout: the engine publishes the actions it sends.
        self.actions_from_engine = False
        # Set by lerobot-medkit-rollout: True while the engine runs its warmup inferences.
        self.warming_up = lambda: False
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
        """Return the fault code: `suffix`, after `code_prefix` and `_` when one is set."""
        return entities.fault_code(self._config, suffix)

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
        if self._config.topics.enabled:
            self._transport.open_topics(self._topic_kinds())
        # A run that starts passes what the previous run of this component left raised.
        self._transport.pass_fault(self.code('ROLLOUT_FAILED'), self.component_id)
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

    def wait_for_recorder(self, stop=None):
        """Wait up to topics.wait_for_recorder_sec until the fault manager receives the topics.

        Call it after `attach()` and before the loop: what is published before the
        fault manager's subscriptions match a new run's publishers is not recorded.
        `stop` (a threading.Event, such as LeRobot's shutdown event) ends the wait at
        once. Returns True when it receives them (one info line with the times); else
        logs one line and returns False.
        """
        timeout = self._config.topics.wait_for_recorder_sec
        if not self._config.topics.enabled or timeout <= 0:
            return True
        wait = self._transport.wait_for_recorder(list(self._topics.values()), timeout, stop)
        if wait.stopped:
            logger.info(
                'lerobot_medkit: stopped while waiting for the fault manager, after %.2f s',
                wait.waited,
            )
            return False
        if wait.found and not wait.unmatched:
            if wait.found_after is not None:
                logger.info(
                    'lerobot_medkit: the fault manager receives the topics: starting after '
                    '%.2f s (fault manager found after %.2f s, first subscription after %s)',
                    wait.waited,
                    wait.found_after,
                    'none' if wait.subscribed_after is None else f'{wait.subscribed_after:.2f} s',
                )
            return True
        if not wait.found:
            what = 'the fault manager was not found'
        else:
            what = 'not received: ' + ', '.join(
                f'{topic} (no subscription of the fault manager)' if subscriptions == 0
                else f'{topic} ({matched} of {subscriptions} subscriptions matched)'
                for topic, (matched, subscriptions) in sorted(wait.unmatched.items())
            )
        logger.warning(
            'lerobot_medkit: starting after %.1f s (topics.wait_for_recorder_sec), %s: '
            'recordings can miss the first steps of this run',
            timeout,
            what,
        )
        return False

    def _topic_kinds(self):
        kinds = {}
        for key, topic in self._topics.items():
            if str(key).startswith(IMAGE_PREFIX):
                kinds[topic] = 'image'
            elif key == 'inference_ms':
                kinds[topic] = 'number'
            else:
                kinds[topic] = 'array'
        return kinds

    def detach(self):
        self._attached = False
        for name, own in self._originals.items():
            if own is None:
                delattr(self._policy, name)
            else:
                setattr(self._policy, name, own)
        self._originals.clear()

    def report_fault(self, name, severity, description):
        """Raise fault `name` (code_prefix applied) on the LeRobot component.

        For what the caller's own loop knows: a failed attempt, for example.
        """
        self._transport.report_fault(self.code(name), severity, description, self.component_id)

    def pass_fault(self, name):
        """Pass fault `name` on the LeRobot component: the condition is gone."""
        self._transport.pass_fault(self.code(name), self.component_id)

    def report_rollout_failed(self, description):
        """Raise `ROLLOUT_FAILED` on the component: LeRobot's loop ended on a fault."""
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
                if self._times('step'):
                    self._wait_for_device()
            finally:
                self._local.in_step = False
            elapsed_ms = (self._clock() - start) * 1000.0
            with self._lock:
                self._guard('frozen_camera', self._check_frames, batch)
                if self._config.slow_inference.measure == 'step':
                    self._guard('slow_inference', self._check_slow, elapsed_ms)
                self._note_chunk_in_step(self._local.chunk_in_step)
                if self._config.topics.enabled:
                    self._guard('topics', self._publish_observation, batch)
                    if not self.actions_from_engine:
                        self._guard('topics', self._publish_returned_action, result)
                self.step += 1
            self._flush_logs()
            return result

        return select_action

    def _wrap_predict_action_chunk(self, original):
        @functools.wraps(original)
        def predict_action_chunk(batch, *args, **kwargs):
            start = self._clock()
            result = original(batch, *args, **kwargs)
            if self._times('chunk'):
                self._wait_for_device()
            elapsed_ms = (self._clock() - start) * 1000.0
            in_step = getattr(self._local, 'in_step', False)
            if in_step:
                self._local.chunk_in_step = True
            elif self._warming_up():
                return result  # a warmup inference: its actions are thrown away
            with self._lock:
                if not in_step:  # chunk or RTC engine: no select_action sees the frames
                    self._guard('frozen_camera', self._check_frames, batch)
                if self._config.slow_inference.measure == 'chunk':
                    self._guard('slow_inference', self._check_slow, elapsed_ms)
                if self._config.topics.enabled:
                    if not in_step:
                        self._guard('topics', self._publish_observation, batch)
                    self._guard(
                        'topics',
                        self._transport.publish_number,
                        self._topics['inference_ms'],
                        elapsed_ms,
                    )
            self._flush_logs()
            return result

        return predict_action_chunk

    def _times(self, call):
        """Tell whether the time of a `call` ('step', 'chunk') is used: checked or published."""
        slow = self._config.slow_inference
        checked = slow.max_ms > 0 and slow.measure == call
        return checked or (call == 'chunk' and self._config.topics.enabled)  # inference_ms

    def _wait_for_device(self):
        if self._synchronize is None:
            return
        # Outside the lock: another thread's call (an RTC engine's) must not wait on this one.
        try:
            self._synchronize()
        except Exception:  # noqa: B902 - the monitor must never break the policy
            with self._lock:
                self._guard('synchronize', _reraise, sys.exc_info()[1])
            self._flush_logs()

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

    def _warming_up(self):
        try:
            return bool(self.warming_up())
        except Exception:  # noqa: B902 - an engine without the flag is not warming up
            return False

    def publish_action(self, action):
        """Publish `action` (robot units) on the action topic: what the engine sent the robot."""
        if not self._config.topics.enabled:
            return
        with self._lock:
            self._guard('topics', self._publish_action, action)
        self._flush_logs()

    def _publish_action(self, action):
        if isinstance(action, dict):
            # A LeRobot transition: keyed by TransitionKey.ACTION, whose value is 'action'.
            action = next(
                (v for k, v in action.items() if getattr(k, 'value', k) == 'action'), None
            )
            if action is None:
                return
        self._transport.publish_array(self._topics['action'], _first(action).reshape(-1))

    def _publish_returned_action(self, action):
        if self._postprocess is not None:
            action = self._postprocess(action)
        self._publish_action(action)

    def _publish_observation(self, batch):
        if not isinstance(batch, dict):
            return
        now = self._clock()
        topics = self._config.topics
        for key, value in batch.items():
            topic = self._topics.get(key)
            if topic is None or not hasattr(value, 'shape'):
                continue
            if not key.startswith(IMAGE_PREFIX):
                array = _first(value)
                if array.ndim == 1:
                    self._transport.publish_array(topic, array)
                continue
            last = self._image_sent.get(key)
            if last is not None and now - last < topics.image_period_sec:
                continue
            if not self._transport.listened(topic):
                continue  # no copy of an image nobody receives
            image = _downsampled(value, self._image_bytes)
            if image is not None:
                self._image_sent[key] = now
                self._transport.publish_image(topic, image)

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
            self._transport.pass_fault(code, self.policy_id)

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
                self._transport.pass_fault(check.code, source)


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


def attach(policy, config, robot=None, transport=None, postprocess=None):
    """Monitor `policy`. `config`: a MedkitConfig, a dict, or a YAML path.

    `robot`: the LeRobot `Robot` the policy drives, if any; its `id` names the
    component (`<robot id>-lerobot`) unless `component_id` is set, and its
    `camera_sources`, if it has them, name the entity of each camera.
    `transport`: a Transport to use instead of the one `config` names, for
    example `RclpyTransport(node=my_node)` to report through a node of your own.
    `postprocess`: turns what `select_action` returns into robot units for the
    action topic (the policy's postprocessor); without it the raw action goes.
    """
    from lerobot_medkit import config as config_module

    if isinstance(config, str):
        config = config_module.load(config)
    elif isinstance(config, dict):
        config = config_module.from_dict(config)
    own = transport is None
    monitor = None
    try:
        if own:
            transport = make_transport(config, entities.component_id(config, robot))
        monitor = PolicyMonitor(policy, config, transport, robot=robot, postprocess=postprocess)
        return monitor.attach()
    except BaseException:
        # Failed or interrupted (a second Ctrl-C): undo it, the caller gets no monitor.
        if monitor is not None:
            monitor.detach()
        if own and transport is not None:
            transport.close()
        raise
