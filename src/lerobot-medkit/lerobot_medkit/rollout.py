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

"""`lerobot-medkit-rollout`: `lerobot-rollout` with the monitor attached.

    lerobot-medkit-rollout --medkit.config=medkit.yaml <lerobot-rollout arguments>

Every other argument goes to `lerobot-rollout` unchanged. The monitor is
attached at the start of the strategy's setup, once `lerobot-rollout` has
loaded the policy and connected the robot, with both. Remote inference has no
local policy: the monitor is then not attached, with a warning. After the
setup, LeRobot's loop starts once the fault manager receives the monitor's
topics, or after `topics.wait_for_recorder_sec` (`Monitor.wait_for_recorder`),
or at once on a shutdown signal. LeRobot calls the setup inside the `try`
whose `finally` tears the strategy down: a second signal while the monitor
attaches or waits exits through that teardown, as in the loop. A strategy
that fails to construct (LeRobot's `create_strategy`, before that `try`) has
the monitor attached then, so its failure is reported too.

When the run ends on a failure once the monitor is attached (an exit code
other than 0, or an exception), the monitor raises `ROLLOUT_FAILED` on
the component and waits up to `FLUSH_SEC` for the fault manager to take it
before the process exits. The description says why, from the most precise
source LeRobot keeps: the inference engine's traceback (`lerobot-rollout` then
ends with `SystemExit(1)`), the robot's first I/O failure
(`robot_wrapper.hardware_failure`), the exception, or the exit code. The next
run of the same component passes it when it attaches.

A stop is not a failure. LeRobot stops on the first shutdown signal (SIGINT,
SIGTERM, SIGHUP, SIGQUIT) and exits with status 1 on a second one, such as a
second Ctrl-C, or the SIGTERM a process manager sends when the stop takes too
long. So once a shutdown signal has arrived, how the run then ends is not
reported, unless LeRobot's inference engine recorded a terminal fault (with
its traceback, as above): a robot error or an exit code after a stop is part
of the stop. The signal handler only notes the signal: it runs on the
control thread, maybe while that thread holds the robot wrapper's lock, so it
reads nothing of LeRobot's.
"""

import contextlib
import logging
import signal
import sys

logger = logging.getLogger('lerobot_medkit')
CONFIG_ARG = '--medkit.config'
FLUSH_SEC = 5.0


def _split_args(argv):
    config, rest = None, []
    args = iter(argv)
    for arg in args:
        if arg == CONFIG_ARG:
            config = next(args, None)
        elif arg.startswith(CONFIG_ARG + '='):
            config = arg.split('=', 1)[1]
        else:
            rest.append(arg)
    return config, rest


def install(config_path, rollout_module=None):
    """Make `rollout_module`'s strategies attach a monitor in their setup. Returns the holder."""
    from lerobot_medkit import attach, load

    if rollout_module is None:
        from lerobot.scripts import lerobot_rollout as rollout_module

    config = load(config_path)
    original = rollout_module.create_strategy
    original_build = rollout_module.build_rollout_context
    holder = {}
    _watch_shutdown_signals(rollout_module, holder)

    def build_rollout_context(*args, **kwargs):
        holder['built'] = ctx = original_build(*args, **kwargs)
        return ctx

    def attach_to(ctx):
        policy = ctx.policy.policy
        if policy is None:
            logger.warning('lerobot_medkit: remote inference, no local policy to monitor')
            return None
        robot = ctx.hardware.robot_wrapper.inner
        holder['monitor'] = monitor = attach(
            policy, config, robot=robot, postprocess=getattr(ctx.policy, 'postprocessor', None)
        )
        holder['context'] = ctx
        _watch_engine(getattr(ctx.policy, 'inference', None), monitor)
        logger.info(
            'lerobot_medkit: monitoring %s on %s as %s',
            type(policy).__name__,
            robot,
            monitor.component_id,
        )
        return monitor

    def create_strategy(*args, **kwargs):
        try:
            strategy = original(*args, **kwargs)
        except Exception:  # noqa: B902 - raised again unchanged
            # Attached now, so main() reports the failure as ROLLOUT_FAILED.
            if 'built' in holder:
                try:
                    attach_to(holder['built'])
                except Exception:  # noqa: B902 - the strategy's error is the one to raise
                    logger.exception('lerobot_medkit: not attached to report the failure')
            raise
        setup = strategy.setup

        def setup_with_monitor(ctx):
            monitor = attach_to(ctx)
            setup(ctx)
            if monitor is not None:
                # Before LeRobot's loop: so the recordings hold the run from its first step.
                runtime = getattr(ctx, 'runtime', None)
                monitor.wait_for_recorder(stop=getattr(runtime, 'shutdown_event', None))

        strategy.setup = setup_with_monitor
        return strategy

    rollout_module.build_rollout_context = build_rollout_context
    rollout_module.create_strategy = create_strategy
    return holder


def main(argv=None):
    config_path, rest = _split_args(sys.argv[1:] if argv is None else argv)
    if config_path is None:
        sys.exit(f'lerobot-medkit-rollout: {CONFIG_ARG}=<file.yaml> is required')
    holder = install(config_path)
    from lerobot.scripts import lerobot_rollout

    sys.argv = [sys.argv[0]] + rest
    flush_sec = 1.0
    try:
        lerobot_rollout.main()
    except SystemExit as exit_:
        if exit_.code not in (None, 0) and _report_failure(holder, f'exited with {exit_.code}'):
            flush_sec = FLUSH_SEC
        raise
    except Exception as error:  # noqa: B902 - reported, then raised again unchanged
        if _report_failure(holder, f'{type(error).__name__}: {error}'):
            flush_sec = FLUSH_SEC
        raise
    finally:
        monitor = holder.get('monitor')
        if monitor is not None:
            # A second signal now would exit from inside close(): it waits until then.
            with _signals_deferred():
                monitor.close(flush_timeout_sec=flush_sec)


SHUTDOWN_SIGNALS = ('SIGINT', 'SIGTERM', 'SIGHUP', 'SIGQUIT')  # ProcessSignalHandler's


def _watch_engine(engine, monitor):
    """Publish the actions `engine` hands the robot, and skip its warmup inferences.

    `get_action` is where LeRobot's sync and asynchronous engines give the
    control loop its next action, in robot units: the action topic then shows
    what was sent, whatever the engine.
    """
    get_action = getattr(engine, 'get_action', None)
    if get_action is None:
        return
    monitor.actions_from_engine = True

    def get_action_published(*args, **kwargs):
        action = get_action(*args, **kwargs)
        if action is not None:
            monitor.publish_action(action)
        return action

    engine.get_action = get_action_published
    # The asynchronous engine runs warmup inferences first and throws their actions
    # away; it sets this event once they are done. Other engines run none.
    warmup_done = getattr(engine, '_compile_warmup_done', None)
    if warmup_done is not None and hasattr(warmup_done, 'is_set'):
        monitor.warming_up = lambda: not warmup_done.is_set()


def _known_failure(holder):
    """Return (engine, hardware failure) of the run, as LeRobot records them."""
    ctx = holder.get('context')
    engine = getattr(getattr(ctx, 'policy', None), 'inference', None)
    robot = getattr(getattr(ctx, 'hardware', None), 'robot_wrapper', None)
    return engine, getattr(robot, 'hardware_failure', None)


def _watch_shutdown_signals(rollout_module, holder):
    """Note the first shutdown signal LeRobot's handler gets."""
    handler_class = getattr(rollout_module, 'ProcessSignalHandler', None)
    if handler_class is None:
        return

    def first_signal(signum):
        # Nothing else here: the control thread may hold a LeRobot lock right now.
        holder.setdefault('stopped_by', signum)

    class WatchedSignalHandler(handler_class):

        def _register_handlers(self):
            super()._register_handlers()
            for name in SHUTDOWN_SIGNALS:
                number = getattr(signal, name, None)
                if number is None:
                    continue
                handler = signal.getsignal(number)
                if not callable(handler):
                    continue

                def chained(signum, frame, handler=handler):
                    first_signal(signum)
                    handler(signum, frame)

                try:
                    signal.signal(number, chained)
                except (ValueError, OSError):  # not the main thread: LeRobot skips it too
                    continue

    rollout_module.ProcessSignalHandler = WatchedSignalHandler


@contextlib.contextmanager
def _signals_deferred():
    """Hold the shutdown signals that arrive inside the block; deliver the first after it."""
    held, previous = [], {}
    for name in SHUTDOWN_SIGNALS:
        number = getattr(signal, name, None)
        if number is None:
            continue
        try:
            previous[number] = signal.signal(number, lambda signum, frame: held.append(signum))
        except (ValueError, OSError):
            continue
    try:
        yield
    finally:
        for number, handler in previous.items():
            signal.signal(number, handler)
        if held:
            signal.raise_signal(held[0])


def _report_failure(holder, how):
    """Report how the run ended. True if it was reported (the monitor was attached)."""
    monitor = holder.get('monitor')
    if monitor is None:
        return False
    engine, hardware = _known_failure(holder)
    if 'stopped_by' in holder and not getattr(engine, 'failed', False):
        logger.info(
            'lerobot_medkit: the run was stopped (signal %d), not reported as a failure',
            holder['stopped_by'],
        )
        return False
    if getattr(engine, 'failed', False):
        trace = str(getattr(engine, 'failure_traceback', '') or 'no traceback')
        lines = [line for line in trace.strip().splitlines() if line.strip()]
        why = 'a terminal fault of its inference engine: ' + ' | '.join(lines[-3:])
    elif hardware:
        why = f'a robot failure: {hardware}'
    else:
        why = how
    monitor.report_rollout_failed(f'lerobot-rollout ended on {why}'[:1000])
    return True


if __name__ == '__main__':
    main()
