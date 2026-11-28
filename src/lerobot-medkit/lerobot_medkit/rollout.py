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
attached right after `lerobot-rollout` has loaded the policy and connected
the robot, with both. Remote inference has no local policy: the monitor is
then not attached, with a warning.

When the run ends on a failure once the monitor is attached (an exit code
other than 0, or an exception), the monitor raises `<PREFIX>_ROLLOUT_FAILED` on
the component and waits up to `FLUSH_SEC` for the fault manager to take it
before the process exits. The description says why, from the most precise
source LeRobot keeps: the inference engine's traceback (`lerobot-rollout` then
ends with `SystemExit(1)`), the robot's first I/O failure
(`robot_wrapper.hardware_failure`), the exception, or the exit code. The next
run of the same component passes it when it attaches. Ctrl-C is not a failure.
"""

import logging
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
    """Make `rollout_module.build_rollout_context` attach a monitor. Returns the holder."""
    from lerobot_medkit import attach, load

    if rollout_module is None:
        from lerobot.scripts import lerobot_rollout as rollout_module

    config = load(config_path)
    original = rollout_module.build_rollout_context
    holder = {}

    def build_rollout_context(*args, **kwargs):
        ctx = original(*args, **kwargs)
        policy = ctx.policy.policy
        if policy is None:
            logger.warning('lerobot_medkit: remote inference, no local policy to monitor')
            return ctx
        robot = ctx.hardware.robot_wrapper.inner
        holder['monitor'] = monitor = attach(policy, config, robot=robot)
        holder['context'] = ctx
        logger.info(
            'lerobot_medkit: monitoring %s on %s as %s',
            type(policy).__name__,
            robot,
            monitor.component_id,
        )
        return ctx

    rollout_module.build_rollout_context = build_rollout_context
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
    except KeyboardInterrupt:
        raise
    except Exception as error:  # noqa: B902 - reported, then raised again unchanged
        if _report_failure(holder, f'{type(error).__name__}: {error}'):
            flush_sec = FLUSH_SEC
        raise
    finally:
        monitor = holder.get('monitor')
        if monitor is not None:
            monitor.close(flush_timeout_sec=flush_sec)


def _report_failure(holder, how):
    """Report how the run ended. True if it was reported (the monitor was attached)."""
    monitor, ctx = holder.get('monitor'), holder.get('context')
    if monitor is None:
        return False
    engine = getattr(getattr(ctx, 'policy', None), 'inference', None)
    robot = getattr(getattr(ctx, 'hardware', None), 'robot_wrapper', None)
    hardware = getattr(robot, 'hardware_failure', None)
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
