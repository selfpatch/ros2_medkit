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

"""lerobot-medkit-rollout: argument split and attaching to a built rollout context."""

import os
import signal
import sys
import threading
import types

from lerobot_medkit import MemoryTransport, rollout
import pytest

from test_monitor import FakePolicy, robot  # noqa: I100


@pytest.mark.parametrize(
    'argv, config, rest',
    [
        (['--medkit.config=m.yaml', '--robot.type=x'], 'm.yaml', ['--robot.type=x']),
        (['--robot.type=x', '--medkit.config', 'm.yaml', '--fps=30'], 'm.yaml',
         ['--robot.type=x', '--fps=30']),
        (['--robot.type=x'], None, ['--robot.type=x']),
    ],
)
def test_split_args(argv, config, rest):
    assert rollout._split_args(argv) == (config, rest)


def fake_rollout_module(policy, robot_=None):
    def build_rollout_context(cfg, shutdown_event):
        return types.SimpleNamespace(
            policy=types.SimpleNamespace(policy=policy),
            hardware=types.SimpleNamespace(robot_wrapper=types.SimpleNamespace(inner=robot_)),
            runtime=types.SimpleNamespace(cfg=cfg, shutdown_event=shutdown_event),
            cfg=cfg,
        )

    def create_strategy(config):
        return types.SimpleNamespace(setup=lambda ctx: None)

    return types.SimpleNamespace(
        build_rollout_context=build_rollout_context, create_strategy=create_strategy
    )


def set_up(module, ctx):
    """Run the strategy's setup, as lerobot_rollout.rollout() does once the context is built."""
    module.create_strategy('strategy').setup(ctx)
    return ctx


@pytest.fixture
def config_file(tmp_path):
    path = tmp_path / 'medkit.yaml'
    path.write_text('lerobot_medkit:\n  transport: none\n')
    return str(path)


def test_install_attaches_with_the_policy_and_the_robot(config_file, monkeypatch):
    transport = MemoryTransport()
    monkeypatch.setattr('lerobot_medkit.monitor.make_transport', lambda c, cid: transport)
    module = fake_rollout_module(FakePolicy(), robot('arm7'))
    holder = rollout.install(config_file, rollout_module=module)
    ctx = module.build_rollout_context('cfg', None)
    assert 'monitor' not in holder  # nothing attached until the strategy's setup
    set_up(module, ctx)
    assert ctx.cfg == 'cfg'
    assert holder['monitor'].attached
    assert transport.setups[0]['component']['id'] == 'arm7-lerobot'


def test_install_skips_remote_inference(config_file):
    module = fake_rollout_module(None, robot())
    holder = rollout.install(config_file, rollout_module=module)
    set_up(module, module.build_rollout_context('cfg', None))
    assert 'monitor' not in holder and 'context' not in holder


def test_main_requires_the_config():
    with pytest.raises(SystemExit):
        rollout.main(['--robot.type=x'])


def run_main(monkeypatch, config_file, engine_failed, exit_code, raise_=None, hardware=None):
    """rollout.main() with a stand-in lerobot_rollout whose run ends with `exit_code`."""
    transport = MemoryTransport()
    monkeypatch.setattr('lerobot_medkit.monitor.make_transport', lambda c, cid: transport)
    module = fake_rollout_module(FakePolicy(), robot())
    engine = types.SimpleNamespace(
        failed=engine_failed, failure_traceback='Traceback\nboom\nRuntimeError: dead'
    )

    def fake_main():
        ctx = module.build_rollout_context('cfg', None)
        ctx.policy.inference = engine
        ctx.hardware.robot_wrapper.hardware_failure = hardware
        set_up(module, ctx)
        if raise_ is not None:
            raise raise_
        if exit_code is not None:
            raise SystemExit(exit_code)

    module.main = fake_main
    lerobot = types.ModuleType('lerobot')
    scripts = types.ModuleType('lerobot.scripts')
    scripts.lerobot_rollout = module
    lerobot.scripts = scripts
    monkeypatch.setitem(__import__('sys').modules, 'lerobot', lerobot)
    monkeypatch.setitem(__import__('sys').modules, 'lerobot.scripts', scripts)
    monkeypatch.setitem(__import__('sys').modules, 'lerobot.scripts.lerobot_rollout', module)
    if raise_ is not None:
        with pytest.raises(type(raise_)):
            rollout.main([f'--medkit.config={config_file}'])
    elif exit_code:
        with pytest.raises(SystemExit) as exit_:
            rollout.main([f'--medkit.config={config_file}'])
        assert exit_.value.code == exit_code
    else:
        rollout.main([f'--medkit.config={config_file}'])
    return transport


def test_a_failed_engine_raises_rollout_failed_on_the_component(monkeypatch, config_file):
    transport = run_main(monkeypatch, config_file, engine_failed=True, exit_code=1)
    raised = [e for e in transport.events if e[0] == 'raise']
    assert raised == [(
        'raise', 'ROLLOUT_FAILED', 'error',
        'lerobot-rollout ended on a terminal fault of its inference engine: '
        'Traceback | boom | RuntimeError: dead',
        'so101-lerobot',
    )]
    assert transport.closed


def test_a_clean_run_raises_nothing(monkeypatch, config_file):
    transport = run_main(monkeypatch, config_file, engine_failed=False, exit_code=None)
    assert not [e for e in transport.events if e[0] == 'raise']
    assert transport.closed


def raised(transport):
    return [e[3] for e in transport.events if e[0] == 'raise']


def test_a_robot_failure_is_reported_with_what_failed(monkeypatch, config_file):
    error = ConnectionError('driver gone')
    transport = run_main(monkeypatch, config_file, engine_failed=False, exit_code=None,
                         raise_=error, hardware='send_action: ConnectionError: driver gone')
    assert raised(transport) == [
        'lerobot-rollout ended on a robot failure: send_action: ConnectionError: driver gone'
    ]


def test_an_exception_is_reported(monkeypatch, config_file):
    transport = run_main(monkeypatch, config_file, engine_failed=False, exit_code=None,
                         raise_=RuntimeError('bad'))
    assert raised(transport) == ['lerobot-rollout ended on RuntimeError: bad']


def test_another_exit_code_is_reported(monkeypatch, config_file):
    # --interactive takes its failure from the session's controller: only the code is seen.
    transport = run_main(monkeypatch, config_file, engine_failed=False, exit_code=1)
    assert raised(transport) == ['lerobot-rollout ended on exited with 1']


class LeRobotSignalHandler:
    """What lerobot.utils.process.ProcessSignalHandler does (lerobot 0.7).

    The first shutdown signal sets the event; a second one exits with status 1.
    """

    _SUPPORTED_SIGNALS = ('SIGINT', 'SIGTERM', 'SIGHUP', 'SIGQUIT')

    def __init__(self, use_threads, display_pid=False):
        self.shutdown_event = threading.Event()
        self._counter = 0
        self._register_handlers()

    @property
    def counter(self):
        return self._counter

    def _register_handlers(self):
        def _signal_handler(signum, frame):
            self.shutdown_event.set()
            self._counter += 1
            if self._counter > 1:
                sys.exit(1)

        for name in self._SUPPORTED_SIGNALS:
            signal.signal(getattr(signal, name), _signal_handler)


@pytest.fixture
def signals():
    """Put the process's shutdown signal handlers back after the test."""
    names = LeRobotSignalHandler._SUPPORTED_SIGNALS
    saved = {n: signal.getsignal(getattr(signal, n)) for n in names}
    yield
    for name, handler in saved.items():
        signal.signal(getattr(signal, name), handler)


class LockedRobotWrapper:
    """Like lerobot's robot wrapper: hardware_failure takes the lock get_observation holds."""

    def __init__(self):
        self.inner = robot()
        self.in_get_observation = False
        self._failure = None

    @property
    def hardware_failure(self):
        # Inside a signal handler during get_observation, the real one deadlocks.
        assert not self.in_get_observation, 'read while the control thread holds the lock'
        return self._failure


def run_stopped(monkeypatch, config_file, sent, failed_before=False, failed_after=None,
                transport=None):
    """rollout.main() with LeRobot's signal handling: `sent` signals arrive while it stops.

    Like lerobot_rollout.rollout(): the handler is made before the context is built,
    the first signal starts the stop, and a second one ends the process with 1.
    """
    transport = transport or MemoryTransport()
    monkeypatch.setattr('lerobot_medkit.monitor.make_transport', lambda c, cid: transport)
    module = fake_rollout_module(FakePolicy(), robot())
    module.ProcessSignalHandler = LeRobotSignalHandler
    engine = types.SimpleNamespace(failed=False, failure_traceback='Traceback\nRuntimeError: dead')

    def fake_main():
        handler = module.ProcessSignalHandler(use_threads=True)
        ctx = module.build_rollout_context('cfg', handler.shutdown_event)
        ctx.policy.inference = engine
        wrapper = ctx.hardware.robot_wrapper = LockedRobotWrapper()
        set_up(module, ctx)
        engine.failed = failed_before
        for signum in sent:
            wrapper.in_get_observation = True  # the signal lands mid-observation
            try:
                os.kill(os.getpid(), signum)
            finally:
                wrapper.in_get_observation = False
            # A failure LeRobot records while it stops (a teardown error, say).
            wrapper._failure = failed_after
        if engine.failed:
            raise SystemExit(1)

    module.main = fake_main
    install_fake_lerobot(monkeypatch, module)
    try:
        rollout.main([f'--medkit.config={config_file}'])
        code = 0
    except SystemExit as exit_:
        code = exit_.code
    return transport, code


def install_fake_lerobot(monkeypatch, module):
    lerobot = types.ModuleType('lerobot')
    scripts = types.ModuleType('lerobot.scripts')
    scripts.lerobot_rollout = module
    lerobot.scripts = scripts
    monkeypatch.setitem(sys.modules, 'lerobot', lerobot)
    monkeypatch.setitem(sys.modules, 'lerobot.scripts', scripts)
    monkeypatch.setitem(sys.modules, 'lerobot.scripts.lerobot_rollout', module)


@pytest.mark.parametrize('sent', [
    [signal.SIGINT, signal.SIGINT],    # a second Ctrl-C while it stops
    [signal.SIGINT, signal.SIGTERM],   # a process manager's SIGTERM after a slow stop
    [signal.SIGTERM, signal.SIGTERM],
    [signal.SIGHUP, signal.SIGQUIT],
])
def test_an_exit_after_a_shutdown_signal_is_a_stop(monkeypatch, config_file, signals, sent):
    transport, code = run_stopped(monkeypatch, config_file, sent)
    assert code == 1  # LeRobot's forced exit
    assert raised(transport) == []
    assert transport.closed


def test_one_signal_and_a_clean_stop_raises_nothing(monkeypatch, config_file, signals):
    transport, code = run_stopped(monkeypatch, config_file, [signal.SIGINT])
    assert code == 0 and raised(transport) == []


def test_a_failure_before_the_signal_is_still_reported(monkeypatch, config_file, signals):
    transport, code = run_stopped(monkeypatch, config_file, [signal.SIGINT], failed_before=True)
    assert code == 1
    assert raised(transport) == [
        'lerobot-rollout ended on a terminal fault of its inference engine: '
        'Traceback | RuntimeError: dead'
    ]


def test_a_failure_while_it_stops_is_not_reported(monkeypatch, config_file, signals):
    transport, code = run_stopped(monkeypatch, config_file, [signal.SIGINT, signal.SIGINT],
                                  failed_after='disconnect: OSError')
    assert code == 1 and raised(transport) == []


def test_a_signal_while_the_monitor_closes_waits_for_it(monkeypatch, config_file, signals):
    class SignalledOnClose(MemoryTransport):

        def close(self):
            os.kill(os.getpid(), signal.SIGINT)  # a second signal, mid close
            self.closed = True

    transport, code = run_stopped(monkeypatch, config_file, [signal.SIGINT],
                                  transport=SignalledOnClose())
    assert transport.closed  # close() ran to its end
    assert code == 1  # and the signal was delivered after it: LeRobot's forced exit


def test_ctrl_c_before_lerobot_handles_signals_is_not_reported(monkeypatch, config_file):
    # Python's own SIGINT handler: KeyboardInterrupt, not a failure.
    transport = run_main(monkeypatch, config_file, engine_failed=False, exit_code=None,
                         raise_=KeyboardInterrupt())
    assert raised(transport) == []


def test_rollout_publishes_what_the_engine_hands_the_robot(config_file, monkeypatch):
    import numpy as np

    transport = MemoryTransport()
    monkeypatch.setattr('lerobot_medkit.monitor.make_transport', lambda c, cid: transport)
    module = fake_rollout_module(FakePolicy(), robot())
    warmup = threading.Event()
    engine = types.SimpleNamespace(
        get_action=lambda obs: np.full((6,), 4.0, np.float32), _compile_warmup_done=warmup
    )
    original = module.build_rollout_context

    def with_engine(cfg, shutdown_event):
        ctx = original(cfg, shutdown_event)
        ctx.policy.inference = engine
        return ctx

    module.build_rollout_context = with_engine
    holder = rollout.install(config_file, rollout_module=module)
    # transport: none in the file; the monitor's topics go to the test's transport.
    ctx = set_up(module, module.build_rollout_context('cfg', None))
    monitor = holder['monitor']
    assert monitor.actions_from_engine and monitor.warming_up()
    warmup.set()
    assert not monitor.warming_up()
    assert ctx.policy.inference.get_action({}).tolist() == [4.0] * 6
    assert [t for t, _ in transport.published] == ['/lerobot/so101_lerobot/action']
