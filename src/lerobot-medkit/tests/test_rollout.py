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
            cfg=cfg,
        )

    return types.SimpleNamespace(build_rollout_context=build_rollout_context)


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
    assert 'monitor' not in holder  # nothing attached until the context is built
    ctx = module.build_rollout_context('cfg', None)
    assert ctx.cfg == 'cfg'
    assert holder['monitor'].attached
    assert transport.setups[0]['component']['id'] == 'arm7-lerobot'


def test_install_skips_remote_inference(config_file):
    module = fake_rollout_module(None, robot())
    holder = rollout.install(config_file, rollout_module=module)
    module.build_rollout_context('cfg', None)
    assert holder == {}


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
        'raise', 'SO101_LEROBOT_ROLLOUT_FAILED', 'error',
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


def test_ctrl_c_is_not_a_failure(monkeypatch, config_file):
    transport = run_main(monkeypatch, config_file, engine_failed=False, exit_code=None,
                         raise_=KeyboardInterrupt())
    assert raised(transport) == []
