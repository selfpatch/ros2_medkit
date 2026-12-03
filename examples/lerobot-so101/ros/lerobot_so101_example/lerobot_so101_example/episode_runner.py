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

"""Episode runner: runs a campaign of attempts, each one a `lerobot-rollout` run.

An attempt is what a person does with a real arm: put the scene back (here:
reset the simulation), start `lerobot-rollout` (`rollout_command`), and stop
it with Ctrl-C (SIGINT) when the task is over. The simulation tells the runner
when that is (`~/task_status`): the cube lifted 5 cm, or `max_steps` steps.

Each attempt is appended to a JSON-lines file and the last ones are published
on `~/attempts`. The output of each `lerobot-rollout` run goes to its own log
file next to it. An attempt that cannot run to the end (the rollout exits on
its own, or the robot stops stepping) is `aborted`, not a failure of the
policy. Start and end are wall-clock times.

A failed attempt is reported to the ros2_medkit fault manager as
EPISODE_FAILED, on the LeRobot component: the attempt is a run of the LeRobot
policy on this robot, and the runner only reports it. The component id comes
from lerobot-medkit (`lerobot_medkit.component_id`), from the robot id and the
lerobot-medkit config the rollouts use (`robot_id`, `medkit_config`), so the
runner and the monitor name the same component. The start and end of the
attempt are in the description, so the faults of the camera, the robot and the
policy in the same time window can be read next to it. EPISODE_FAILED is passed
(PASSED) when every attempt starts, so each failed attempt confirms it again,
with a recording of its own; a clear would acknowledge it, and that is the
operator's call. The attempt list counts the failed attempts. Reports go
through lerobot-medkit's queued, retried ROS 2 transport, in order: a PASSED
never overtakes the previous attempt's FAILED.

`inference_delay_ms` above 0 (./scripts/inject-slow-inference.sh),
`robot_failure_after_steps` above 0, or `inference_failure_after` above 0,
starts the next attempts through `faulty_rollout.py`, which injects that fault
(an inference failure on LeRobot's asynchronous engine).
"""

import collections
import json
import os
import shlex
import signal
import subprocess
import threading
import time

import lerobot_medkit
from lerobot_medkit.rclpy_transport import RclpyTransport
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

EPISODE_FAILED = 'EPISODE_FAILED'
FAULTY_ROLLOUT = ['python3', '-m', 'lerobot_so101_example.faulty_rollout']


class EpisodeRunner(Node):

    def __init__(self):
        super().__init__('episode_runner')
        self.declare_parameter('num_episodes', 10)
        self.declare_parameter('autostart', False)
        self.declare_parameter('gap_sec', 1.0)
        self.declare_parameter('episode_timeout_sec', 300.0)
        # No simulation step for this long: the attempt is aborted (the policy hangs, say)
        self.declare_parameter('stall_timeout_sec', 60.0)
        # Until the first step: lerobot-rollout may first download the checkpoint
        self.declare_parameter('start_timeout_sec', 300.0)
        # After SIGINT, lerobot-rollout gets this long to stop before SIGKILL
        self.declare_parameter('stop_timeout_sec', 30.0)
        self.declare_parameter('robot_ns', '/so101/so101_sim')
        self.declare_parameter('rollout_command', '')
        self.declare_parameter('checkpoint', '')
        self.declare_parameter('results_file', '/data/results/attempts.jsonl')
        self.declare_parameter('history_size', 50)
        # The robot id and lerobot-medkit config of the rollouts: they name the component.
        self.declare_parameter('robot_id', 'so101')
        self.declare_parameter('medkit_config', '')
        self.declare_parameter('inference_delay_ms', 0)
        self.declare_parameter('robot_failure_after_steps', 0)
        self.declare_parameter('inference_failure_after', 0)

        ns = self.get_parameter('robot_ns').value
        self._calls = ReentrantCallbackGroup()
        self._sim_reset = self.create_client(Trigger, f'{ns}/reset', callback_group=self._calls)
        self.create_subscription(
            String, f'{ns}/task_status', self._on_status, 10, callback_group=self._calls
        )
        self._attempts_pub = self.create_publisher(String, '~/attempts', 10)
        self._faults = RclpyTransport(node=self)
        path = self.get_parameter('medkit_config').value
        medkit = lerobot_medkit.load(path) if path else lerobot_medkit.from_dict({})
        # Raises, as the monitor would, for a robot id that names no component.
        self._component = lerobot_medkit.component_id(
            medkit, robot_id=self.get_parameter('robot_id').value
        )
        self._episode_failed = lerobot_medkit.fault_code(medkit, EPISODE_FAILED)
        self.create_service(
            Trigger,
            '~/start_campaign',
            self._on_start_campaign,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )

        self._done = threading.Event()
        self._last_status = None
        self._last_status_time = time.monotonic()
        self._attempts = []
        self._thread = None
        self._rollout = None  # the lerobot-rollout run of the current attempt
        self._next_number = 1
        # The simulation counts episodes from 0 after a restart: ids carry the run start.
        self._run_id = time.strftime('%Y%m%d-%H%M%S', time.gmtime())
        if not shlex.split(self.get_parameter('rollout_command').value):
            raise ValueError('rollout_command is empty')
        if self.get_parameter('autostart').value:
            self._start(int(self.get_parameter('num_episodes').value))

    def _on_start_campaign(self, request, response):
        num = int(self.get_parameter('num_episodes').value)
        response.success = self._start(num)
        response.message = (
            f'campaign of {num} attempts started'
            if response.success
            else 'a campaign is already running'
        )
        return response

    def _start(self, num):
        if self._thread is not None and self._thread.is_alive():
            return False
        self._thread = threading.Thread(target=self._run_campaign, args=(num,), daemon=True)
        self._thread.start()
        return True

    def _on_status(self, msg):
        status = json.loads(msg.data)
        self._last_status = status
        self._last_status_time = time.monotonic()
        if status.get('done'):
            self._done.set()

    def _reset_sim(self):
        if not self._sim_reset.wait_for_service(timeout_sec=60.0):
            raise RuntimeError('simulation reset is not available')
        future = self._sim_reset.call_async(Trigger.Request())
        deadline = time.monotonic() + 60.0
        while not future.done():
            if time.monotonic() > deadline:
                raise RuntimeError('simulation reset did not answer')
            time.sleep(0.01)
        result = future.result()
        if not result.success:
            raise RuntimeError(f'simulation reset failed: {result.message}')
        return json.loads(result.message)

    def _run_campaign(self, num):
        gap = float(self.get_parameter('gap_sec').value)
        self.get_logger().info(f'campaign of {num} attempts started')
        successes = 0
        for _ in range(num):
            attempt = self._run_attempt()
            successes += attempt['outcome'] == 'success'
            self._record(attempt)
            time.sleep(gap)
        self.get_logger().info(f'campaign done: {successes}/{num} succeeded')

    def _log_path(self, number):
        results = self.get_parameter('results_file').value
        directory = os.path.join(os.path.dirname(results) or '.', 'logs')
        os.makedirs(directory, exist_ok=True)
        return os.path.join(directory, f'{self._run_id}-attempt{number:04d}.log')

    def _run_attempt(self):
        number = self._next_number
        self._next_number += 1
        attempt = {
            'number': number,
            'episode_id': None,
            'seed': None,
            'checkpoint': self.get_parameter('checkpoint').value,
            'start': time.time(),
            'end': None,
            'steps': 0,
            'max_lift_m': 0.0,
            'outcome': None,
            'abort_reason': None,
            'rollout_exit_code': None,
            'log': self._log_path(number),
        }
        self._done.clear()
        self._last_status = None
        # The previous attempt's failure is over: this one starts without it.
        self._faults.pass_fault(self._episode_failed, self._component)
        rollout = None
        try:
            info = self._reset_sim()
            attempt['episode_id'] = f"{self._run_id}-ep{info['episode']:05d}"
            attempt['seed'] = info['seed']
            rollout = self._rollout = self._start_rollout(attempt['log'])
            reason = self._wait_done(rollout, attempt['log'])
            status = self._last_status
            if status is not None:
                attempt['steps'] = status['step']
                attempt['max_lift_m'] = status['max_lift_m']
            if reason is not None:
                attempt['outcome'], attempt['abort_reason'] = 'aborted', reason
            else:
                attempt['outcome'] = 'success' if status['success'] else 'failure'
        except (RuntimeError, OSError) as error:
            attempt['outcome'], attempt['abort_reason'] = 'aborted', str(error)
        finally:
            if rollout is not None:
                attempt['rollout_exit_code'] = self._stop_rollout(rollout)
                self._rollout = None
        attempt['end'] = time.time()
        if attempt['outcome'] == 'failure':
            fields = ('episode_id', 'number', 'seed', 'start', 'end', 'checkpoint')
            self._faults.report_fault(
                self._episode_failed,
                'error',
                json.dumps({k: attempt[k] for k in fields}),
                self._component,
            )
        summary = (
            f"attempt {number} ({attempt['episode_id']}): {attempt['outcome']} after "
            f"{attempt['steps']} steps, {attempt['end'] - attempt['start']:.1f} s"
        )
        # One call site per severity: rclpy refuses to change it between calls.
        if attempt['outcome'] == 'aborted':
            self.get_logger().warning(f"{summary}: {attempt['abort_reason']}")
        else:
            self.get_logger().info(summary)
        return attempt

    def _start_rollout(self, log_path):
        command = shlex.split(self.get_parameter('rollout_command').value)
        env = dict(os.environ)
        delay_ms = int(self.get_parameter('inference_delay_ms').value)
        fail_after = int(self.get_parameter('robot_failure_after_steps').value)
        model_fails = int(self.get_parameter('inference_failure_after').value)
        if delay_ms > 0 or fail_after > 0 or model_fails > 0:
            command = FAULTY_ROLLOUT + command[1:]
            env['INFERENCE_DELAY_MS'] = str(delay_ms)
            env['ROBOT_FAILURE_AFTER_STEPS'] = str(fail_after)
            env['INFERENCE_FAILURE_AFTER'] = str(model_fails)
            if model_fails > 0:
                # The engine that records a model failure as its terminal fault. ACT has no
                # RTC: its chunk mode. The simulation steps a few times a second, not at the
                # 50 fps the engine plans for, so a queued chunk's observation can pass
                # LeRobot's 5 s age limit before the injected failure comes.
                command += [
                    '--inference.type=rtc', '--inference.rtc.enabled=false',
                    '--inference.max_observation_age_s=60',
                ]
            self.get_logger().warning(
                f'injected: +{delay_ms} ms per model inference, robot failure after '
                f'{fail_after or "no"} steps, model failure after {model_fails or "no"} '
                'inferences'
            )
        with open(log_path, 'w') as log:
            # A process group of its own: SIGINT reaches lerobot-rollout only, as Ctrl-C would.
            return subprocess.Popen(
                command, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True
            )

    def close(self):
        """Stop the attempt's lerobot-rollout (a process group of its own), send what is queued."""
        rollout = self._rollout
        if rollout is not None:
            self._stop_rollout(rollout)
        self._faults.close()

    def _stop_rollout(self, rollout):
        if rollout.poll() is None:
            rollout.send_signal(signal.SIGINT)
            try:
                rollout.wait(timeout=float(self.get_parameter('stop_timeout_sec').value))
            except subprocess.TimeoutExpired:
                self.get_logger().warning('lerobot-rollout did not stop after SIGINT, killing it')
                rollout.kill()
                rollout.wait()
        return rollout.returncode

    def _wait_done(self, rollout, log_path):
        """Return None once the simulation reports done, else why the attempt is given up."""
        timeout = float(self.get_parameter('episode_timeout_sec').value)
        stall = float(self.get_parameter('stall_timeout_sec').value)
        start = float(self.get_parameter('start_timeout_sec').value)
        # The episode's time limit starts with its first step, after the checkpoint is
        # loaded (and downloaded, the first time).
        deadline = None
        self._last_status_time = time.monotonic()
        started = time.monotonic()
        while not self._done.wait(0.5):
            now = time.monotonic()
            stepped = self._last_status is not None and self._last_status.get('step', 0) > 0
            if not stepped:
                code = rollout.poll()
                if code is not None:
                    return (
                        f'lerobot-rollout exited with {code} before the episode ended: '
                        f'{_tail(log_path)}'
                    )
                if now - started > start:
                    return f'no first step within {start:.0f} s (start_timeout_sec)'
                continue
            if deadline is None:
                deadline = now + timeout
            code = rollout.poll()
            if code is not None:
                return (
                    f'lerobot-rollout exited with {code} before the episode ended: '
                    f'{_tail(log_path)}'
                )
            if now > deadline:
                return f'timed out after {timeout:.0f} s'
            if stall > 0 and now - self._last_status_time > stall:
                return f'no simulation step for {stall:.0f} s'
        return None

    def _record(self, attempt):
        self._attempts.append(attempt)
        del self._attempts[: -int(self.get_parameter('history_size').value)]
        self._attempts_pub.publish(String(data=json.dumps(self._attempts)))
        path = self.get_parameter('results_file').value
        if path:
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            with open(path, 'a') as results:
                results.write(json.dumps(attempt) + '\n')


def _tail(path, lines=3):
    """Return the last lines of a rollout's log, for the abort reason."""
    try:
        with open(path) as log:
            return ' | '.join(line.strip() for line in collections.deque(log, maxlen=lines))
    except OSError as error:
        return f'no log ({error})'


def main():
    rclpy.init()
    node = EpisodeRunner()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
