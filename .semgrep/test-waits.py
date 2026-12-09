# Fixtures for test-waits.yml: each `ruleid:` line must match, each `ok:` must not.
# The rules include test paths only; --test runs them on this file regardless.
import socket
import subprocess
import time

from launch.actions import TimerAction


def fixed_wait():
    # ruleid: medkit-test-sleep-outside-loop
    time.sleep(2.0)


def polling(ready, proc_alive, requests_get, deadline):
    while not ready():
        # ok: medkit-test-sleep-outside-loop
        time.sleep(0.1)
    while not ready() and time.monotonic() < deadline:
        # ok: medkit-test-sleep-outside-loop
        time.sleep(0.1)
    while requests_get() != 200:
        # ok: medkit-test-sleep-outside-loop
        time.sleep(0.1)
    while proc_alive() is None:
        # ok: medkit-test-sleep-outside-loop
        time.sleep(0.1)
    for _ in range(30):
        if ready():
            break
        # ok: medkit-test-sleep-outside-loop
        time.sleep(0.1)
    while time.monotonic() < deadline:
        if ready():
            return True
        # ok: medkit-test-sleep-outside-loop
        time.sleep(0.1)
    return False


def fixed_loops(procs):
    for _ in range(3):
        # ruleid: medkit-test-sleep-outside-loop
        time.sleep(0.1)
    while True:
        # ruleid: medkit-test-sleep-outside-loop
        time.sleep(6)
        break
    for _p in procs:
        # ruleid: medkit-test-sleep-outside-loop
        time.sleep(7)
    end = time.monotonic() + 5
    while time.monotonic() < end:
        # ruleid: medkit-test-sleep-outside-loop
        time.sleep(0.4)


def pacing():
    # nosemgrep: medkit-test-sleep-outside-loop -- paces the fake publisher at 10 Hz
    time.sleep(0.1)


def unbounded(proc, cmd):
    # ruleid: medkit-test-wait-without-timeout
    proc.communicate()
    # ruleid: medkit-test-wait-without-timeout
    proc.wait()
    # ruleid: medkit-test-wait-without-timeout
    subprocess.run(cmd, check=True)
    # ruleid: medkit-test-wait-without-timeout
    proc.communicate(b'x')
    # ruleid: medkit-test-wait-without-timeout
    subprocess.run(cmd, timeout=None)
    # ok: medkit-test-wait-without-timeout
    proc.communicate(timeout=10)
    # ok: medkit-test-wait-without-timeout
    proc.wait(timeout=10)
    # ok: medkit-test-wait-without-timeout
    subprocess.run(cmd, check=True, timeout=30)


def killed(proc):
    proc.kill()
    # ok: medkit-test-wait-without-timeout
    proc.wait()


def launch(nodes, gateway):
    # ruleid: medkit-test-timer-action-start-delay
    delayed = TimerAction(period=2.0, actions=nodes)
    return [gateway, delayed]


def free_port():
    sock = socket.socket()
    # ruleid: medkit-test-port-picked-and-released
    sock.bind(('127.0.0.1', 0))
    port = sock.getsockname()[1]
    sock.close()
    return port


def free_port_with():
    with socket.socket() as sock:
        # ruleid: medkit-test-port-picked-and-released
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def listening_socket():
    srv = socket.socket()
    # ok: medkit-test-port-picked-and-released
    srv.bind(('127.0.0.1', 0))
    srv.listen()
    return srv

