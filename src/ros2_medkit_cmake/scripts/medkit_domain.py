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

"""Runtime ``ROS_DOMAIN_ID`` allocation for tests.

A test asks for one or more domains when it starts and holds them, through an
open socket, for exactly as long as it runs. The kernel closes that socket when
the holder dies for any reason, including SIGKILL, so a domain is never leaked
by a crashed run.

The lock is ``domain_coordinator.domain_id`` from ``ament_cmake_ros``, which is
installed on every distro we build for. It binds a TCP socket on
``32768 + domain`` and holds it for the lifetime of its context. That socket is
what carries the allocation past a single CTest run: two ``ctest`` processes
started by two different ``colcon`` package jobs contend for the same ports,
which no CTest ``RESOURCE_LOCK`` can do.

The reach of that lock is one NETWORK NAMESPACE, not one machine, and the
difference matters. Two containers on the same host each get their own
namespace, so each can bind ``32768 + 47`` and believe it holds domain 47 - yet
DDS multicast crosses Docker's default bridge, so nodes in those two containers
would see each other, and so would a robot stack on the same LAN that uses the
domain. The lock cannot reach them, so every test's discovery is kept on its own
host instead, see ``apply_to_environ``: ``ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST``,
or ``ROS_LOCALHOST_ONLY=1`` on Humble, and an inherited ``ROS_STATIC_PEERS`` is
removed. Nothing a test starts needs discovery beyond the host it runs on. A
remote host that lists this host in its own ``ROS_STATIC_PEERS`` can still reach
the tests.

Three things here are ours rather than upstream's:

* the band, see ``USABLE_DOMAINS`` below, and the run-time check that the band
  is actually safe on the machine the tests run on, see ``verify_band``;
* waiting. ``domain_id`` raises as soon as it has tried its selector 100 times,
  which under ``ctest -j`` simply means "everything is busy right now". A test
  that cannot have a domain yet has to wait for one, with a bound, not fail.
* all-or-nothing acquisition for a test that needs several domains, see
  ``hold_domains``.

---------------------------------------------------------------------------
Why the band is not simply 1-232
---------------------------------------------------------------------------

RTPS gives every DDS domain a 250-port slice of the UDP space:

  slice(d) = [7400 + 250 * d, 7400 + 250 * d + 249]

Cyclone DDS 0.10.5, what both Humble and Jazzy ship, binds the multicast
sockets at offsets 0 and 1 unconditionally, on every configuration -
ddsi_portmapping.c forces the participant index to 0 for both multicast cases,
so the index never enters into it. Those sockets do set both SO_REUSEPORT and
SO_REUSEADDR, but a collision there is still fatal: Linux only grants the reuse
exemption when every socket that ever held the port opted in, so an ordinary
socket already sitting on it blocks the bind regardless. A failed multicast bind
aborts domain creation, so this is the failure that actually kills a node:

  ddsi_udp_create_conn: failed to bind to ANY:53150: address in use
  rmw_create_node: failed to create domain, error Error

53150 is 7400 + 250 * 183, the multicast base port of domain 183 - the failure
above is exactly the case this band protects against.

The unicast sockets, at offsets 10 + 2p and 11 + 2p for participant index p,
depend on Discovery/ParticipantIndex. On Humble, rmw_cyclonedds_cpp emits no
<Discovery> element, so the default "none" applies and the single unicast socket
gets a kernel-assigned port with no relation to the domain. On Jazzy,
rmw_cyclonedds_cpp injects <ParticipantIndex>auto</ParticipantIndex> with
MaxAutoParticipantIndex 32, so unicast does land on offsets 10 through 75 - but
a collision there is not fatal, it just advances to the next participant index.

Fast DDS 3.6.2 (Lyrical) derives every listening port from the formula and never
falls back to a kernel-assigned one; its participant id mutates by +2 for up to
100 tries on collision. A failed multicast bind there is only a warning, so
discovery degrades instead of the process dying.

What keeping a domain's slice out of the ephemeral range buys, then: on every
distro it protects offsets 0 and 1, the one collision that is fatal. On Jazzy it
additionally covers offsets 10 through 75. On Humble the unicast socket sits
outside the scheme entirely and needs no protection, since a kernel-assigned
port is free by construction.

The protection is deterministic rather than statistical: once a socket with the
reuse options holds a port, the kernel will not also hand that port out as an
ephemeral one. The race runs one way - the unrelated process has to grab the
port before the participant starts, never the other way around.

The kernel hands out ephemeral ports from net.ipv4.ip_local_port_range, which
defaults to 32768-60999. Any unrelated process - a browser, a package manager, a
second test run - can be given a port in that range, and if it is one of ours
the whole domain stops working. Mapped back through the formula, the default
range covers domains 101 to 214: domain 101's slice, 32650-32899, already
overlaps the range starting at 32768.

The usable domains are the ones whose whole slice sits outside that range: 1-100
and 215-231. Domain 0 stays free because it is the ROS 2 default a developer
shell uses, and 232 is dropped because its slice runs past 65535. Upstream's
``domain_coordinator`` selector uses 1-100 only; the extra 17 are ours and are
the reason a selector is passed in at all.

That derivation is only true for a machine whose range is the default one, and
the range is a sysctl any operator, image or Kubernetes node can change. With
``net.ipv4.ip_local_port_range`` set to ``1024 65535``, which is a common
hardening and scaling setting, every domain in the band above is inside it and
45% of all ephemeral ports land in a slice the band calls safe. So the band is
not taken on trust: ``verify_band`` reads the live range on the machine that
RUNS the tests, at the moment a test asks for a domain, and refuses to hand one
out when the band does not hold there. Reading is enough, and reading is all
that is possible: ``/proc/sys`` is mounted read-only inside a container, so the
check can see the host's setting but can never quietly "fix" it. A machine where
the file cannot be read at all is refused rather than assumed to be a default
one, since that assumption is exactly the thing the check exists to stop making.
"""

import contextlib
import errno
import fcntl
import os
import random
import re
import socket
import sys
import time

import domain_coordinator

#: Where this file and its sibling scripts live, for callers that need to spawn
#: one of them.
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

#: Every DDS domain a test may use. See the module docstring for the derivation.
#: Checked against the live kernel range by verify_band() before it is used, so
#: this is the band the derivation allows and never on its own the band a given
#: machine can honour.
USABLE_DOMAINS = tuple(range(1, 101)) + tuple(range(215, 232))

#: RTPS reserves [RTPS_PORT_BASE + RTPS_DOMAIN_GAIN * d, ... + GAIN - 1] for
#: domain d. Fixed by the RTPS specification, not configurable.
RTPS_PORT_BASE = 7400
RTPS_DOMAIN_GAIN = 250

#: The top of the UDP port space, which is what excludes domain 232.
MAX_UDP_PORT = 65535

#: Where the kernel publishes the ports it may hand to any process that asks for
#: one. Read at run time, on the machine that runs the tests: in CI the machine
#: that builds is not the machine that tests, so a configure-time check would be
#: reading the wrong kernel.
EPHEMERAL_RANGE_FILE = '/proc/sys/net/ipv4/ip_local_port_range'

#: Declares the ephemeral range for a machine where the file above cannot be
#: read at all. Written '<low>-<high>' or '<low> <high>'.
#:
#: When the file IS readable, this does not replace it: the two are merged to
#: the widest range, so a declaration can only ever make the check stricter.
#: That is deliberate. An override that could narrow the range would be a way to
#: silence the check, and the check has to be un-silenceable to be worth having.
EPHEMERAL_RANGE_ENV = 'MEDKIT_TEST_EPHEMERAL_PORT_RANGE'

#: The coordination port of a domain is ``PORT_BASE + domain``. Fixed by
#: ``domain_coordinator``; mirrored here so tests can reason about the lock.
PORT_BASE = domain_coordinator.impl.PORT_BASE

#: How long to keep trying before giving up, in seconds. Under ``ctest -j`` on a
#: large machine more tests can be in flight than the band has domains, and the
#: right answer for the excess is to wait for one to be handed back.
#:
#: The CMake helpers set this per test, to a fraction of that test's own CTest
#: TIMEOUT, so the wait ends and the wrapper reports while the test is still
#: alive to report it. Left at a fixed default it was routinely longer than the
#: timeout that would kill it, which made the failure message unreachable on
#: almost every test in the tree.
WAIT_TIMEOUT_ENV = 'MEDKIT_TEST_DOMAIN_WAIT'
DEFAULT_WAIT_TIMEOUT = float(os.environ.get(WAIT_TIMEOUT_ENV, '180'))

#: Environment variable a test carries to say how many domains it needs.
DOMAIN_COUNT_ENV = 'MEDKIT_TEST_DOMAINS'

#: Narrows the band this process draws from, as a comma separated list of
#: domains and inclusive ranges, for example '1-8,215'. Validated to be a subset
#: of USABLE_DOMAINS, so it can pin the allocator to part of the band but can
#: never point it at a domain the band excludes. The allocator's own tests use
#: it to work against a handful of domains they have proved they can bind,
#: rather than assuming the whole band is theirs to take.
BAND_ENV = 'MEDKIT_TEST_DOMAIN_BAND'

#: CTest label a test carries to say it creates no ROS entities at all, and so
#: needs no domain. A label rather than an environment entry on purpose: the
#: environment is inherited by everything a test starts, and a test that spawns
#: a wrapped child would hand it its own declaration.
NO_DOMAIN_LABEL = 'no_ros_domain'

#: Where the extra domains of a multi-domain test are published.
SECONDARY_ENV = 'MEDKIT_SECONDARY_DOMAINS'

#: Where Fast DDS keeps its shared memory on Linux.
SHM_DIR = '/dev/shm'

#: Every shared-memory sweep takes this lock. It lives in /dev/shm, so it reaches
#: exactly the processes whose segments a sweep can remove.
SHM_SWEEP_LOCK = '/dev/shm/medkit_shm_sweep.lock'

#: The lock file of a Fast DDS data segment. 2.x names start fastrtps, 3.x fastdds.
SEGMENT_LOCK = re.compile(r'^(?:fastrtps|fastdds)_[0-9a-f]{16}_el$')

#: A Fast DDS port file. Its name is the port number, shared by every participant
#: on the machine that takes that port, on any domain.
PORT_FILE = re.compile(r'^(?:fastrtps|fastdds)_port[0-9]+$')

#: The first four bytes of a built port file: boost's InitializedSegment.
PORT_BUILT = 2

#: A port file left unbuilt this long has no live creator. Fast DDS builds one in
#: well under a second.
UNBUILT_PORT_AGE_SEC = 10.0

#: Set to 1 for a test that kills a Fast DDS participant and checks that its own
#: wrapper reclaims the memory. That wrapper holds SHM_SWEEP_LOCK exclusively from
#: the start of the command to the end of its own sweep.
SHM_EXCLUSIVE_ENV = 'MEDKIT_TEST_SHM_EXCLUSIVE'

#: Held exclusively by every wrapper whose test binds UDP 5353. It lives in
#: /dev/shm, so it serializes the tests of one test run, one container per job.
MDNS_PORT_LOCK = '/dev/shm/medkit_mdns_5353.lock'

#: Set to 1 for a test that binds UDP 5353 (the mDNS port) and needs it to itself.
#: Its wrapper holds MDNS_PORT_LOCK exclusively from before the command starts to
#: the end of the command.
MDNS_EXCLUSIVE_ENV = 'MEDKIT_TEST_MDNS_EXCLUSIVE'

#: CycloneDDS fragment for Humble's localhost-only discovery: room for 121
#: participants on one domain, above any test's process count.
CYCLONEDDS_PARTICIPANT_INDEX = (
    '<Discovery><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery>'
)

_RETRY_INTERVAL = 0.05

#: Upper multiple of _RETRY_INTERVAL for the randomised backoff between
#: acquisition attempts. See _try_take for why the randomisation is load-bearing.
_RETRY_JITTER = 4


class DomainAllocationError(RuntimeError):
    """A domain could not be obtained. See the specific cases below.

    The wrappers catch this base and report it, so every refusal reaches the
    reader as a sentence rather than as a traceback. Anything raised on the
    allocation path belongs under it.
    """


class NoDomainAvailable(DomainAllocationError):
    """Raised when the whole band stayed busy for longer than the caller waited."""


class LockPortsUnusable(DomainAllocationError):
    """Raised when this machine refuses the binds the scheme is built on.

    Kept apart from NoDomainAvailable on purpose. ``domain_coordinator`` throws
    away the errno (``except OSError: pass``), so a seccomp profile answering
    EACCES, or an exhausted file descriptor limit, is indistinguishable from a
    busy band to the code above it. Reported as contention it would advise
    lowering the test parallelism, which fixes nothing and points the reader at
    the wrong thing entirely: a wrapper failure must never be readable as
    ros2_medkit being broken.
    """


class EphemeralRangeUnknown(DomainAllocationError):
    """Raised when this machine will not say which ports it hands out.

    Deliberately not "assume the Linux default and carry on". The whole band is
    derived from that range, so assuming it is guessing at the one input the
    derivation has, and the guess fails silently: the tests run, the domains
    look fine, and a node dies with an unrelated-looking bind error whenever an
    ephemeral port happens to land in a slice.
    """


class UnsafeBand(DomainAllocationError):
    """Raised when the band this run would draw from is not safe on this machine.

    Not a downgrade to whatever is still safe, and not a warning. A run on an
    unsafe domain does not fail where the mistake is; it fails later, in another
    test, as a bind error that reads like a broken package.
    """


def _parse_port_range(text, source):
    """Turn '32768 60999' or '32768-60999' into (low, high)."""
    fields = text.replace('-', ' ').split()
    if len(fields) != 2:
        raise ValueError(f'{source}: expected two port numbers, got {text.strip()!r}')
    try:
        low, high = int(fields[0]), int(fields[1])
    except ValueError:
        raise ValueError(f'{source}: {text.strip()!r} is not a pair of port numbers')
    if not 0 < low <= high <= MAX_UDP_PORT:
        raise ValueError(
            f'{source}: {low}-{high} is not a usable port range (expected '
            f'0 < low <= high <= {MAX_UDP_PORT})'
        )
    return low, high


def read_ephemeral_range(env=None, path=None):
    """Return (low, high, source) for the ports this machine may hand to anybody.

    The kernel's own answer, widened by an explicit declaration if one is set.
    Never a default: a machine that answers neither way raises
    EphemeralRangeUnknown, because a guess here is invisible when it is wrong.
    """
    if env is None:
        env = os.environ
    if path is None:
        # Read through the module attribute rather than a default argument bound
        # at definition time, so a caller can point this at another file.
        path = EPHEMERAL_RANGE_FILE
    found = []
    declared = env.get(EPHEMERAL_RANGE_ENV)
    if declared:
        low, high = _parse_port_range(declared, EPHEMERAL_RANGE_ENV)
        found.append((low, high, f'{EPHEMERAL_RANGE_ENV}={low}-{high}'))
    unreadable = None
    try:
        with open(path) as handle:
            text = handle.read()
    except OSError as error:
        unreadable = error.strerror or str(error)
    else:
        low, high = _parse_port_range(text, path)
        found.append((low, high, f'{path} = {low}-{high}'))
    if not found:
        raise EphemeralRangeUnknown(
            f'cannot tell which ports this machine hands out as ephemeral: {path} could '
            f'not be read ({unreadable}). The safe DDS domain band is derived from that '
            'range, so assuming the Linux default would be a guess about the one thing '
            'the derivation depends on, and a wrong guess shows up as a node failing to '
            'bind in some other test. Declare the range explicitly with '
            f'{EPHEMERAL_RANGE_ENV}="<low>-<high>", the value of '
            'net.ipv4.ip_local_port_range on this host, or run where the file is '
            'readable. It is readable inside a container; only writing it is not.'
        )
    low = min(entry[0] for entry in found)
    high = max(entry[1] for entry in found)
    source = ' and '.join(entry[2] for entry in found)
    if len(found) > 1:
        source += f', widened to {low}-{high}'
    return low, high, source


def domain_slice(domain):
    """Return the (first, last) UDP port RTPS reserves for a domain."""
    first = RTPS_PORT_BASE + RTPS_DOMAIN_GAIN * domain
    return first, first + RTPS_DOMAIN_GAIN - 1


def domain_is_safe(domain, low, high):
    """Say whether this domain's whole RTPS slice avoids the ephemeral range."""
    first, last = domain_slice(domain)
    if last > MAX_UDP_PORT:
        return False
    return last < low or first > high


def unsafe_domains(domains, low, high):
    """Return the domains of *domains* whose slice this machine may hand out."""
    return tuple(domain for domain in domains if not domain_is_safe(domain, low, high))


def format_band(domains):
    """Render domains the way MEDKIT_TEST_DOMAIN_BAND wants them, runs collapsed."""
    parts = []
    for domain in sorted(set(domains)):
        if parts and domain == parts[-1][1] + 1:
            parts[-1][1] = domain
        else:
            parts.append([domain, domain])
    return ','.join(
        str(low) if low == high else f'{low}-{high}' for low, high in parts
    ) or '<none>'


def verify_band(domains, env=None):
    """Refuse the band unless every domain in it is safe on THIS machine.

    Returns (low, high, source) so a caller can report what it checked against.
    """
    low, high, source = read_ephemeral_range(env)
    unsafe = unsafe_domains(domains, low, high)
    if not unsafe:
        return low, high, source
    safe = tuple(domain for domain in domains if domain_is_safe(domain, low, high))
    shown = ', '.join(
        f'{domain} ({domain_slice(domain)[0]}-{domain_slice(domain)[1]})'
        for domain in unsafe[:3]
    )
    if len(unsafe) > 3:
        shown += f', and {len(unsafe) - 3} more'
    remedy = (
        f'run against the part of the band that is still safe here by setting '
        f'{BAND_ENV}={format_band(safe)} ({len(safe)} of {len(domains)} domains)'
        if safe else
        'no domain in the band is safe on this machine, so there is no subset to fall '
        f'back to; {BAND_ENV} cannot help here'
    )
    raise UnsafeBand(
        f'this machine hands out ephemeral ports from {low}-{high} ({source}), and '
        f'{len(unsafe)} of the {len(domains)} DDS domains this run would draw from map '
        f'to a UDP slice inside it: {shown}. RTPS binds domain d at '
        f'[{RTPS_PORT_BASE} + {RTPS_DOMAIN_GAIN}d, ... + {RTPS_DOMAIN_GAIN - 1}], and an '
        'unrelated process given one of those ports first kills every node on the domain '
        'with "failed to bind to ANY:<port>: address in use". Nothing was started, '
        'because a run on an unsafe domain fails later and somewhere else. Either restore '
        'the kernel default with '
        '"sysctl -w net.ipv4.ip_local_port_range=\'32768 60999\'", or ' + remedy + '.'
    )


def parse_band(spec):
    """Turn '1-8,215' into a tuple of domains, refusing anything outside the band."""
    domains = []
    for part in spec.split(','):
        part = part.strip()
        if not part:
            continue
        if '-' in part:
            low, _, high = part.partition('-')
            try:
                bounds = range(int(low), int(high) + 1)
            except ValueError:
                raise ValueError(f'{BAND_ENV}: {part!r} is not a range of domains')
            domains.extend(bounds)
        else:
            try:
                domains.append(int(part))
            except ValueError:
                raise ValueError(f'{BAND_ENV}: {part!r} is not a domain')
    if not domains:
        raise ValueError(f'{BAND_ENV}={spec!r} names no domains')
    outside = sorted(set(domains) - set(USABLE_DOMAINS))
    if outside:
        raise ValueError(
            f'{BAND_ENV}={spec!r} names {outside}, which the safe band excludes. It can '
            'narrow the band, never widen it - see the module docstring for why those '
            'domains are not usable.'
        )
    return tuple(dict.fromkeys(domains))


def default_band(env=None):
    """Return the band this process draws from."""
    if env is None:
        env = os.environ
    spec = env.get(BAND_ENV)
    return parse_band(spec) if spec else USABLE_DOMAINS


class BandSelector:
    """Walk the band in order, from a random starting point.

    ``domain_coordinator.domain_id`` calls this for each bind attempt, so the
    only contract is "return the next candidate". Starting at a random offset
    matters under load: a fixed start means every process on the machine tries
    the same domain first and walks the same order, so the first free slot is
    contended by all of them at once.
    """

    def __init__(self, domains=USABLE_DOMAINS, start=None):
        if not domains:
            raise ValueError('BandSelector needs at least one domain to draw from')
        self._domains = tuple(domains)
        if start is None:
            start = random.randrange(len(self._domains))
        self._next = start % len(self._domains)

    def __call__(self):
        domain = self._domains[self._next]
        self._next = (self._next + 1) % len(self._domains)
        return domain


def diagnose_bind_refusal(domains, probes=3):
    """Say why binding failed, when it was not simply that the port was taken.

    ``domain_coordinator`` swallows the errno, so ask the kernel ourselves: bind
    the same kind of socket to a few of the same ports and look at what comes
    back. EADDRINUSE everywhere means the band really is contended. Anything
    else is this machine refusing the mechanism, which is a different problem
    with a different answer.

    Returns None when the evidence says ordinary contention.
    """
    seen = []
    for domain in list(domains)[:probes]:
        try:
            probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        except OSError as error:
            return (
                f'this process cannot even create a socket ({error.strerror}). The DDS '
                'domain lock needs one socket per domain held; raise the open file '
                'limit for the test runner. This is the machine refusing the '
                'mechanism, not a busy band.'
            )
        try:
            probe.bind(('', PORT_BASE + domain))
        except OSError as error:
            if error.errno != errno.EADDRINUSE:
                return (
                    f'binding a DDS domain lock port was refused with '
                    f'{errno.errorcode.get(error.errno, error.errno)} '
                    f'({error.strerror}). The band is not busy, this machine will not '
                    f'let the test runner bind ports {PORT_BASE}-{PORT_BASE + 231} at '
                    'all - a sandbox or seccomp profile is the usual reason. This is '
                    'not a fault in the package under test.'
                )
            seen.append(domain)
        finally:
            probe.close()
    return None


def _release(managers):
    """Hand back every domain in *managers*.

    Always a clean exit, never the caller's exception: domain_id() catches
    OSError around its own yield, so throwing one into it would send it back
    around its retry loop instead of releasing the socket.
    """
    for manager in reversed(managers):
        manager.__exit__(None, None, None)


def _try_take(count, domains):
    """Take all *count* domains at once, or hold nothing at all.

    Returns (managers, domains) when the whole set was taken, and (None, None)
    when it was not - with nothing held on that path, which is the entire point
    of the shape.

    Taking them one at a time and keeping each while waiting for the next is
    what a caller must not do. A test asking for 4 would hold 1, 2 and 3 while
    it waited for the 4th, and two such tests can each end up holding part of
    what the other is waiting for: neither can finish, neither gives anything
    back, and both fail when their wait budgets run out. Two DOMAINS 4 launch
    tests in this repository can meet exactly that way under ctest -j.

    All-or-nothing trades that deadlock for a livelock window - two callers can
    take and release in step - which is bounded rather than permanent, and paid
    for twice over: each attempt gets a fresh randomly-started selector, and the
    caller of this function sleeps a jittered interval between attempts, so two
    callers of the same size do not stay in step.
    """
    selector = BandSelector(domains)
    managers, acquired = [], []
    try:
        for _ in range(count):
            manager = domain_coordinator.domain_id(selector)
            try:
                domain = manager.__enter__()
            except RuntimeError:
                # The band could not supply this one right now. Everything
                # already taken goes back before anything waits on it.
                _release(managers)
                return None, None
            except OSError as error:
                # socket() itself failing, which upstream creates outside its
                # own try and therefore lets escape as a bare traceback.
                _release(managers)
                raise LockPortsUnusable(
                    f'could not create the socket that holds a DDS domain: '
                    f'{error.strerror}. Raise the open file limit for the test runner. '
                    'This is the machine refusing the mechanism, not a fault in the '
                    'package under test.'
                ) from error
            managers.append(manager)
            acquired.append(domain)
    except BaseException:
        _release(managers)
        raise
    return managers, acquired


@contextlib.contextmanager
def hold_domains(count=1, domains=None, wait_timeout=None, announce=None):
    """Hold *count* distinct DDS domains for the duration of the context.

    Acquisition is all-or-nothing: while this waits it holds nothing, so a
    caller waiting for its set can never be the reason another caller cannot
    complete its own. See _try_take.

    The domains are released when the context exits, and by the kernel closing
    the sockets if the process dies instead.
    """
    if domains is None:
        domains = default_band()
    if count < 1:
        raise ValueError(f'a test needs at least one domain, asked for {count}')
    verify_band(domains)
    if wait_timeout is None:
        wait_timeout = DEFAULT_WAIT_TIMEOUT
    if announce is None:
        def announce(message):
            print(f'[medkit-domain] {message}', flush=True)

    deadline = time.monotonic() + wait_timeout
    waited_from = None
    while True:
        managers, acquired = _try_take(count, domains)
        if managers is not None:
            break
        refusal = diagnose_bind_refusal(domains)
        if refusal is not None:
            raise LockPortsUnusable(refusal)
        if waited_from is None:
            waited_from = time.monotonic()
            announce(
                f'could not take {count} of the {len(domains)} DDS domains in the band '
                f'at once, so this holds none of them and waits for the band to free up '
                f'(up to {max(0.0, deadline - waited_from):.0f}s). Holding a partial set '
                'while waiting is what would block another test.'
            )
        if time.monotonic() >= deadline:
            raise NoDomainAvailable(
                f'no free ROS_DOMAIN_ID after waiting '
                f'{time.monotonic() - waited_from:.0f}s: {count} of the {len(domains)} '
                'domains in the safe band were never free at the same moment, every '
                'attempt found one of them held by another test. Nothing may run without '
                'a domain, so this test was not started - running on the default domain 0 '
                'would make it see every node on the machine. Raise '
                'MEDKIT_TEST_DOMAIN_WAIT if the machine is simply slow, or lower the test '
                'parallelism.'
            )
        # Jittered: two callers that keep taking and releasing in lockstep would
        # be a livelock, and a fixed interval is what keeps them in lockstep.
        time.sleep(random.uniform(_RETRY_INTERVAL, _RETRY_INTERVAL * _RETRY_JITTER))
    try:
        yield acquired
    finally:
        _release(managers)


def _reclaim_segment(lock_path):
    """Remove a data segment and its lock file when no process holds the lock.

    Fast DDS takes the lock before it creates the segment. A free lock next to an
    existing segment therefore means its owner is gone. A free lock without a
    segment may belong to a participant that is creating it, so it stays. The lock
    is held across the removals and a missing lock file is never created. Returns
    True when the segment was removed. Raises OSError when a file cannot be
    checked or removed.
    """
    try:
        fd = os.open(lock_path, os.O_RDONLY)
    except FileNotFoundError:
        return False
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            return False
        # The name may have been removed and created again between the open and the lock.
        try:
            if os.stat(lock_path).st_ino != os.fstat(fd).st_ino:
                return False
        except FileNotFoundError:
            return False
        try:
            os.remove(lock_path[:-len('_el')])
        except FileNotFoundError:
            return False
        with contextlib.suppress(FileNotFoundError):
            os.remove(lock_path)
        return True
    finally:
        os.close(fd)


def _reclaim_unbuilt_port(path, now):
    """Remove a port file that has stayed unbuilt for UNBUILT_PORT_AGE_SEC.

    Fast DDS opens a port file and waits, with no timeout, until it has a size
    and starts with PORT_BUILT. A creator that died or ran out of space first
    leaves a file on which every later participant that tries this port number
    hangs in node creation. Fast DDS replaces a port unopened only when a dead
    owner left its lock file, so a file with a lock file next to it stays. Sweeps
    take a flock on the file, Fast DDS never does. Returns True when the file was
    removed. Raises OSError when it cannot be checked or removed.
    """
    if os.path.exists(path + '_el') or os.path.exists(path + '_sl'):
        return False
    try:
        fd = os.open(path, os.O_RDONLY)
    except FileNotFoundError:
        return False
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            return False
        status = os.fstat(fd)
        if now - status.st_mtime < UNBUILT_PORT_AGE_SEC:
            return False
        head = os.pread(fd, 4, 0)
        if len(head) == 4 and int.from_bytes(head, sys.byteorder) == PORT_BUILT:
            return False
        try:
            if os.stat(path).st_ino != status.st_ino:
                return False
            os.remove(path)
        except FileNotFoundError:
            return False
        return True
    finally:
        os.close(fd)


def reclaim_shared_memory(shm_dir=SHM_DIR):
    """Remove the Fast DDS data segments of participants that died, and unbuilt ports.

    A participant killed by a signal never frees its data segments. A port it
    built stays: Fast DDS replaces a dead owner's port itself, under its port
    mutex, when it opens that port number again. A port file left unbuilt goes,
    see _reclaim_unbuilt_port. A file that cannot be removed is skipped, and the
    first one is named on stderr. Returns (segments, ports) removed, or None
    when *shm_dir* cannot be listed.
    """
    try:
        names = os.listdir(shm_dir)
    except FileNotFoundError:
        return None
    except OSError as error:
        print(f'[medkit-domain] could not list {shm_dir} ({error.strerror}); no shared '
              'memory was reclaimed', file=sys.stderr, flush=True)
        return None
    now = time.time()
    segments = 0
    ports = 0
    failed = None
    for name in names:
        path = os.path.join(shm_dir, name)
        try:
            if SEGMENT_LOCK.match(name):
                segments += _reclaim_segment(path)
            elif PORT_FILE.match(name):
                ports += _reclaim_unbuilt_port(path, now)
        except OSError as error:
            if failed is None:
                failed = (error.filename or path, error.strerror)
    if failed is not None:
        print(f'[medkit-domain] could not reclaim {failed[0]} ({failed[1]}); the sweep '
              'skipped it', file=sys.stderr, flush=True)
    return segments, ports


def report_reclaimed_shared_memory(reclaimed):
    """Print one line to stderr when the cleanup after a test removed anything.

    Not stdout: a wrapped command's own output ends there, and callers parse it.
    """
    if not reclaimed or not any(reclaimed):
        return
    segments, ports = reclaimed
    line = ('[medkit-domain] reclaimed shared memory left by killed participants: '
            f'{segments} segment(s)')
    if ports:
        line += f', {ports} unbuilt port file(s)'
    print(line, file=sys.stderr, flush=True)


def _open_sweep_lock(path):
    """Open a lock file read-only, creating it readable for every user."""
    while True:
        try:
            return os.open(path, os.O_RDONLY)
        except FileNotFoundError:
            pass
        # O_CREAT only to create: on another user's file in a sticky directory it
        # fails under fs.protected_regular.
        try:
            fd = os.open(path, os.O_RDONLY | os.O_CREAT | os.O_EXCL, 0o644)
        except FileExistsError:
            continue
        os.fchmod(fd, 0o644)
        return fd


@contextlib.contextmanager
def _sweep_lock(operation, waiting):
    """Hold SHM_SWEEP_LOCK with *operation*, fcntl.LOCK_SH or fcntl.LOCK_EX.

    Prints *waiting* when another process holds the lock first. The kernel drops
    the lock when this process dies. A lock file that cannot be opened is reported
    and the body runs without the lock, so no sweep is skipped.
    """
    try:
        fd = _open_sweep_lock(SHM_SWEEP_LOCK)
    except OSError as error:
        print(f'[medkit-domain] could not open {SHM_SWEEP_LOCK} ({error.strerror}); '
              'the shared-memory sweep runs without its lock', file=sys.stderr, flush=True)
        yield
        return
    try:
        try:
            fcntl.flock(fd, operation | fcntl.LOCK_NB)
        except BlockingIOError:
            print(f'[medkit-domain] {waiting}', file=sys.stderr, flush=True)
            fcntl.flock(fd, operation)
        yield
    finally:
        os.close(fd)


@contextlib.contextmanager
def hold_mdns_port(env=None):
    """Hold MDNS_PORT_LOCK exclusively across the body when MDNS_EXCLUSIVE_ENV=1.

    Waits for the holder before it. The kernel drops the lock when this process
    dies. A lock file that cannot be opened is reported and the body runs without
    the lock. The variable is removed from *env*, so the command does not inherit it.
    """
    if env is None:
        env = os.environ
    if env.pop(MDNS_EXCLUSIVE_ENV, None) != '1':
        yield
        return
    try:
        fd = _open_sweep_lock(MDNS_PORT_LOCK)
    except OSError as error:
        print(f'[medkit-domain] could not open {MDNS_PORT_LOCK} ({error.strerror}); '
              'the test runs without the mDNS port lock', file=sys.stderr, flush=True)
        yield
        return
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('[medkit-domain] waiting for a test that holds UDP 5353 to end, '
                  'this test needs the port to itself', file=sys.stderr, flush=True)
            fcntl.flock(fd, fcntl.LOCK_EX)
        yield
    finally:
        os.close(fd)


@contextlib.contextmanager
def reclaim_shared_memory_after(env=None):
    """Run the body, then reclaim Fast DDS shared memory and report it.

    An ordinary sweep holds SHM_SWEEP_LOCK shared: sweeps run side by side, and
    wait while a test holds the lock exclusively. With SHM_EXCLUSIVE_ENV=1 this
    process holds the lock exclusively across the body and its own sweep, so no
    other sweep removes what the body leaves. It never asks for the lock twice,
    so its own sweep cannot wait for itself. The variable is removed from *env*,
    so the command does not inherit it.
    """
    if env is None:
        env = os.environ
    if env.pop(SHM_EXCLUSIVE_ENV, None) == '1':
        waiting = ('waiting for running shared-memory sweeps to end, this test needs the '
                   'shared memory to itself')
        with _sweep_lock(fcntl.LOCK_EX, waiting):
            try:
                yield
            finally:
                report_reclaimed_shared_memory(reclaim_shared_memory())
        return
    try:
        yield
    finally:
        waiting = 'a test holds the shared memory to itself, the sweep waits until it ends'
        with _sweep_lock(fcntl.LOCK_SH, waiting):
            report_reclaimed_shared_memory(reclaim_shared_memory())


def apply_to_environ(domains, env=None):
    """Publish the held domains the way every test reads them.

    Also keeps the test's DDS discovery on this host. The held domain keeps the
    tests apart from each other, not from other ROS processes on the network: a
    robot stack in another container on the same bridge, or on the same LAN,
    that uses the domain would otherwise answer the test's services and see its
    nodes. Humble reads ROS_LOCALHOST_ONLY; later distros read
    ROS_AUTOMATIC_DISCOVERY_RANGE and warn about the older variable. An
    inherited ROS_STATIC_PEERS is removed. A remote host that lists this host in
    its own ROS_STATIC_PEERS can still reach the tests.

    Sets PYTHONUNBUFFERED=1 too, unless the caller set it, so both runners do.
    """
    if env is None:
        env = os.environ
    env['ROS_DOMAIN_ID'] = str(domains[0])
    if env.get('ROS_DISTRO') == 'humble':
        env['ROS_LOCALHOST_ONLY'] = '1'
        # lo has no multicast, so CycloneDDS gives each participant an index
        # and refuses a participant past MaxAutoParticipantIndex (default 9).
        uri = env.get('CYCLONEDDS_URI', '')
        if CYCLONEDDS_PARTICIPANT_INDEX not in uri:
            parts = [uri, CYCLONEDDS_PARTICIPANT_INDEX] if uri else [CYCLONEDDS_PARTICIPANT_INDEX]
            env['CYCLONEDDS_URI'] = ','.join(parts)
    else:
        env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        # LOCALHOST still contacts every static peer, so an inherited list would leave the host.
        env.pop('ROS_STATIC_PEERS', None)
    if len(domains) > 1:
        env[SECONDARY_ENV] = ','.join(str(domain) for domain in domains[1:])
    else:
        env.pop(SECONDARY_ENV, None)
    # Python buffers stdout to a pipe. ctest ends a test that overruns its
    # TIMEOUT with SIGKILL, which loses whatever the buffer held, so the log of
    # a timed-out launch test stopped before its last lines. Every Python
    # process the test starts inherits this. An explicit setting from the
    # caller is kept.
    env.setdefault('PYTHONUNBUFFERED', '1')
    # The count is an instruction to this wrapper, not to anything it starts.
    # Left in place, a test that runs a wrapped command of its own would inherit
    # its parent's request and ask for that many domains again.
    env.pop(DOMAIN_COUNT_ENV, None)


def requested_domain_count(env=None):
    """Return how many domains the caller's environment asks for."""
    if env is None:
        env = os.environ
    raw = env.get(DOMAIN_COUNT_ENV, '1')
    try:
        count = int(raw)
    except ValueError:
        raise SystemExit(
            f'{DOMAIN_COUNT_ENV}={raw!r} is not a number. It is set by the CMake '
            'helpers in ROS2MedkitTestDomain.cmake and must be a count of domains.'
        )
    if count < 1:
        raise SystemExit(
            f'{DOMAIN_COUNT_ENV}={count} reached a test that goes through the domain '
            'wrapper. A test needs at least one domain, or it must not be wrapped at '
            'all - medkit_test_needs_no_domain() is how a test says it needs none.'
        )
    return count
