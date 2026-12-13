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

"""A TCP proxy between the fault manager and PostgreSQL that cuts or holds one of its messages."""

import socket
import threading

# The simple-query message libpq sends for a COMMIT: type, length, text.
COMMIT = b'Q\x00\x00\x00\x0bCOMMIT\x00'

# Where an armed proxy cuts, relative to the COMMIT of the transaction that sent the mark.
CUT_BEFORE_COMMIT = 'before_commit'      # the server never sees the COMMIT
CUT_COMMIT_REPLY = 'commit_reply'        # the server commits, its reply never reaches the client
CUT_NEXT_STATEMENT = 'next_statement'    # the client gets the reply; its next message is cut
# The COMMIT is held and the client's connection closed; the server's stays open, so the server
# still runs the transaction until release_held_commit().
CUT_HOLD_COMMIT = 'hold_commit'
# Relative to the first client message after the mark that holds the `at` text of arm().
CUT_AT_STATEMENT = 'at_statement'        # the server never sees that message
HOLD_AT_STATEMENT = 'hold_statement'     # that message waits until release(), then goes on


class CommitCutProxy:
    """
    Forward connections to a server; once armed, cut at one commit, or cut or hold one message.

    The commit is the one of the next transaction whose client data holds the mark. A tuple
    mark matches client data that holds every part of it.

    A cut closes every connection and refuses new ones until accept_connections(), or, armed with
    keep_accepting, closes only the connection it cut. A held COMMIT closes only the client's
    connection and keeps accepting new ones. The client
    side is synchronous: it sends the COMMIT only after the reply to its last statement, so the
    first server data after the COMMIT is the reply to it.
    """

    def __init__(self, target_host, target_port):
        self._target = (target_host, target_port)
        self._lock = threading.Lock()
        self._listener = None
        self._sockets = []
        self._mark = None
        self._cut_at = None
        self._at = None
        self._unless = None
        self._keep_accepting = False
        self._stage = None
        self.cut = threading.Event()
        self.held = threading.Event()
        self._release = threading.Event()
        self._held_commit = None
        # The client port the server sees for the connection of the held COMMIT.
        self.held_commit_port = None
        probe = socket.socket()
        probe.bind(('127.0.0.1', 0))
        self.port = probe.getsockname()[1]
        probe.close()

    def arm(self, mark, cut_at, at=None, unless=None, keep_accepting=False):
        """Arm one cut or hold. A message with `unless` before `at` waits for the mark again."""
        with self._lock:
            self._mark = mark
            self._cut_at = cut_at
            self._at = at
            self._unless = unless
            self._keep_accepting = keep_accepting
            self._stage = 'mark'
            self.cut.clear()
            self.held.clear()
            self._release.clear()

    def release(self):
        """Forward the held message."""
        self._release.set()

    def release_held_commit(self):
        """Send the held COMMIT to the server; return False when its connection is closed."""
        with self._lock:
            held, self._held_commit = self._held_commit, None
        upstream, commit = held
        try:
            upstream.sendall(commit)
        except OSError:
            return False
        return True

    def accept_connections(self):
        listener = socket.socket()
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(('127.0.0.1', self.port))
        listener.listen()
        with self._lock:
            self._listener = listener
        threading.Thread(target=self._accept, args=(listener,), daemon=True).start()

    def refuse_connections(self):
        with self._lock:
            listener, self._listener = self._listener, None
            sockets, self._sockets = self._sockets, []
        if listener is not None:
            # A shutdown wakes the thread blocked in accept(); a close alone keeps listening.
            try:
                listener.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            listener.close()
        for sock in sockets:
            for call in (lambda s=sock: s.shutdown(socket.SHUT_RDWR), sock.close):
                try:
                    call()
                except OSError:
                    pass

    def _accept(self, listener):
        while True:
            try:
                client, _ = listener.accept()
                upstream = socket.create_connection(self._target)
            except OSError:
                return
            with self._lock:
                self._sockets += [client, upstream]
            threading.Thread(target=self._pipe, args=(client, upstream, True), daemon=True).start()
            threading.Thread(target=self._pipe, args=(upstream, client, False),
                             daemon=True).start()

    def _client_action(self, data):
        """Advance the armed stages on client data; return the action of this data, or None."""
        with self._lock:
            marks = self._mark if isinstance(self._mark, tuple) else (self._mark,)
            if self._stage == 'mark' and all(mark in data for mark in marks):
                at_statement = self._cut_at in (CUT_AT_STATEMENT, HOLD_AT_STATEMENT)
                self._stage = 'statement' if at_statement else 'commit'
            elif self._stage == 'statement' and self._unless is not None and self._unless in data:
                self._stage = 'mark'
            elif self._stage == 'statement' and self._at in data:
                self._stage = None
                if self._cut_at == HOLD_AT_STATEMENT:
                    return 'hold'
                return 'cut_one' if self._keep_accepting else 'cut'
            elif self._stage == 'commit' and COMMIT in data:
                if self._cut_at == CUT_BEFORE_COMMIT:
                    self._stage = None
                    return 'cut'
                if self._cut_at == CUT_HOLD_COMMIT:
                    self._stage = None
                    return 'hold_commit'
                # Set before the COMMIT is forwarded, so its reply finds it.
                self._stage = 'reply' if self._cut_at == CUT_COMMIT_REPLY else 'next'
            elif self._stage == 'next':
                self._stage = None
                return 'cut'
        return None

    def _server_cuts(self):
        """Return True when this server data is the reply to a COMMIT that must be cut."""
        with self._lock:
            if self._stage == 'reply':
                self._stage = None
                return True
        return False

    def _pipe(self, source, sink, from_client):
        try:
            while True:
                data = source.recv(65536)
                if not data:
                    break
                if from_client:
                    action = self._client_action(data)
                else:
                    action = 'cut' if self._server_cuts() else None
                if action == 'cut_one':
                    self.cut.set()
                    break
                if action == 'cut':
                    # Set first: the client sees the close only after it.
                    self.cut.set()
                    self.refuse_connections()
                    return
                if action == 'hold':
                    self.held.set()
                    self._release.wait()
                if action == 'hold_commit':
                    with self._lock:
                        self._held_commit = (sink, data)
                        self.held_commit_port = sink.getsockname()[1]
                    # Set first: the client sees the close only after it.
                    self.cut.set()
                    for call in (lambda: source.shutdown(socket.SHUT_RDWR), source.close):
                        try:
                            call()
                        except OSError:
                            pass
                    return
                sink.sendall(data)
        except OSError:
            pass
        for sock in (source, sink):
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
