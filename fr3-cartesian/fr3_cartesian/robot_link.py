"""Loopback-only JSON bridge between FR3 Studio and camera tools.

The HTTP listener binds to 127.0.0.1 on an ephemeral port; a private local
descriptor advertises its port and per-run capability token. GET serves a
cached UI-thread snapshot. Move requests are emitted back to the Qt thread so
only MainWindow can validate and dispatch robot commands.
"""
from __future__ import annotations

from concurrent.futures import Future
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import threading
import uuid

from PySide6.QtCore import QObject, Signal


def link_descriptor_path():
    data_home = Path(os.environ.get('XDG_DATA_HOME', Path.home()/'.local/share'))
    return data_home/'pickplace-workbench/fr3-studio-link.json'


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class RobotLinkServer(QObject):
    move_requested = Signal(object, object)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.token = uuid.uuid4().hex
        self._snapshot = {'protocol': 1, 'available': False}
        self._lock = threading.Lock()
        self._server = None
        self._thread = None
        self.descriptor = link_descriptor_path()
        self.port = 0
        self._start()

    def _start(self):
        owner = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def log_message(self, *_args):
                return

            def respond(self, code, payload):
                body = json.dumps(payload, separators=(',', ':'), allow_nan=False).encode()
                self.send_response(code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path != '/v1/state':
                    self.respond(404, {'error': 'unknown endpoint'})
                    return
                with owner._lock:
                    snapshot = dict(owner._snapshot)
                snapshot.update(protocol=1, token=owner.token, port=owner.port)
                self.respond(200, snapshot)

            def do_POST(self):
                if self.path not in ('/v1/relative-move', '/v1/plane-move', '/v1/pose-move',
                                     '/v1/blended-route', '/v1/lua-preload', '/v1/lua-sequence', '/v1/lua-heartbeat', '/v1/lua-begin', '/v1/lua-phase', '/v1/lua-end', '/v1/stop'):
                    self.respond(404, {'error': 'unknown endpoint'})
                    return
                try:
                    length = int(self.headers.get('Content-Length', '0'))
                    if length <= 0 or length > 32768:
                        raise ValueError('invalid request size')
                    request = json.loads(self.rfile.read(length))
                    if not isinstance(request, dict) or request.get('token') != owner.token:
                        self.respond(403, {'accepted': False, 'error': 'invalid local session token'})
                        return
                    future = Future()
                    if self.path.startswith('/v1/lua-'):
                        request['action'] = self.path.removeprefix('/v1/')
                    if self.path == '/v1/stop':
                        request['action'] = 'stop'
                    owner.move_requested.emit(request, future)
                    result = future.result(timeout=3.0)
                    self.respond(200 if result.get('accepted') else 409, result)
                except Exception as exc:
                    self.respond(400, {'accepted': False, 'error': str(exc)})

        self._server = _Server(('127.0.0.1', 0), Handler)
        self.port = int(self._server.server_address[1])
        self._thread = threading.Thread(target=self._server.serve_forever,
                                        name='fr3-loopback-link', daemon=True)
        self._thread.start()
        self.descriptor.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.descriptor.with_suffix('.tmp')
        temporary.write_text(json.dumps({'host': '127.0.0.1', 'port': self.port,
                                         'token': self.token, 'pid': os.getpid()}))
        try:
            temporary.chmod(0o600)
        except OSError:
            pass
        temporary.replace(self.descriptor)

    def publish(self, snapshot):
        # Snapshot contains only finite, JSON-safe primitives. Copy at update so
        # robot/UI objects are never shared with the request-handling thread.
        payload = json.loads(json.dumps(snapshot, allow_nan=False))
        with self._lock:
            self._snapshot = payload

    def close(self):
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        try:
            data = json.loads(self.descriptor.read_text())
            if data.get('token') == self.token:
                self.descriptor.unlink(missing_ok=True)
        except (OSError, ValueError):
            pass
