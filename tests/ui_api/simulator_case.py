"""Starts a fast simulator and talks to it with the standard library."""
import json
import os
import socket
import subprocess
import sys
import time
import unittest
import urllib.error
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
UI = os.path.join(ROOT, "uiWebRobot")
SPEED = 10


def call(base, method, path, body=None, headers=None, raw=None):
    """Returns (status, JSON or text)."""
    request = urllib.request.Request(base + path, method=method)
    if body is not None:
        request.data = json.dumps(body).encode()
        request.add_header("Content-Type", "application/json")
    if raw is not None:
        request.data = raw
    for name, value in (headers or {}).items():
        request.add_header(name, value)
    try:
        response = urllib.request.urlopen(request, timeout=20)
    except urllib.error.HTTPError as error:
        response = error
    with response:
        content = response.read().decode("utf-8")
        response_headers = response.headers
        status = response.getcode()
    try:
        content = json.loads(content)
    except ValueError:
        pass
    call.headers = response_headers
    return status, content


class SimulatorCase(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        cls.base = "http://127.0.0.1:{}".format(port)
        cls.server = subprocess.Popen(
            [sys.executable, "-m", "simulator", "--port", str(port), "--speed", str(SPEED),
             "--allow-origin", "http://allowed.example"], cwd=UI,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(100):
            try:
                call(cls.base, "GET", "/sim/state")
                return
            except OSError:
                time.sleep(0.1)
        raise RuntimeError("the simulator does not start")

    @classmethod
    def tearDownClass(cls):
        cls.server.terminate()
        cls.server.wait()

    def setUp(self):
        call(self.base, "POST", "/sim/reset", {})

    def api(self, method, path, body=None):
        if body is None and method != "GET":
            body = {}
        return call(self.base, method, "/api/v1" + path, body)

    def ok(self, method, path, body=None):
        status, data = self.api(method, path, body)
        self.assertLess(status, 300, data)
        return data

    def refused(self, status, code, method, path, body=None):
        answer, data = self.api(method, path, body)
        self.assertEqual((answer, data["error"]["code"]), (status, code))

    def state(self):
        return self.ok("GET", "/state")

    def world(self):
        return call(self.base, "GET", "/sim/state")[1]

    def fault(self, name, active=True):
        call(self.base, "POST", "/sim/faults", {"name": name, "active": active})

    def wait(self, condition, seconds=10):
        end = time.time() + seconds
        while time.time() < end:
            if condition():
                return
            time.sleep(0.03)
        self.fail("still waiting, state: {}".format(self.state()))

    def wait_state(self, name, seconds=10):
        self.wait(lambda: self.state()["state"] == name and self.state()["busy"] is None, seconds)

    def pass_checklist(self):
        self.ok("POST", "/checklist/validate", {"strategy": "Demo"})
        self.wait_state("wait_working")

    def start_work(self):
        self.pass_checklist()
        self.ok("POST", "/commands/start")
        self.wait(lambda: self.state()["work_ready"])
