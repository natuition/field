"""The real application.py and its real states, on fake hardware: see run.sh.

The simulator of uiWebRobot/simulator copies the states by hand: it cannot find their bugs.
Never run this on a robot.
"""
import ast
import itertools
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

import requests
import socketio

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
FAKE = os.path.join(HERE, "fake")
BASE = "http://127.0.0.1"
ZONE = "48.0 2.0\n48.0005 2.0\n48.0005 2.0005\n48.0 2.0005\n"


class RobotCase(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="robot-")
        self.addCleanup(shutil.rmtree, self.dir)
        for name in ("uiWebRobot", "shared_class", "config"):
            shutil.copytree(os.path.join(ROOT, name), self.path(name))
        for name in ("navigation.py", "utility.py", "notification.py", "safe_import_of_config.py"):
            shutil.copy(os.path.join(ROOT, name), self.dir)
        for name in ("fields", "yolo", "deployement", "configBackup"):
            os.mkdir(self.path(name))
        for name in ("adapters.py", "main.py"):
            shutil.copy(os.path.join(FAKE, name), self.dir)
        shutil.copy(os.path.join(FAKE, "cameraCalibration.py"), self.path("deployement"))
        shutil.copy(os.path.join(FAKE, "run.py"), self.path("uiWebRobot"))
        self.write("serveurCamLive.py", "import time\ntime.sleep(3600)\n")
        self.write("yolo/Demo.conf", "EXTRACTION_Z = 42 # comment\n")
        for name in ("one", "two"):
            self.write("fields/{}.txt".format(name), ZONE)
        os.symlink("fields/one.txt", self.path("field.txt"))
        for name in ("actions", "faults"):
            self.write(name, "")
        self.output = open(self.path("output"), "w")
        self.addCleanup(self.output.close)
        self.robot = subprocess.Popen(
            [sys.executable, "run.py"], cwd=self.path("uiWebRobot"), stdout=self.output,
            stderr=subprocess.STDOUT, env=dict(os.environ, FAKE_DIR=self.dir, PYTHONUNBUFFERED="1"))
        self.addCleanup(self.kill)
        self.socket = None
        self.wait_state("check")

    def kill(self):
        if self.socket is not None:
            self.socket.disconnect()
        self.robot.kill()
        self.robot.wait()
        subprocess.call(["pkill", "-9", "-f", "main.py|serveurCamLive.py"])

    def path(self, name):
        return os.path.join(self.dir, name)

    def write(self, name, text):
        with open(self.path(name), "w") as file:
            file.write(text)

    def read(self, name):
        with open(self.path(name)) as file:
            return file.read()

    def actions(self):
        return self.read("actions").splitlines()

    # Talking to the robot, as the page does

    def call(self, method, path, status=None, body=None):
        response = requests.request(method, BASE + "/api/v1" + path, timeout=20,
                                    json=None if method == "GET" else body or {})
        if status is not None:
            self.assertEqual(response.status_code, status, "{} {}: {}".format(method, path, response.text))
        return response.json()

    def state(self):
        return self.call("GET", "/state")

    def explain(self, wanted):
        log = self.path("uiWebRobot/logs")
        last = max((os.path.join(log, name) for name in os.listdir(log)), key=os.path.getmtime)
        with open(last) as file:
            return "expected {}\n{}\n{}".format(wanted, file.read()[-2500:], self.read("output")[-1500:])

    def wait_state(self, name, check=lambda state: True, seconds=25):
        end = time.time() + seconds
        state = {}
        while time.time() < end:
            try:
                state = self.state()
            except requests.ConnectionError:
                state = {}
                self.assertIsNone(self.robot.poll(), self.read("output")[-3000:])
            if state.get("state") == name and state["busy"] is None and check(state):
                return state
            if state.get("state") == "error" and name != "error":
                break
            time.sleep(0.05)
        self.fail(self.explain("{}, got {}".format(name, state)))

    def legacy(self, **data):
        """What the calibration and actuator pages still send."""
        self.connect().emit("data", data, namespace="/server")

    def connect(self):
        if self.socket is None:
            self.socket = socketio.Client()
            self.socket.connect(BASE, namespaces=["/server", "/api/v1"])
            time.sleep(0.3)
        return self.socket

    def wait_action(self, text, count=1, seconds=10):
        end = time.time() + seconds
        while time.time() < end:
            if sum(text in line for line in self.actions()) >= count:
                return
            time.sleep(0.05)
        self.fail("{} x{} not in {}".format(text, count, self.actions()[-20:]))

    # Whole tasks, from the waiting state and back to it

    def open_main(self):
        self.call("POST", "/checklist/validate", 202, {"strategy": "Demo"})
        self.wait_state("wait_working")

    def create_zone(self):
        self.call("POST", "/fields/draft", 202, {"length": 30})
        self.wait_state("create_field", lambda state: state["controls"]["stopButton"] is True)
        time.sleep(1.2)
        self.call("POST", "/commands/stop", 202)
        self.wait_state("create_field", lambda state: state["controls"]["fieldButton"] == "validate")
        self.call("PATCH", "/fields/draft", 200, {"length": 40})
        name = self.call("POST", "/fields/draft/validate", 201, {"length": 40, "name": "Été/1"})["name"]
        fields = self.call("GET", "/fields")
        self.assertEqual(fields["current"], name)
        self.wait_state("wait_working")

    def work(self, command="start"):
        self.call("POST", "/commands/" + command, 202)
        self.wait_state("working", lambda state: state["work_ready"])
        self.call("POST", "/commands/stop", 202)
        self.wait_state("wait_working")

    def resume(self):
        if self.state()["controls"]["continueButton"] is not True:
            # On purpose after a new zone: there is no work to go on with
            self.call("POST", "/commands/continue", 409)
            self.work()
        self.work("continue")

    def open_legacy(self, page, state):
        response = requests.get(BASE + page, timeout=20)
        self.assertEqual((response.status_code, response.url), (200, BASE + page), self.explain(page))
        self.wait_state(state)

    def calibrate(self):
        self.open_legacy("/calibrate", "calibrate")
        self.legacy(type="calibration_cancel")
        self.wait_state("wait_working")

    def screen_actuators(self):
        self.open_legacy("/actuator_screening", "actuator_screening")
        # Each message has its own thread on the robot: wait for its effect before the next one
        moved = sum("cork moved" in line for line in self.actions())
        self.legacy(type="actuator_screening_start")
        self.wait_action("cork moved", moved + 1)
        self.legacy(type="actuator_screening_pause")
        time.sleep(1)
        self.legacy(type="actuator_screening_stop")
        self.wait_state("wait_working")

    def use_waiting_page(self):
        """Everything that does not leave the waiting state."""
        for released, action in ((True, "wheels released"), (False, "wheels tightened")):
            count = sum(action in line for line in self.actions())
            self.call("PUT", "/wheels", 200, {"released": released})
            self.wait_action(action, count + 1)
        self.assertEqual(self.call("PUT", "/fields/current", 200, {"name": "two"})["current"], "two")
        self.assertTrue(self.state()["settings_available"])
        self.call("PATCH", "/settings", 200, {"zig_zag": False})
        self.assertEqual(requests.get(BASE + "/map", timeout=20).url, BASE + "/map")
        forward = self.actions().count("wheels forward")
        for sequence in range(4):
            self.connect().emit("joystick", {"x": 0, "y": 80, "seq": time.time() * 1000}, namespace="/api/v1")
            time.sleep(0.1)
        self.wait_action("wheels forward", forward + 1)
        self.connect().emit("joystick", {"x": 0, "y": 0, "seq": time.time() * 1000}, namespace="/api/v1")
        time.sleep(0.4)
        self.assertEqual([a for a in self.actions() if a.startswith("wheels ")][-1], "wheels stopped")
        self.wait_state("wait_working", lambda state: (state["telemetry"]["gps"] or {}).get("age", 9) < 2)


class SequenceTest(RobotCase):

    def test_every_action_after_every_other(self):
        """A state that comes back from another one must still open all the others."""
        self.open_main()
        tasks = [self.create_zone, self.work, self.resume, self.calibrate, self.screen_actuators, self.use_waiting_page]
        for first, second in itertools.product(tasks, repeat=2):
            with self.subTest(first=first.__name__, second=second.__name__):
                first()
                second()
            # The next pairs would fail for the same reason
            if self.state()["state"] != "wait_working":
                self.fail(self.explain("the rest of the sequence"))


class ZoneTest(RobotCase):

    def test_wheels(self):
        self.open_main()
        start = len(self.actions())
        self.create_zone()
        moves = [line for line in self.actions()[start:] if line.startswith(("wheels", "steering"))]
        self.assertEqual(moves, ["wheels forward", "wheels stopped", "wheels backward", "wheels stopped",
                                 "steering -11.0", "wheels forward", "wheels stopped", "steering 0.0"])
        self.assertEqual(len(self.read("fields/%C3%89t%C3%A9%2F1.txt").splitlines()), 4)

    def test_same_name_and_removal(self):
        self.open_main()
        self.create_zone()
        self.create_zone()
        names = [field["name"] for field in self.call("GET", "/fields")["fields"]]
        self.assertEqual(len(names), 4)
        for name in names:
            self.call("DELETE", "/fields?name=" + requests.utils.quote(name, safe=""), 200)
        self.assertEqual(self.call("GET", "/fields"), {"current": None, "fields": []})
        self.assertEqual(self.call("POST", "/commands/start", 409)["error"]["code"], "no_field")
        self.create_zone()

    def test_too_small(self):
        self.open_main()
        self.write("faults", "blocked")
        self.call("POST", "/fields/draft", 202, {"length": 30})
        self.wait_state("create_field", lambda state: state["controls"]["stopButton"] is True)
        self.call("POST", "/commands/stop", 202)
        self.wait_state("create_field", lambda state: state["controls"]["fieldButton"] == "validate")
        self.call("POST", "/fields/draft/validate", 422, {"length": 30, "name": "small"})
        self.wait_state("wait_working")
        self.write("faults", "")
        self.create_zone()


class WorkTest(RobotCase):

    def test_telemetry(self):
        self.open_main()
        self.assertIn("EXTRACTION_Z = 42", self.read("config/config.py"))
        self.call("POST", "/commands/start", 202)
        state = self.wait_state("working", lambda state: state["work_ready"] and state["telemetry"]["gps"])
        self.assertIsNone(state["controls"]["startButton"])
        self.wait_state("working", lambda state: (state["telemetry"]["voltage"] or {}).get("status") == "ok")
        time.sleep(1)
        self.assertGreater(len(self.call("GET", "/track")["track"]), 1)
        self.assertEqual(requests.get(BASE + "/analyse_data_vesc", timeout=20).url, BASE + "/analyse_data_vesc")
        self.call("POST", "/commands/stop", 202)
        self.wait_state("wait_working")
        self.resume()
        started = [line for line in self.actions() if line.startswith("main started")]
        self.assertEqual(started, ["main started, continue=False", "main started, continue=True"])

    def test_physical_blocage(self):
        """The robot backs off by itself, then goes on working."""
        self.open_main()
        self.call("POST", "/commands/start", 202)
        self.wait_state("working", lambda state: state["work_ready"])
        self.write("faults", "blocked")
        self.wait_state("physical_blocage", seconds=60)
        self.write("faults", "")
        self.wait_state("working", lambda state: state["work_ready"], seconds=60)
        self.assertIn("wheels backward", self.actions())
        self.call("POST", "/commands/stop", 202)
        self.wait_state("wait_working")
        self.create_zone()


class LegacyPagesTest(RobotCase):

    def test_whole_calibration(self):
        self.open_main()
        self.open_legacy("/calibrate", "calibrate")
        self.legacy(type="calibration_detect")
        time.sleep(1)
        self.assertEqual(self.read("deployement/target_detection.jpg"), "photo")
        self.legacy(type="calibration_move")
        self.wait_action("cork moved X=1 Y=1")
        time.sleep(0.3)
        self.open_legacy("/calibrate", "calibrate")
        self.legacy(type="step_axis_xy", axis="x", value=2)
        self.wait_action("cork moved X=2 Y=0")
        self.legacy(type="run_move_to_target")
        self.wait_action("cork moved", 3)
        self.legacy(type="calibration_validate")
        self.wait_state("calibrate")
        self.legacy(type="calibration_cancel")
        self.wait_state("wait_working")
        self.assertRegex(self.read("config/config.py"), r"(?m)^CORK_TO_CAMERA_DISTANCE_X = -?\d")

    def test_failure_shows_the_reason(self):
        for page in ("/calibrate", "/actuator_screening"):
            with self.subTest(page=page):
                if page != "/calibrate":
                    self.doCleanups()
                    self.setUp()
                self.open_main()
                self.write("faults", "cork")
                self.assertEqual(requests.get(BASE + page, timeout=20).url, BASE + "/")
                self.assertIn("Couldn't calibrate X axis", self.wait_state("error")["error"]["reason"])
        self.call("POST", "/system/restart-app", 202)
        self.wait_action("restart UI")


class WaitingTest(RobotCase):

    def test_lost_phone_stops_the_wheels(self):
        self.open_main()
        self.connect().emit("joystick", {"x": 0, "y": 90, "seq": 1}, namespace="/api/v1")
        self.wait_action("wheels forward")
        self.socket.disconnect()
        self.socket = None
        self.wait_action("wheels stopped", self.actions().count("wheels stopped") + 1, seconds=5)

    def test_bumper(self):
        self.open_main()
        self.wait_state("wait_working", lambda state: (state["telemetry"]["voltage"] or {}).get("status") == "ok")
        self.write("faults", "bumper")
        self.wait_state("wait_working", lambda state: (state["telemetry"]["voltage"] or {}).get("status") == "bumper")

    def test_without_rtk(self):
        self.write("faults", "no_rtk")
        self.open_main()
        self.wait_state("wait_working", lambda state: (state["telemetry"]["gps"] or {}).get("quality") == 1)
        self.create_zone()

    def test_settings(self):
        self.open_main()
        items = [item for group in self.call("GET", "/settings")["groups"] for item in group["items"]]
        changes = {}
        for item in items:
            if item["type"] == "checkbox":
                changes[item["id"]] = not item["value"]
            elif item["type"] == "slider":
                changes[item["id"]] = item["max"] if item["value"] != item["max"] else item["min"]
        changes["language"] = "de"
        self.call("PATCH", "/settings", 200, changes)
        after = {item["id"]: item["value"] for group in self.call("GET", "/settings")["groups"]
                 for item in group["items"]}
        self.assertEqual({key: after[key] for key in changes}, changes)
        self.assertEqual(self.state()["language"], "de")
        subprocess.check_call([sys.executable, "-c", "import config.config"], cwd=self.dir)

    def test_pages(self):
        for path in ("/", "/settings.html", "/js/main.js", "/js/socket.io.min.js", "/ui/", "/static/logo.png"):
            self.assertEqual(requests.get(BASE + path, timeout=20).status_code, 200, path)
        self.assertEqual(requests.get(BASE + "/nothing", timeout=20).status_code, 404)
        self.wait_state("check")


class FakeHardwareTest(unittest.TestCase):

    def test_same_methods_as_the_real_adapters(self):
        def classes(path):
            with open(path) as file:
                return {node.name: {f.name: f.args for f in node.body if isinstance(f, ast.FunctionDef)}
                        for node in ast.parse(file.read()).body if isinstance(node, ast.ClassDef)}
        real = classes(os.path.join(ROOT, "adapters.py"))
        fake = classes(os.path.join(FAKE, "adapters.py"))
        for name in ("SmoothieAdapter", "VescAdapterV4", "GPSUbloxAdapter", "GPSUbloxAdapterWithoutThread"):
            for method, args in fake[name].items():
                if method.startswith("_") and method != "__init__":
                    continue
                self.assertIn(method, real[name], name)
                wanted, given = real[name][method], args
                names = [a.arg for a in given.args]
                self.assertEqual([a.arg for a in wanted.args][:len(names)], names, method)
                self.assertGreaterEqual(len(names), len(wanted.args) - len(wanted.defaults), method)
                self.assertEqual([a.arg for a in wanted.kwonlyargs], [a.arg for a in given.kwonlyargs], method)


if __name__ == "__main__":
    unittest.main()
