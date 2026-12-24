"""Contract checks without any movement, for a real robot or the simulator.

    python3 tests/ui_api/check_robot.py http://ROBOT

Reads, then sends only requests that the API refuses before the state machine.
Standard library only.
"""
import sys
import unittest

from simulator_case import call

BASE = None

STATES = {"check", "wait_working", "create_field", "starting", "resume", "working",
          "physical_blocage", "calibrate", "actuator_screening", "error"}
CONTROLS = {"joystick", "fieldButton", "startButton", "continueButton", "stopButton",
            "wheelButton", "audit", "slider", "removeFieldButton", "physicalBlocage"}


class RobotContract(unittest.TestCase):

    def get(self, path):
        status, data = call(BASE, "GET", "/api/v1" + path)
        self.assertEqual(status, 200, data)
        return data

    def setUp(self):
        self.before = self.get("/state")

    def tearDown(self):
        self.assertEqual(self.get("/state")["state"], self.before["state"])

    def test_state(self):
        state = self.before
        self.assertEqual(state["api"], "v1")
        self.assertIn(state["state"], STATES)
        if state["controls"] is not None:
            self.assertEqual(set(state["controls"]), CONTROLS)
        if state["state"] == "check":
            self.assertTrue(state["checklist"]["strategies"], "no .conf file in yolo/")
        self.assertIn(state["language"], ("fr", "en", "nl", "de"))

    def test_languages(self):
        language = self.get("/languages")["current"]
        self.assertGreater(len(self.get("/languages/" + language)["texts"]), 100)

    def test_fields(self):
        data = self.get("/fields")
        names = [field["name"] for field in data["fields"]]
        if data["current"] is not None:
            self.assertIn(data["current"], names)
        for field in data["fields"]:
            self.assertGreaterEqual(len(field["points"]), 3, field["name"])

    def test_track(self):
        self.assertEqual(set(self.get("/track")), {"track", "previous", "instructions"})

    def test_settings(self):
        items = [item for group in self.get("/settings")["groups"] for item in group["items"]]
        self.assertEqual(len(items), 12)
        for item in items:
            self.assertIn("value", item)

    def test_pages(self):
        for path in ("/ui/", "/ui/settings.html", "/ui/js/main.js", "/static/css/style.css"):
            self.assertEqual(call(BASE, "GET", path)[0], 200, path)

    def test_refusals(self):
        for path in ("/commands/start", "/commands/continue", "/commands/stop", "/fields/draft",
                     "/system/restart-app", "/checklist/validate"):
            self.assertEqual(call(BASE, "GET", "/api/v1" + path)[0], 405, path)
        for path in ("/commands/start", "/commands/continue", "/fields/draft",
                     "/system/restart-app", "/checklist/validate"):
            self.assertEqual(call(BASE, "POST", "/api/v1" + path, raw=b"x")[0], 415, path)
        status, _ = call(BASE, "PUT", "/api/v1/fields/current", {"name": "\u0000 not a zone"})
        self.assertEqual(status, 404)
        self.assertEqual(call(BASE, "PATCH", "/api/v1/settings", {"unknown": 1})[0], 400)

    def test_no_cors(self):
        call(BASE, "GET", "/api/v1/state", headers={"Origin": "http://other.example"})
        self.assertIsNone(call.headers.get("Access-Control-Allow-Origin"))


if __name__ == "__main__":
    if len(sys.argv) < 2 or not sys.argv[1].startswith("http"):
        sys.exit(__doc__)
    BASE = sys.argv.pop(1).rstrip("/")
    unittest.main()
