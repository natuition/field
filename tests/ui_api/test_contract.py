"""HTTP contract and transitions, on the simulator.

    python -m unittest discover -s tests/ui_api
"""
import time
import unittest

from simulator_case import SimulatorCase, call


class ReadingTest(SimulatorCase):

    def test_check_state(self):
        state = self.state()
        self.assertEqual(state["state"], "check")
        self.assertIsNone(state["controls"])
        self.assertEqual(state["checklist"], {"strategies": ["Demo"], "prechecked": False})
        self.assertEqual(state["serial_number"], "SIMU")

    def test_languages(self):
        languages = self.ok("GET", "/languages")
        self.assertEqual(languages["languages"], ["fr", "en", "nl", "de"])
        for language in languages["languages"]:
            texts = self.ok("GET", "/languages/" + language)["texts"]
            self.assertIn("Start", texts)
        self.refused(404, "unknown_language", "GET", "/languages/xx")

    def test_fields(self):
        data = self.ok("GET", "/fields")
        self.assertEqual(data["current"], "Zone démo 1")
        self.assertEqual([f["name"] for f in data["fields"]], ["Zone démo 1", "Zone démo 2"])
        points = data["fields"][0]["points"]
        self.assertEqual(len(points), 5)
        self.assertEqual(points[0], points[-1])

    def test_page(self):
        status, page = call(self.base, "GET", "/")
        self.assertEqual(status, 200)
        self.assertNotIn("{{", page)
        self.assertEqual(call(self.base, "GET", "/js/main.js")[0], 200)
        self.assertEqual(call(self.base, "GET", "/../ui_language.json")[0], 404)
        for former in ("/ui/", "/setting"):
            self.assertEqual(call(self.base, "GET", former)[0], 200, former)


class RefusalTest(SimulatorCase):

    COMMANDS = ("/commands/start", "/commands/continue", "/commands/stop", "/commands/demo-resume",
                "/checklist/validate", "/fields/draft", "/fields/draft/validate",
                "/system/restart-app")

    def test_no_action_by_get(self):
        for path in self.COMMANDS + ("/wheels", "/fields/current"):
            self.assertEqual(self.api("GET", path)[0], 405, path)

    def test_json_only(self):
        for path in self.COMMANDS:
            if path != "/commands/stop":
                status, _ = call(self.base, "POST", "/api/v1" + path, raw=b"a=1")
                self.assertEqual(status, 415, path)

    def test_wrong_state_never_ends_in_error(self):
        self.refused(409, "wrong_state", "POST", "/commands/start")
        self.refused(409, "wrong_state", "POST", "/fields/draft", {"length": 30})
        self.refused(409, "wrong_state", "PUT", "/wheels", {"released": True})
        self.refused(409, "wrong_state", "PATCH", "/settings", {"demo_mode": True})
        self.assertEqual(self.ok("POST", "/commands/stop")["status"], "not_running")
        self.assertEqual(self.state()["state"], "check")

    def test_every_command_while_working(self):
        self.start_work()
        self.refused(409, "wrong_state", "PUT", "/fields/current", {"name": "Zone démo 2"})
        self.refused(409, "wrong_state", "DELETE", "/fields?name=Zone%20d%C3%A9mo%202")
        self.refused(409, "wrong_state", "PATCH", "/fields/draft", {"length": 30})
        self.refused(409, "wrong_state", "POST", "/commands/start")
        self.assertEqual(self.state()["state"], "working")

    def test_bad_values(self):
        self.refused(400, "unknown_strategy", "POST", "/checklist/validate", {"strategy": "../x"})
        self.pass_checklist()
        for length in (None, "30", True, 14, 151):
            self.refused(400, "bad_length", "POST", "/fields/draft", {"length": length})
        self.refused(404, "unknown_field", "PUT", "/fields/current", {"name": "missing"})
        self.refused(404, "unknown_field", "DELETE", "/fields?name=..%2Ffield")
        self.refused(400, "bad_value", "PUT", "/wheels", {"released": "yes"})

    def test_cors(self):
        def allowed(origin):
            call(self.base, "GET", "/api/v1/state", headers={"Origin": origin})
            return call.headers.get("Access-Control-Allow-Origin")
        self.assertEqual(allowed("http://allowed.example"), "http://allowed.example")
        self.assertIsNone(allowed("http://other.example"))


class ZoneTest(SimulatorCase):

    def draw(self, metres, length=40):
        self.pass_checklist()
        self.ok("POST", "/fields/draft", {"length": length})
        self.wait(lambda: self.world()["speed"] > 0.5)
        time.sleep(metres / 10.0)
        self.assertEqual(self.ok("POST", "/commands/stop")["status"], "accepted")
        self.wait(lambda: (self.state()["controls"] or {}).get("fieldButton") == "validate"
                  and self.state()["busy"] is None)

    def test_create(self):
        self.draw(20)
        self.ok("PATCH", "/fields/draft", {"length": 60})
        self.assertEqual(self.state()["controls"]["slider"], 60)
        name = "Nord / l'été 100%"
        self.assertEqual(self.ok("POST", "/fields/draft/validate", {"length": 60, "name": name}),
                         {"name": name})
        self.assertEqual(self.ok("GET", "/fields")["current"], name)
        state = self.state()
        self.assertEqual(state["state"], "wait_working")
        self.assertIs(state["controls"]["continueButton"], False)
        self.refused(409, "wrong_state", "POST", "/commands/continue")

    def test_too_small(self):
        self.draw(3)
        self.refused(422, "zone_refused", "POST", "/fields/draft/validate",
                     {"length": 40, "name": "small"})
        self.assertEqual(self.state()["state"], "wait_working")
        self.assertEqual(len(self.ok("GET", "/fields")["fields"]), 2)

    def test_stop_before_the_robot_moves(self):
        """Without GPS the first point never comes: the stop is kept for the start of the move."""
        self.pass_checklist()
        self.fault("gps_lost")
        self.ok("POST", "/fields/draft", {"length": 40})
        self.wait(lambda: self.state()["state"] == "create_field")
        self.assertEqual(self.ok("POST", "/commands/stop")["status"], "accepted")
        self.assertEqual(self.ok("POST", "/commands/stop")["status"], "already_stopping")
        self.fault("gps_lost", False)
        self.wait(lambda: self.state()["controls"]["stopButton"] is None)
        self.assertEqual(self.world()["speed"], 0)

    def test_second_stop_halts_the_manoeuvre(self):
        self.pass_checklist()
        self.ok("POST", "/fields/draft", {"length": 40})
        self.wait(lambda: self.world()["speed"] > 0.5)
        self.ok("POST", "/commands/stop")
        self.wait(lambda: self.world()["speed"] < -0.3)
        self.assertEqual(self.ok("POST", "/commands/stop")["status"], "halted")
        self.assertEqual(self.world()["speed"], 0)

    def test_remove_every_zone(self):
        self.pass_checklist()
        self.ok("DELETE", "/fields?name=Zone%20d%C3%A9mo%201")
        data = self.ok("DELETE", "/fields?name=Zone%20d%C3%A9mo%202")
        self.assertEqual(data, {"current": None, "fields": []})
        self.refused(409, "no_field", "POST", "/commands/start")


class WorkTest(SimulatorCase):

    def test_start_stop_continue(self):
        self.start_work()
        controls = self.state()["controls"]
        self.assertIsNone(controls["startButton"])
        self.wait(lambda: len(self.ok("GET", "/track")["track"]) > 3)
        self.ok("POST", "/commands/stop", {"id": "one"})
        self.assertEqual(self.ok("POST", "/commands/stop", {"id": "one"})["status"], "duplicate")
        self.assertEqual(self.ok("POST", "/commands/stop", {"id": "two"})["status"], "already_stopping")
        self.wait_state("wait_working")
        self.assertEqual(self.world()["speed"], 0)
        self.assertEqual(self.ok("GET", "/track")["track"], [])
        self.ok("POST", "/commands/continue")
        self.wait(lambda: self.state()["work_ready"])
        self.assertIsNone(self.state()["controls"]["continueButton"])
        self.assertEqual(len(self.ok("GET", "/track")["previous"]), 1)

    def test_two_starts(self):
        self.pass_checklist()
        answers = [self.api("POST", "/commands/start")[0] for _ in range(3)]
        self.assertEqual(answers[0], 202)
        self.assertEqual(set(answers[1:]), {409})
        self.wait(lambda: self.state()["work_ready"])

    def test_stop_right_after_start(self):
        self.pass_checklist()
        self.ok("POST", "/commands/start")
        self.assertEqual(self.ok("POST", "/commands/stop")["status"], "accepted")
        self.wait_state("wait_working")

    def test_blockage(self):
        self.start_work()
        self.fault("blockage")
        self.wait(lambda: self.state()["state"] == "physical_blocage")
        self.assertEqual(self.state()["controls"]["physicalBlocage"], "reversing")
        self.wait(lambda: self.state()["state"] == "working" and self.state()["work_ready"])
        self.assertIs(self.state()["controls"]["physicalBlocage"], False)

    def test_blockage_for_good(self):
        self.start_work()
        self.fault("blockage_for_good")
        self.wait(lambda: self.state()["state"] == "physical_blocage"
                  and self.state()["controls"]["physicalBlocage"] == "blocked")

    def test_main_crash_keeps_the_known_problem_visible(self):
        self.start_work()
        self.fault("main_crash")
        self.ok("POST", "/commands/stop")
        time.sleep(1)
        self.assertEqual(self.state()["busy"], "stop")
        self.refused(409, "busy", "POST", "/commands/start")
        # The only way out, as on the robot
        self.ok("POST", "/system/restart-app")
        self.wait(lambda: call(self.base, "GET", "/api/v1/state")[0] == 200
                  and self.state()["state"] == "check" and self.state()["busy"] is None)

    def test_error(self):
        self.pass_checklist()
        self.fault("error")
        self.assertEqual(self.state()["error"], {"reason": "Erreur simulée"})


class TelemetryTest(SimulatorCase):

    def test_faults(self):
        self.pass_checklist()
        self.wait(lambda: self.state()["telemetry"]["gps"])
        self.assertEqual(self.state()["telemetry"]["gps"]["quality"], 4)
        self.fault("bumper")
        self.wait(lambda: self.state()["telemetry"]["voltage"]["status"] == "bumper")
        self.fault("bumper", False)
        self.wait(lambda: self.state()["telemetry"]["voltage"]["status"] == "resetting")
        self.wait(lambda: self.state()["telemetry"]["voltage"]["status"] == "ok")
        self.fault("low_battery")
        self.wait(lambda: self.state()["telemetry"]["voltage"]["value"] == 21)


class SettingsTest(SimulatorCase):

    def values(self):
        return {item["id"]: item["value"] for group in self.ok("GET", "/settings")["groups"]
                for item in group["items"]}

    def test_save(self):
        self.pass_checklist()
        self.ok("PATCH", "/settings", {"extraction_z": 42, "language": "nl"})
        self.assertEqual(self.values()["extraction_z"], 42)
        self.assertEqual(self.state()["language"], "nl")

    def test_refusals(self):
        self.pass_checklist()
        for change in ({"extraction_z": 9}, {"extraction_z": 20.5}, {"demo_mode": 1}, {"x": 1},
                       {"language": "xx"}, {"zig_zag": True}, {"spiral": False}):
            self.refused(400, "bad_setting", "PATCH", "/settings", change)
        self.ok("PATCH", "/settings", {"zig_zag": True, "spiral": False})


if __name__ == "__main__":
    unittest.main()
