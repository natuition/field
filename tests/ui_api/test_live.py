"""Socket.IO contract, on the simulator. Needs python-socketio 4 and requests."""
import time
import unittest

import socketio

from simulator_case import SimulatorCase

NAMESPACE = "/api/v1"


class LiveTest(SimulatorCase):

    def setUp(self):
        super().setUp()
        self.events = []
        self.client = socketio.Client(reconnection=False)
        for name in ("state", "voltage", "gps", "position", "statistics", "field_draft",
                     "fields_changed", "work_started", "previous_track"):
            self.client.on(name, self.recorder(name), namespace=NAMESPACE)
        self.client.connect(self.base, namespaces=[NAMESPACE])

    def tearDown(self):
        self.client.disconnect()

    def recorder(self, name):
        return lambda data: self.events.append((name, data))

    def last(self, name):
        return next((data for event, data in reversed(self.events) if event == name), None)

    def joystick(self, x, y, seq):
        self.client.emit("joystick", {"x": x, "y": y, "seq": seq}, namespace=NAMESPACE)

    def test_state_and_telemetry(self):
        self.pass_checklist()
        self.wait(lambda: (self.last("state") or {}).get("state") == "wait_working")
        self.wait(lambda: self.last("gps") and self.last("voltage") and self.last("position"))
        self.assertIsNone(self.last("position")["index"])
        self.assertEqual(self.last("voltage")["status"], "ok")

    def test_joystick_and_watchdog(self):
        self.pass_checklist()
        self.joystick(0, 100, 1)
        self.wait(lambda: self.world()["speed"] > 0, 3)
        self.wait(lambda: self.world()["speed"] == 0, 3)  # silence: the robot stops alone

    def test_old_joystick_orders_are_ignored(self):
        self.pass_checklist()
        self.joystick(-100, 0, 5)
        self.wait(lambda: self.world()["steering"] == -11)
        self.joystick(100, 0, 4)
        time.sleep(0.3)
        self.assertEqual(self.world()["steering"], -11)

    def test_bad_joystick_is_harmless(self):
        self.pass_checklist()
        for data in (None, {}, {"x": "a", "y": 1}, [1, 2], {"x": 1e999, "y": 0}):
            self.client.emit("joystick", data, namespace=NAMESPACE)
        self.joystick(0, 900, 1)
        time.sleep(0.3)
        self.assertLessEqual(self.world()["speed"], 1)
        self.assertEqual(self.state()["state"], "wait_working")

    def test_work(self):
        self.start_work()
        self.wait(lambda: self.last("work_started") and self.last("statistics"))
        self.wait(lambda: (self.last("position") or {}).get("index"))
        answer = self.client.call("stop", {"id": "a"}, namespace=NAMESPACE)
        self.assertEqual(answer, {"status": "accepted"})
        # The same stop, sent again by HTTP
        self.assertEqual(self.ok("POST", "/commands/stop", {"id": "a"})["status"], "duplicate")
        self.wait_state("wait_working")


if __name__ == "__main__":
    unittest.main()
