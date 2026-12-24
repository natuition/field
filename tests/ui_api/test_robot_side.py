"""Robot side code that the simulator does not use, with a fake state machine."""
import os
import sys
import tempfile
import threading
import time
import types
import unittest

from simulator_case import UI

sys.path.insert(0, UI)

from ui_api import settings_schema  # noqa: E402
from ui_api.commands import CommandRunner  # noqa: E402
from ui_api.errors import ApiError  # noqa: E402
from ui_api.robot_settings import RobotSettings  # noqa: E402

LANGUAGES = {"Supported Language": ["fr", "en"]}


class SettingsWriteTest(unittest.TestCase):
    """RobotSettings goes through the private save method of setting_page.py."""

    def setUp(self):
        self.config = types.SimpleNamespace(
            ALLOW_DEMO_PAUSES=False, DISPLAY_INSTRUCTION_PATH=False, FORWARD_BACKWARD_PATH=False,
            BEZIER_PATH=True, SPIRAL_SIDES_INTERVAL=450, ALLOW_GPS_BAD_QUALITY_STOP=True,
            ALLOW_FIELD_LEAVING_PROTECTION=True, LEAVING_PROTECTION_DISTANCE_MAX=5000,
            PERIPHERY_CONFIDENCE_THRESHOLD=0.1, PRECISE_CONFIDENCE_THRESHOLD=0.1,
            EXTRACTION_Z=30, UI_LANGUAGE="en")

        class AnyText(dict):
            def __missing__(self, key):
                return {"fr": key, "en": key}
        self.texts = AnyText(LANGUAGES)

    def test_same_settings_as_the_legacy_page(self):
        import setting_page
        seen = {}

        class Recorder:
            def on_event(self, *args, **kwargs):
                pass
        manager = setting_page.SettingPageManager(Recorder(), self.texts, self.config, None)
        manager.generate_html()
        found = []
        for item in manager._SettingPageManager__setting_generator.get_items():
            manager._SettingPageManager__add_to_setting_class_whitout_group(item, found)
        for item in found:
            seen[item.get_id()] = (type(item).__name__, getattr(item, "_min", None),
                                   getattr(item, "_max", None), getattr(item, "_step", None))
        classes = {"checkbox": "Checkbox", "radio": "RadioButton", "slider": "Slider",
                   "select": "Selector"}
        self.assertEqual(seen, {
            item["id"]: (classes[item["type"]], item.get("min"), item.get("max"), item.get("step"))
            for item in settings_schema.items()})

    def test_writes_config(self):
        import setting_page
        reloaded = []
        settings = RobotSettings(lambda: self.config, self.texts, lambda: reloaded.append(1))
        start = os.getcwd()
        with tempfile.TemporaryDirectory() as root:
            os.makedirs(os.path.join(root, "ui"))
            os.makedirs(os.path.join(root, "config"))
            path = os.path.join(root, "config", "config.py")
            with open(path, "w") as file:
                file.write("# comment\nOTHER = 1\n")
                for item in settings_schema.items():
                    file.write("{} = {!r}\n".format(item["key"], getattr(self.config, item["key"])))
            # config.py belongs to the user of the robots
            me = types.SimpleNamespace(pw_uid=os.getuid(), gr_gid=os.getgid())
            setting_page.pwd = types.SimpleNamespace(getpwnam=lambda name: me)
            setting_page.grp = types.SimpleNamespace(getgrnam=lambda name: me)
            os.chdir(os.path.join(root, "ui"))
            try:
                settings.save(dict(settings.values(), extraction_z=42, language="fr", demo_mode=True))
            finally:
                os.chdir(start)
            values = {}
            with open(path) as file:
                exec(file.read(), values)
        self.assertEqual((values["EXTRACTION_Z"], values["UI_LANGUAGE"], values["ALLOW_DEMO_PAUSES"]),
                         (42, "fr", True))
        self.assertEqual((values["OTHER"], values["BEZIER_PATH"]), (1, True))
        self.assertEqual(reloaded, [1])


class FakeBackend:

    def __init__(self):
        self.decision = "nothing"
        self.calls = []

    def stop_decision(self):
        return self.decision

    def stop(self):
        self.calls.append("stop")
        self.decision = "nothing"

    def halt(self):
        self.calls.append("halt")

    def joystick(self, x, y):
        self.calls.append((x, y))


class CommandRunnerTest(unittest.TestCase):

    def setUp(self):
        self.backend = FakeBackend()
        self.runner = CommandRunner(self.backend)

    def wait(self, condition):
        end = time.time() + 5
        while not condition():
            self.assertLess(time.time(), end)
            time.sleep(0.01)

    def test_stop_waits_for_the_running_start(self):
        running = threading.Event()

        def start():
            running.wait(5)
            self.calls_before = list(self.backend.calls)
            self.backend.decision = "stop"
        self.runner.start("start", lambda: None, start)
        self.assertEqual(self.runner.stop("a"), "accepted")
        with self.assertRaises(ApiError):
            self.runner.run("wheels", lambda: None, lambda: None)
        running.set()
        self.wait(lambda: self.backend.calls == ["stop"])
        self.assertEqual(self.calls_before, [])

    def test_failed_check_frees_the_runner(self):
        def refuse():
            raise ApiError(409, "x", "x")
        for method in (self.runner.run, self.runner.start):
            with self.assertRaises(ApiError):
                method("a", refuse, lambda: None)
        self.assertEqual(self.runner.run("b", lambda: None, lambda: 7), 7)

    def test_failed_command_frees_the_runner(self):
        self.runner.start("a", lambda: None, lambda: 1 / 0)
        self.wait(lambda: self.runner.busy is None)
        self.assertEqual(self.runner.run("b", lambda: None, lambda: 7), 7)

    def test_newest_joystick_order_wins(self):
        gate = threading.Event()
        self.runner.start("wheels", lambda: None, lambda: gate.wait(5))
        threads = []
        for sequence, y in enumerate((100, 100, 0)):
            threads.append(threading.Thread(target=self.runner.joystick, args=("a", 0, y, sequence)))
            threads[-1].start()
            time.sleep(0.05)
        gate.set()
        for thread in threads:
            thread.join()
        self.assertEqual(set(self.backend.calls), {(0, 0)})


if __name__ == "__main__":
    unittest.main()
