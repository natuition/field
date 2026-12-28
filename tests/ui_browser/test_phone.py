"""The page on a phone, against the simulator.

    python -m unittest tests/ui_browser/test_phone.py

Needs Playwright with Chromium, and the simulator requirements. UI_PYTHON is the
Python that runs the simulator (default: this one). Screenshots go to UI_SCREENSHOTS.
"""
import json
import os
import re
import socket
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.request

from playwright.sync_api import expect, sync_playwright

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SCREENSHOTS = os.environ.get("UI_SCREENSHOTS") or tempfile.mkdtemp(prefix="ui-screenshots-")
SPEED = 2
BOXES = ("Ouvrez le capot", "Vérifiez que les mouvements", "Vérifiez que l'extracteur",
         "Vérifiez que l'objectif", "Refermez le capot", "Mettez les roues")

expect.set_options(timeout=15000)


def free_port():
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


class PhoneTest(unittest.TestCase):

    internet = True

    @classmethod
    def setUpClass(cls):
        os.makedirs(SCREENSHOTS, exist_ok=True)
        port = free_port()
        cls.base = "http://127.0.0.1:{}".format(port)
        cls.server = subprocess.Popen(
            [os.environ.get("UI_PYTHON", sys.executable), "-m", "simulator", "--port", str(port),
             "--speed", str(SPEED)], cwd=os.path.join(ROOT, "uiWebRobot"),
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        cls.playwright = sync_playwright().start()
        # Playwright hides the scrollbars, a real computer shows them.
        cls.browser = cls.playwright.chromium.launch(ignore_default_args=["--hide-scrollbars"])
        for _ in range(50):
            try:
                cls.call("/sim/state")
                return
            except OSError:
                time.sleep(0.2)
        raise RuntimeError("the simulator does not start")

    @classmethod
    def tearDownClass(cls):
        cls.browser.close()
        cls.playwright.stop()
        cls.server.terminate()
        cls.server.wait()

    @classmethod
    def call(cls, path, body=None):
        request = urllib.request.Request(cls.base + path)
        if body is not None:
            request.data = json.dumps(body).encode()
            request.add_header("Content-Type", "application/json")
        with urllib.request.urlopen(request, timeout=20) as response:
            return json.load(response)

    def fault(self, name, active=True):
        self.call("/sim/faults", {"name": name, "active": active})

    def setUp(self):
        self.call("/sim/reset", {})
        self.context = self.browser.new_context(
            **self.playwright.devices["Pixel 7"], locale="fr-FR")
        self.page = self.context.new_page()
        self.errors = []
        self.page.on("pageerror", lambda error: self.errors.append(str(error)))
        if not self.internet:
            self.page.route(re.compile("mapbox|googleapis"), lambda route: route.abort())

    def tearDown(self):
        self.context.close()
        self.assertEqual(self.errors, [])

    def shot(self, name):
        self.page.wait_for_timeout(400)
        self.page.screenshot(path=os.path.join(SCREENSHOTS, name + ".png"))

    def open_checklist(self):
        self.page.goto(self.base + "/")
        expect(self.page.locator("#no_cam")).to_be_hidden()

    def open_main(self):
        self.open_checklist()
        self.finish_checklist()

    def finish_checklist(self):
        for box in BOXES:
            self.page.locator("#view_check .checkbox__item", has_text=box).click()
        self.page.locator("#checkbutton").click()
        expect(self.page.locator("#view_main")).to_be_visible()
        expect(self.page.locator("#start")).to_be_enabled()
        expect(self.page.locator("#gps_quality_indicator_text")).to_have_text("RTK")

    def push_joystick(self, dx, dy, seconds):
        box = self.page.locator("#canvas_joystick").bounding_box()
        x, y = box["x"] + box["width"] / 2, box["y"] + box["height"] / 2
        touch = self.context.new_cdp_session(self.page)
        touch.send("Input.dispatchTouchEvent", {"type": "touchStart", "touchPoints": [{"x": x, "y": y}]})
        touch.send("Input.dispatchTouchEvent",
                   {"type": "touchMove", "touchPoints": [{"x": x + dx, "y": y + dy}]})
        self.page.wait_for_timeout(seconds * 1000)
        return lambda: touch.send("Input.dispatchTouchEvent", {"type": "touchEnd", "touchPoints": []})


class ScreensTest(PhoneTest):

    def test_checklist(self):
        self.open_checklist()
        expect(self.page.locator("#checkbutton")).to_be_disabled()
        self.shot("01-controle")
        self.page.locator("#checkbutton").scroll_into_view_if_needed()
        self.shot("02-controle-bas")

    def test_main_then_joystick(self):
        self.open_main()
        self.page.wait_for_timeout(5000)
        self.shot("03-attente")
        before = self.call("/sim/state")["position"]
        release = self.push_joystick(0, -40, 1.5)
        self.assertGreater(self.call("/sim/state")["speed"], 0.2)
        self.shot("04-joystick")
        release()
        self.page.wait_for_timeout(1500)
        after = self.call("/sim/state")
        self.assertEqual(after["speed"], 0)
        self.assertNotEqual(after["position"], before)

    def test_joystick_right_turns_right(self):
        self.open_main()
        release = self.push_joystick(40, -30, 1)
        self.assertLess(self.call("/sim/state")["steering"], 0)
        release()

    def test_zone(self):
        self.open_main()
        length = self.page.locator("#length")
        expect(length).to_be_hidden()
        self.page.locator("#field_button").click()
        expect(self.page.locator("#field_button")).to_have_text("Arrêt")
        self.page.wait_for_timeout(9500)
        self.assertGreater(self.call("/sim/state")["speed"], 0.9)
        expect(length).to_be_hidden()
        self.shot("05-zone-en-cours")
        self.page.locator("#field_button").click()
        expect(self.page.locator("#field_button")).to_contain_text("Valider la zone")
        self.assertEqual(self.call("/sim/state")["speed"], 0)
        expect(length).to_be_visible()
        view = "(e => e.scrollHeight - e.clientHeight)(document.querySelector('#view_main'))"
        self.assertLessEqual(self.page.evaluate(view), 0)  # everything fits, no scroll
        length.fill("60")
        self.page.wait_for_timeout(1500)
        self.shot("06-zone-a-valider")
        self.page.locator("#field_button").click()
        self.page.locator("#question_cancel").click()  # back to the length, nothing is saved
        expect(self.page.locator("dialog")).to_have_count(0)
        expect(length).to_be_visible()
        self.page.locator("#field_button").click()
        self.page.locator("#question_input").fill("Côté nord / 1")
        self.shot("18-nom-de-zone")
        self.page.locator("#question_accept").click()
        expect(self.page.locator("#field_selector")).to_have_value("Côté nord / 1")
        expect(self.page.locator("#start")).to_be_enabled()
        expect(self.page.locator("#continue")).to_be_disabled()
        expect(length).to_be_hidden()

    def test_refusal_is_translated(self):
        self.open_main()
        self.page.route("**/api/v1/wheels", lambda route: route.fulfill(
            status=409, json={"error": {"code": "busy", "message": "command in progress: start"}}))
        self.page.locator("#wheels").click()
        expect(self.page.locator("#notice_text")).to_have_text("Le robot est occupé, réessayez dans un instant.")

    def test_choose_then_remove_zone(self):
        self.open_main()
        self.page.locator("#field_selector").select_option("Zone démo 2")
        self.page.wait_for_timeout(500)
        self.assertEqual(self.call("/api/v1/fields")["current"], "Zone démo 2")
        self.page.locator("#remove_field").click()
        self.shot("19-suppression")
        self.page.locator("#question_cancel").click()
        self.assertEqual(len(self.call("/api/v1/fields")["fields"]), 2)
        self.page.locator("#remove_field").click()
        self.page.locator("#question_accept").click()
        expect(self.page.locator("#field_selector")).to_have_value("Zone démo 1")
        self.assertEqual(len(self.call("/api/v1/fields")["fields"]), 1)

    def test_work_stop_continue(self):
        self.open_main()
        self.page.locator("#start").click()
        self.shot("07-demarrage")
        expect(self.page.locator("#statistics")).to_be_visible()
        expect(self.page.locator("#start")).to_have_text("Arrêt")
        self.page.wait_for_timeout(10000)
        expect(self.page.locator("#workTime")).to_contain_text("Durée :")
        self.shot("08-travail")
        self.page.reload()  # another phone, or the same one after a call
        expect(self.page.locator("#start")).to_have_text("Arrêt")
        expect(self.page.locator("#plants div").first).to_be_visible()
        self.page.locator("#start").click()
        expect(self.page.locator("#start")).to_have_text("Départ")
        expect(self.page.locator("#start")).to_be_enabled()
        self.page.locator("#continue").click()
        expect(self.page.locator("#continue")).to_have_text("Arrêt")
        expect(self.page.locator("#start")).to_be_disabled()
        self.page.locator("#continue").click()
        expect(self.page.locator("#start")).to_be_enabled()

    def test_wheels(self):
        self.open_main()
        self.page.locator("#wheels").click()
        expect(self.page.locator("#wheels")).to_have_attribute("src", "../static/unlock.png")
        self.page.locator("#wheels").click()
        expect(self.page.locator("#wheels")).to_have_attribute("src", "../static/lock.png")

    def test_bumper(self):
        self.open_main()
        self.fault("bumper")
        expect(self.page.locator("#view_main .voltage")).to_have_text("Bumper")
        expect(self.page.locator("#start")).to_be_disabled()
        self.shot("09-bumper")
        self.fault("bumper", False)
        expect(self.page.locator("#start")).to_be_enabled()

    def test_gps_kept_while_creating_a_zone(self):
        """The robot sends no position meanwhile: this is not a loss of GPS."""
        self.open_main()
        self.page.locator("#field_button").click()
        expect(self.page.locator("#field_button")).to_have_text("Arrêt")
        self.page.wait_for_timeout(22000)
        expect(self.page.locator("#gps_quality_indicator_text")).to_have_text("RTK")

    def test_gps_lost(self):
        self.open_main()
        self.fault("gps_lost")
        expect(self.page.locator("#gps_quality_indicator_text")).to_have_text(
            "Pas de GPS", timeout=8000)
        self.page.locator("#start").click()
        expect(self.page.locator("#notice_text")).to_be_visible()
        # A message never blocks the button that starts and stops the work
        self.assertTrue(self.page.evaluate("""() => {
            const button = document.getElementById("start"), box = button.getBoundingClientRect();
            return button.contains(document.elementFromPoint(box.x + box.width / 2, box.y + box.height / 2));
        }"""))
        self.shot("10-gps-perdu")
        self.assertEqual(self.call("/api/v1/state")["state"], "wait_working")

    def test_blockage(self):
        self.open_main()
        self.page.locator("#start").click()
        expect(self.page.locator("#start")).to_have_text("Arrêt")
        self.fault("blockage")
        expect(self.page.locator("#notice_text")).to_contain_text("marche arrière")
        self.shot("11-blocage")
        expect(self.page.locator("#continue")).to_have_text("Arrêt", timeout=40000)

    def test_error(self):
        self.open_main()
        self.fault("error")
        expect(self.page.locator("#view_error")).to_be_visible()
        expect(self.page.locator("#error_reason")).to_be_hidden()
        self.shot("12-erreur")
        self.page.locator("#error_details summary").click()
        expect(self.page.locator("#error_reason")).to_have_text("Erreur simulée")
        self.shot("21-erreur-detail")
        self.page.locator("#error_restart").click()
        expect(self.page.locator("#error_restart")).to_be_disabled()
        self.shot("22-erreur-redemarrage")
        expect(self.page.locator("#view_check")).to_be_visible()

    def test_network_cut(self):
        self.open_main()
        release = self.push_joystick(0, -40, 1)
        self.fault("network_cut")
        self.page.wait_for_timeout(1500)
        self.assertEqual(self.call("/sim/state")["speed"], 0)
        expect(self.page.locator("#notice_text")).to_contain_text("plus connecté")
        self.shot("13-coupure")
        release()
        expect(self.page.locator("#notice_text")).to_be_hidden(timeout=30000)
        self.page.wait_for_timeout(1000)
        self.assertEqual(self.call("/sim/state")["speed"], 0)

    def test_settings(self):
        self.open_main()
        self.page.locator("#open_settings").click()
        expect(self.page.locator("#save")).to_be_visible()
        self.shot("14-reglages")
        self.page.locator("#restart_app").click()
        expect(self.page.locator("#question_text")).to_have_text("Redémarrer l'application ?")
        self.shot("20-redemarrage")
        self.page.locator("#question_cancel").click()
        expect(self.page.locator("dialog")).to_have_count(0)
        self.page.locator("#save").scroll_into_view_if_needed()
        self.shot("15-reglages-bas")
        self.page.locator("label", has_text="mode de démonstration").click()
        self.page.locator("label", has_text="Zig zag").click()
        self.page.locator("#language").select_option("en")
        self.page.locator("#save").click()
        expect(self.page.locator("#start")).to_have_text("Start")
        expect(self.page.locator("#demo_resume")).to_be_visible()
        values = {item["id"]: item["value"] for group in self.call("/api/v1/settings")["groups"]
                  for item in group["items"]}
        self.assertTrue(values["zig_zag"])
        self.assertFalse(values["spiral"])


class WithoutInternetTest(PhoneTest):

    internet = False

    def test_zones_do_not_need_the_map(self):
        self.open_main()
        expect(self.page.locator("#field_selector option")).to_have_count(3)
        expect(self.page.locator("#map__header canvas.plan")).to_be_visible()
        self.shot("16-sans-internet")


class ScreenHeightTest(PhoneTest):
    """The bars of a phone browser hide and come back: the buttons stay at the bottom."""

    def check_bottom(self, height):
        self.page.set_viewport_size({"width": 412, "height": height})
        self.page.wait_for_timeout(300)
        for button in ("#start", "#continue"):
            box = self.page.locator(button).bounding_box()
            gap = height - box["y"] - box["height"]
            self.assertTrue(0 <= gap <= 20, "{} at {} px from the bottom of {}".format(button, gap, height))

    def test_bars(self):
        self.page.set_viewport_size({"width": 412, "height": 700})
        self.open_checklist()
        self.page.set_viewport_size({"width": 412, "height": 790})  # hidden while scrolling the checklist
        self.finish_checklist()
        for height in (790, 700, 790):
            self.check_bottom(height)
            self.shot("18-hauteur-{}".format(height))


class HomeScreenTest(PhoneTest):

    def setUp(self):
        super().setUp()
        self.page.set_viewport_size({"width": 393, "height": 852})
        self.page.add_init_script("""
            Object.defineProperty(Navigator.prototype, "standalone", { get: () => true });""")

    def test_page_below_the_clock(self):
        """Older icon: 100vh is the whole screen, the page has less. Seen on a real iPhone."""
        self.page.add_init_script("""
            Object.defineProperty(window, "innerHeight", { get: () => 793 });""")
        self.open_main()
        start = self.page.locator("#start").bounding_box()
        self.assertAlmostEqual(start["y"] + start["height"], 793 - 11, delta=2)
        for element, color in (("body", "rgb(71, 168, 87)"), ("documentElement", "rgb(255, 255, 255)")):
            self.assertEqual(self.page.evaluate(
                "getComputedStyle(document.{}).backgroundColor".format(element)), color, element)
        self.shot("25-accueil-sous-heure")

    def test_page_behind_the_clock(self):
        self.context.new_cdp_session(self.page).send(
            "Emulation.setSafeAreaInsetsOverride", {"insets": {"top": 59, "bottom": 34}})
        self.open_checklist()
        self.shot("22-accueil-controle")
        self.finish_checklist()
        expect(self.page.locator("#full_screen")).to_be_hidden()
        self.assertGreaterEqual(self.page.locator("#open_settings").bounding_box()["y"], 59)
        self.assertEqual(self.page.locator("#view_main .header__color").bounding_box()["y"], 0)
        start = self.page.locator("#start").bounding_box()
        self.assertAlmostEqual(start["y"] + start["height"], 852 - 34, delta=2)
        self.shot("23-accueil")
        self.fault("error")
        expect(self.page.locator("#view_error")).to_be_visible()
        self.shot("24-accueil-erreur")


class FullScreenTest(PhoneTest):

    def test_small_phone(self):
        """The button takes no room from the other indicators, even without GPS."""
        self.page.set_viewport_size({"width": 360, "height": 640})
        self.open_main()
        self.fault("gps_lost")
        expect(self.page.locator("#gps_quality_indicator_text")).not_to_have_text("RTK")
        header = self.page.locator("#view_main .header_top_info")
        for width in (390, 360):
            self.page.set_viewport_size({"width": width, "height": 640})
            self.assertLessEqual(header.evaluate("e => e.scrollWidth - e.clientWidth"), 0, width)
            self.assertLess(header.bounding_box()["height"], 45, width)  # one line
        self.shot("21-petit-ecran")

    def test_android(self):
        self.open_main()
        button = self.page.locator("#full_screen")
        expect(button).to_have_attribute("aria-label", "Plein écran")
        button.click()
        self.page.wait_for_function("document.fullscreenElement !== null")
        self.shot("19-plein-ecran")
        button.click()
        self.page.wait_for_function("document.fullscreenElement === null")

    def test_iphone(self):
        self.page.add_init_script("""
            Object.defineProperty(Document.prototype, "fullscreenEnabled", { get: () => undefined });
            Object.defineProperty(Navigator.prototype, "userAgent", { get: () => "iPhone" });""")
        self.open_main()
        self.page.locator("#full_screen").click()
        expect(self.page.locator("#question_text")).to_contain_text("Sur l'écran d'accueil")
        expect(self.page.locator("#question_cancel")).to_be_hidden()
        self.shot("20-plein-ecran-iphone")
        self.page.locator("#question_accept").click()
        expect(self.page.locator("dialog")).to_have_count(0)


class OtherAddressTest(PhoneTest):
    """The page served by one machine, the robot being another one."""

    def test_robot_parameter(self):
        origin = "http://127.0.0.1:{}".format(free_port())
        port = free_port()
        robot = subprocess.Popen(
            [os.environ.get("UI_PYTHON", sys.executable), "-m", "simulator", "--port", str(port),
             "--allow-origin", self.base], cwd=os.path.join(ROOT, "uiWebRobot"),
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            time.sleep(3)
            self.page.goto("{}/?robot=http://127.0.0.1:{}".format(self.base, port))
            expect(self.page.locator("#view_check .voltage")).to_contain_text(" V")
            self.page.goto("{}/?robot={}".format(self.base, origin))
            expect(self.page.locator("#notice_text")).to_be_visible()
        finally:
            robot.terminate()
            robot.wait()


class ComputerTest(PhoneTest):
    """On a computer, the page keeps the size of a phone whatever the window."""

    def test_phone_frame(self):
        context = self.browser.new_context(viewport={"width": 1280, "height": 640}, locale="fr-FR")
        try:
            page = context.new_page()
            page.goto(self.base + "/")
            expect(page).to_have_url(self.base + "/phone.html")
            expect(page.frame_locator("#page").locator("#view_check")).to_be_visible()
            inside = next(f for f in page.frames if f.url.endswith("/index.html"))
            self.assertEqual(inside.evaluate("[innerWidth, innerHeight]"), [412, 839])
            self.assertEqual(inside.evaluate("document.documentElement.clientWidth"), 412)
            self.assertEqual(inside.evaluate("document.querySelector('#view_check').clientWidth"), 412)
            phone = page.locator("#phone").bounding_box()
            self.assertGreaterEqual(phone["y"], 0)
            self.assertLessEqual(phone["y"] + phone["height"], 640)
            page.wait_for_timeout(400)
            page.screenshot(path=os.path.join(SCREENSHOTS, "17-ordinateur.png"))
        finally:
            context.close()


if __name__ == "__main__":
    unittest.main()
