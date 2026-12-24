"""Flask application of the simulator: the real API over a simulated state machine."""
import json
import os
import threading
import time
from types import SimpleNamespace

from flask import Flask, redirect, request, send_from_directory
from flask_socketio import SocketIO

from ui_api import register_ui_api
from ui_api import settings_schema
from ui_api.logger import Logger
from ui_api.robot_backend import RobotBackend

from . import geometry
from .hardware import START, Clock, Hardware
from .states import ErrorState, StateMachine, WaitWorkingState, CreateFieldState, field_file, field_name

HERE = os.path.dirname(os.path.abspath(__file__))
UI_ROOT = os.path.dirname(HERE)
FAULTS = ("bumper", "gps_lost", "low_battery", "blockage", "blockage_for_good", "main_crash",
          "error", "network_cut")
MAX_FIELDS = 50

logger = Logger.create("Simulator")


class Settings:

    def __init__(self, config):
        self.__config = config

    def values(self):
        return {item["id"]: getattr(self.__config, item["key"]) for item in settings_schema.items()}

    def save(self, values):
        for item in settings_schema.items():
            setattr(self.__config, item["key"], values[item["id"]])


class SimulatedRobot:
    """Plays the part of UIWebRobot for RobotBackend."""

    def __init__(self, socketio, root, scale=1.0, language="fr"):
        self.socketio = socketio
        self.root = root
        self.hardware = Hardware(Clock(scale))
        self.demo_pause_client = SimpleNamespace(
            send_resume_cmd=lambda: logger.info("demo resumed"))
        with open(os.path.join(UI_ROOT, "ui_language.json"), encoding="utf-8") as file:
            self.ui_languages = json.load(file)
        self.config = SimpleNamespace()
        self.is_busy = lambda: False
        self.__language = language
        self.__default_config()
        self.network_cut_until = 0
        self.__reset_memory()
        self.__create_files()
        self.__machine = StateMachine(self, logger)

    def __default_config(self):
        # Defaults of config_v20_defaults.py
        vars(self.config).update(
            ROBOT_SN="SIMU", UI_LANGUAGE=self.__language, SLIDER_CREATE_FIELD_MIN=15,
            SLIDER_CREATE_FIELD_MAX=150, SLIDER_CREATE_FIELD_STEP=1, ALLOW_DEMO_PAUSES=False,
            DISPLAY_INSTRUCTION_PATH=False, FORWARD_BACKWARD_PATH=False, BEZIER_PATH=True,
            SPIRAL_SIDES_INTERVAL=450, ALLOW_GPS_BAD_QUALITY_STOP=True,
            ALLOW_FIELD_LEAVING_PROTECTION=True, LEAVING_PROTECTION_DISTANCE_MAX=5000,
            PERIPHERY_CONFIDENCE_THRESHOLD=0.1, PRECISE_CONFIDENCE_THRESHOLD=0.1, EXTRACTION_Z=30)

    def __reset_memory(self):
        self.checklist_done = False
        self.stuck_for_good = False
        self.path_index = 0
        self.previous_tracks = []
        self.plants = {}

    def get_state_machine(self):
        return self.__machine

    def send_event(self, event):
        """The robot's threads talk to the state machine through a new connection."""
        threading.Thread(target=self.__machine.on_event, args=(event,), daemon=True).start()

    def text(self, key):
        return self.ui_languages[key][self.config.UI_LANGUAGE]

    # Files: same layout as the repository, in a directory of the simulator

    def __create_files(self):
        fields = os.path.join(self.root, "fields")
        os.makedirs(fields, exist_ok=True)
        os.makedirs(os.path.join(self.root, "yolo"), exist_ok=True)
        with open(os.path.join(self.root, "yolo", "Demo.conf"), "w"):
            pass
        for file_name in os.listdir(fields):
            if file_name.endswith(".txt"):
                os.remove(os.path.join(fields, file_name))
        near = geometry.destination(START, 0, 5)
        far = geometry.destination(START, 120, 70)
        self.save_field("Zone démo 1", geometry.zone(near, geometry.destination(near, 90, 30), 40))
        self.save_field("Zone démo 2", geometry.zone(far, geometry.destination(far, 60, 20), 25))
        self.select_field("Zone démo 1")

    def __path(self, name):
        return os.path.join(self.root, "fields", field_file(name))

    def field_names(self):
        return [field_name(f) for f in os.listdir(os.path.join(self.root, "fields"))
                if f.endswith(".txt")]

    def current_field(self):
        link = os.path.join(self.root, "field.txt")
        return field_name(os.path.basename(os.path.realpath(link))) if os.path.lexists(link) else None

    def select_field(self, name):
        link = os.path.join(self.root, "field.txt")
        if os.path.lexists(link):
            os.remove(link)
        os.symlink(os.path.join("fields", field_file(name)), link)

    def save_field(self, name, corners):
        names = self.field_names()
        if len(names) >= MAX_FIELDS:
            raise RuntimeError("too many zones in the simulator")
        free, count = name, 1
        while free in names:
            free = "{}_{}".format(name, count)
            count += 1
        with open(self.__path(free), "w") as file:
            for lat, lon in corners:
                file.write("{} {}\n".format(lat, lon))
        return free

    def remove_field(self, name):
        os.remove(self.__path(name))
        names = self.field_names()
        if names:
            self.select_field(names[0])

    def __corners(self, name):
        with open(self.__path(name)) as file:
            return [[float(value) for value in line.split()] for line in file]

    def current_corners(self):
        return self.__corners(self.current_field())

    def field_coordinates(self, name):
        points = [[lon, lat] for lat, lon in self.__corners(name)]
        return points + points[:1]

    def other_fields(self):
        return [self.field_coordinates(name) for name in self.field_names()
                if name != self.current_field()]

    # Control panel

    def faults(self):
        hardware = self.hardware
        return {"bumper": hardware.bumper, "gps_lost": hardware.gps_lost,
                "low_battery": hardware.low_battery,
                "blockage": hardware.stuck and not self.stuck_for_good,
                "blockage_for_good": hardware.stuck and self.stuck_for_good,
                "network_cut": time.monotonic() < self.network_cut_until,
                "main_crash": False, "error": isinstance(self.__machine.currentState, ErrorState)}

    def set_fault(self, name, active):
        logger.info("fault %s: %s", name, active)
        state = self.__machine.currentState
        if name in ("bumper", "gps_lost", "low_battery"):
            setattr(self.hardware, name, active)
        elif name in ("blockage", "blockage_for_good"):
            self.stuck_for_good = active and name == "blockage_for_good"
            self.hardware.stuck = active
        elif name == "network_cut":
            self.network_cut_until = time.monotonic() + (10 if active else 0)
        elif name == "main_crash":
            if active and hasattr(state, "main"):
                state.main.crashed = True
        elif name == "error" and active:
            state.stop_threads()
            self.__machine.change_current_state(ErrorState(self, "Erreur simulée"))

    def restart(self):
        """What `systemctl restart UI` does: everything starts again, zones stay."""
        logger.info("restart")
        self.network_cut_until = time.monotonic() + 30
        state = self.__machine.currentState
        if hasattr(state, "main"):
            state.main.interrupted.set()
            state.main_stopped.set()
        state.stop_threads()
        while self.is_busy():  # a process would be killed, a thread must end
            time.sleep(0.05)
        self.__machine.currentState.stop_threads()
        self.hardware.stop()
        self.hardware.clock.sleep(2)
        self.__machine = StateMachine(self, logger)
        self.network_cut_until = 0

    def reset(self):
        """Back to a new simulator: zones, settings and faults included."""
        self.restart()
        self.hardware.reset()
        self.__default_config()
        self.__reset_memory()
        self.__create_files()
        self.__machine.currentState.statusOfUIObject["checkbox"] = False


class NetworkCut:
    """Makes the robot unreachable, except its control panel."""

    def __init__(self, wsgi_app, robot):
        self.__wsgi_app = wsgi_app
        self.__robot = robot

    def __call__(self, environ, start_response):
        path = environ.get("PATH_INFO", "")
        if time.monotonic() < self.__robot.network_cut_until and \
                path.startswith(("/api/", "/socket.io")):
            start_response("503 Service Unavailable", [("Content-Length", "0")])
            return [b""]
        return self.__wsgi_app(environ, start_response)


def create_app(root, scale=1.0, allowed_origins=(), language="fr"):
    app = Flask(__name__, static_folder=os.path.join(UI_ROOT, "static"), static_url_path="/static")
    # Same mode as the robot without eventlet or gevent
    options = {"cors_allowed_origins": list(allowed_origins)} if allowed_origins else {}
    socketio = SocketIO(app, async_mode="threading", **options)
    robot = SimulatedRobot(socketio, root, scale, language)
    backend = RobotBackend(robot, lambda: robot.config, robot.ui_languages, Settings(robot.config),
                           robot.restart, root=root, camera_url="/sim/camera")
    api = register_ui_api(app, socketio, backend, allowed_origins)
    robot.is_busy = lambda: api.busy is not None

    def json_response(data, status=200):
        return app.response_class(json.dumps(data), status=status, mimetype="application/json")

    def panel_state():
        hardware = robot.hardware
        return json_response({
            "state": type(robot.get_state_machine().currentState).__name__,
            "position": hardware.position, "heading": round(hardware.heading, 1),
            "speed": round(hardware.speed, 2), "steering": round(hardware.steering, 1),
            "voltage": round(hardware.voltage(), 1), "faults": robot.faults()})

    def set_fault():
        body = request.get_json(silent=True) or {}
        if body.get("name") not in FAULTS or not isinstance(body.get("active"), bool):
            return json_response({"error": "unknown fault"}, 400)
        robot.set_fault(body["name"], body["active"])
        return panel_state()

    def reset():
        if not request.is_json:
            return json_response({"error": "JSON required"}, 415)
        robot.reset()
        return panel_state()

    def not_simulated():
        return ("<!doctype html><meta name=viewport content='width=device-width'>"
                "<p>Cette page n'est pas simulée : elle existe seulement sur le robot.</p>"
                "<p><a href='/ui/'>Retour</a></p>")

    def on_disconnect():
        # Same as application.on_disconnect
        machine = robot.get_state_machine()
        if isinstance(machine.currentState, (WaitWorkingState, CreateFieldState)):
            machine.on_socket_data({"type": "joystick", "x": 0, "y": 0})

    app.add_url_rule("/", "home", lambda: redirect("/ui/"))
    app.add_url_rule("/sim", "sim", lambda: redirect("/sim/"))
    app.add_url_rule("/sim/", "sim_panel", lambda: send_from_directory(HERE, "panel.html"))
    app.add_url_rule("/sim/camera", "sim_camera", lambda: send_from_directory(HERE, "camera.svg"))
    app.add_url_rule("/sim/state", "sim_state", panel_state)
    app.add_url_rule("/sim/faults", "sim_faults", set_fault, methods=["POST"])
    app.add_url_rule("/sim/reset", "sim_reset", reset, methods=["POST"])
    app.add_url_rule("/calibrate", "calibrate", not_simulated)
    app.add_url_rule("/actuator_screening", "actuator_screening", not_simulated)
    socketio.on_event("connect", lambda: None)
    socketio.on_event("disconnect", on_disconnect)
    app.wsgi_app = NetworkCut(app.wsgi_app, robot)
    app.robot = robot
    return app, socketio
