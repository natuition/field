"""Translates API commands into the messages the state machine already accepts."""
import os
from urllib.parse import quote

from state_machine.Events import Events

from .errors import ApiError
from .fields import FieldStore
from .logger import Logger

logger = Logger.create("UiApiRobot")

STATE_NAMES = {
    "CheckState": "check",
    "WaitWorkingState": "wait_working",
    "CreateFieldState": "create_field",
    "StartingState": "starting",
    "ResumeState": "resume",
    "WorkingState": "working",
    "PhysicalBlocageState": "physical_blocage",
    "CalibrateState": "calibrate",
    "ActuatorScreeningState": "actuator_screening",
    "ErrorState": "error",
}


class RobotBackend:
    """`web` is the UIWebRobot of application.py, or the simulator."""

    def __init__(self, web, get_config, ui_languages, settings, restart_app,
                 root="..", camera_url=None):
        self.__web = web
        self.__get_config = get_config
        self.__settings = settings
        self.__restart_app = restart_app
        self.__strategies_dir = os.path.join(root, "yolo")
        self.fields = FieldStore(os.path.join(root, "fields"), os.path.join(root, "field.txt"))
        self.ui_languages = ui_languages
        self.camera_url = camera_url

    @property
    def __machine(self):
        return self.__web.get_state_machine()

    # Reading

    def state_name(self):
        name = type(self.__machine.currentState).__name__
        return STATE_NAMES.get(name, name)

    def controls(self):
        return self.__machine.getStatusOfControls()

    def signature(self):
        """Changes whenever the page has something new to draw."""
        config = self.__get_config()
        return (id(self.__machine.currentState), str(self.controls()), config.UI_LANGUAGE,
                config.ALLOW_DEMO_PAUSES)

    def language(self):
        language = self.__get_config().UI_LANGUAGE
        return language if language in self.ui_languages["Supported Language"] else "en"

    def strategies(self):
        try:
            return sorted(f[:-len(".conf")] for f in os.listdir(self.__strategies_dir)
                          if f.endswith(".conf"))
        except OSError:
            return []

    def describe(self):
        config = self.__get_config()
        name = self.state_name()
        controls = self.controls()
        checklist = None
        if name == "check":
            checklist = {"strategies": self.strategies(),
                         "prechecked": bool(controls.get("checkbox"))}
            controls = None
        elif "startButton" not in controls:
            # Calibration and actuator screening keep their legacy page.
            controls = None
        else:
            # WaitWorkingState briefly stores an enum here while it closes.
            controls = dict(controls, joystick=controls["joystick"] is True)
        error = None
        if name == "error":
            error = {"reason": self.__machine.currentState.getReason()}
        return {
            "serial_number": config.ROBOT_SN,
            "language": self.language(),
            "state": name,
            "controls": controls,
            "checklist": checklist,
            "error": error,
            "settings_available": self.__settings_available(),
            "config": {
                "demo_mode": bool(config.ALLOW_DEMO_PAUSES),
                "slider": {"min": config.SLIDER_CREATE_FIELD_MIN,
                           "max": config.SLIDER_CREATE_FIELD_MAX,
                           "step": config.SLIDER_CREATE_FIELD_STEP},
            },
        }

    # Checks. An event the state does not expect ends in ErrorState, so the API
    # refuses it before it gets there.

    def require(self, *states):
        name = self.state_name()
        if name not in states:
            raise ApiError(409, "wrong_state", "not possible in state {}".format(name))

    def require_draft(self):
        self.require("create_field")
        if self.controls()["fieldButton"] != "validate":
            raise ApiError(409, "wrong_state", "the zone is not measured yet")

    def require_length(self, length):
        config = self.__get_config()
        minimum, maximum = config.SLIDER_CREATE_FIELD_MIN, config.SLIDER_CREATE_FIELD_MAX
        if isinstance(length, bool) or not isinstance(length, (int, float)) \
                or not minimum <= length <= maximum:
            raise ApiError(400, "bad_length",
                           "length must be between {} and {}".format(minimum, maximum))
        return length

    def require_field(self, name):
        if not isinstance(name, str) or name not in self.fields.names():
            raise ApiError(404, "unknown_field", "unknown zone")
        return name

    @staticmethod
    def require_field_name(name):
        if not isinstance(name, str) or not name.strip():
            raise ApiError(400, "bad_name", "name is required")
        name = name.strip()
        if len(quote(name, safe="")) > 200:
            raise ApiError(400, "bad_name", "name is too long")
        return name

    def require_strategy(self, strategy):
        if not isinstance(strategy, str) or strategy not in self.strategies():
            raise ApiError(400, "unknown_strategy", "unknown strategy")
        return strategy

    # Commands: same messages, same order as application.py for the legacy page

    def validate_checklist(self, strategy):
        self.__machine.on_socket_data({"type": "list_validation", "strategy": strategy})
        self.__machine.on_event(Events.LIST_VALIDATION)

    def start(self):
        self.__machine.on_event(Events.START_MAIN)

    def continue_work(self):
        self.__machine.on_event(Events.CONTINUE_MAIN)

    def create_field(self, length):
        self.__machine.on_event(Events.CREATE_FIELD)
        if self.state_name() == "create_field":
            self.__machine.on_socket_data({"type": "create_field", "value": length})

    def modify_draft(self, length):
        self.__machine.on_socket_data({"type": "modifyZone", "value": length})

    def validate_draft(self, length, name):
        """Returns the saved name, or None when the zone is refused as too small."""
        before = set(self.fields.names())
        # Nobody listens to this room: the name comes with the command.
        self.__machine.on_socket_data(
            {"type": "validerZone", "value": length, "client_id": "ui_api"})
        self.__machine.on_event(Events.VALIDATE_FIELD)
        self.__machine.on_socket_data({"type": "validate_field_name", "name": name})
        self.__machine.on_event(Events.VALIDATE_FIELD_NAME)
        created = set(self.fields.names()) - before
        return created.pop() if created else None

    def select_field(self, name):
        self.__machine.on_socket_data({"type": "getField", "field_name": name})

    def remove_field(self, name):
        self.__machine.on_socket_data({"type": "removeField", "field_name": name})

    def set_wheels(self, released):
        self.__machine.on_socket_data(
            {"type": "wheel", "status": "release" if released else "unrelease"})

    def resume_demo(self):
        self.__web.demo_pause_client.send_resume_cmd()

    def refresh_statistics(self):
        # Straight to the state: going through on_socket_data could write an old
        # state back if a stop ends at the same time.
        state = self.__machine.currentState
        if hasattr(state, "sendLastStatistics"):
            state.sendLastStatistics()

    def joystick(self, x, y):
        if self.state_name() in ("wait_working", "create_field"):
            self.__machine.on_socket_data({"type": "joystick", "x": x, "y": y})

    # Stop

    def stop_decision(self):
        name = self.state_name()
        if name not in ("working", "create_field"):
            return "nothing"
        controls = self.controls()
        if name == "working":
            return "stop" if controls["stopButton"] is True else "stopping"
        if controls["stopButton"] is True:
            return "stop"
        # The robot moves by itself after the second point of a zone.
        return "halt" if controls["stopButton"] == "charging" else "nothing"

    def stop(self):
        self.__machine.on_event(Events.STOP)

    def halt(self):
        """Stops the wheels without a second STOP event, which would move point B."""
        engine = getattr(self.__machine.currentState, "vesc_engine", None)
        if engine is not None:
            engine.stop_moving(engine.PROPULSION_KEY)

    # Settings

    def __settings_available(self):
        return self.state_name() == "wait_working" and \
            bool(getattr(self.__machine.currentState, "can_go_setting", False))

    def require_settings(self):
        if not self.__settings_available():
            raise ApiError(409, "wrong_state", "settings are only available while waiting")

    def settings_values(self):
        return self.__settings.values()

    def save_settings(self, values):
        self.__settings.save(values)

    def restart_app(self):
        logger.warning("restart requested")
        self.__restart_app()
