"""Simulated states: same names, transitions, controls and events as state_machine/states.

The real Events and FrontEndObjects are used, so a new control breaks here first.
"""
import json
import os
import threading
from datetime import datetime, timezone
from urllib.parse import quote, unquote

from state_machine.Events import Events
from state_machine.FrontEndObjects import (AuditButtonState, ButtonState, FrontEndObjects,
                                           PhysicalBlocageFEO)

from . import geometry
from .hardware import A_MAX, MAX_SPEED

SLIDER_DEFAULT = 25
MINIMUM_SIZE_FIELD = 15
JOYSTICK_TIMEOUT = 1
PLANTS = ("Dandellion", "Plantain_great", "Plantain_narrowleaf", "Daisy")


def controls(field=ButtonState.DISABLE, start=ButtonState.DISABLE, resume=ButtonState.DISABLE,
             stop=ButtonState.NOT_HERE, wheel=ButtonState.NOT_HERE, remove=ButtonState.DISABLE,
             joystick=False, blocage=PhysicalBlocageFEO.DISABLE):
    return FrontEndObjects(fieldButton=field, startButton=start, continueButton=resume,
                           stopButton=stop, wheelButton=wheel, removeFieldButton=remove,
                           joystick=joystick, slider=SLIDER_DEFAULT, physicalBlocage=blocage,
                           audit=AuditButtonState.BUTTON_DISABLE)


class State:
    """`robot` is the SimulatedRobot of web.py."""

    def __init__(self, robot):
        self.robot = robot
        self.hardware = robot.hardware
        self.clock = robot.hardware.clock
        self.statusOfUIObject = controls()
        self.field = None
        self.alive = True
        self.__threads = []

    def background(self, target):
        thread = threading.Thread(target=target, daemon=True)
        self.__threads.append(thread)
        thread.start()

    def stop_threads(self):
        self.alive = False
        for thread in self.__threads:
            if thread is not threading.current_thread():
                thread.join()

    def emit(self, event, data, namespace):
        self.robot.socketio.emit(event, data, namespace=namespace, broadcast=True)

    def on_event(self, event):
        return self

    def on_socket_data(self, data):
        return self

    def getStatusOfControls(self):
        return self.statusOfUIObject

    def getField(self):
        return self.field

    # Same loops as utilsFunction.voltage_thread_tf and send_last_pos_thread_tf

    def send_voltage(self, source="NotMain", every=0.3):
        bumped = False
        while self.alive:
            voltage = self.hardware.voltage()
            self.emit("update", source, "/voltage")
            if voltage < 12:
                bumped = True
                self.emit("update", "Bumper", "/voltage")
            elif bumped:
                bumped = False
                self.emit("update", "Reseting", "/voltage")
                self.clock.sleep(5)
            else:
                self.emit("update", round(voltage * 2) / 2, "/voltage")
            self.clock.sleep(every)

    def send_position(self):
        while self.alive:
            position = self.hardware.gps()
            if position is not None:
                self.emit("updatePath", json.dumps([[[position[1], position[0]]], position[2]]), "/map")
                self.emit("updateGPSQuality", position[2], "/gps")
            self.clock.sleep(0.5)

    def send_fields(self):
        fields = self.robot.field_names()
        if fields:
            coordinates = self.robot.field_coordinates(self.robot.current_field())
            name = self.robot.current_field()
        else:
            coordinates, name = [], ""
        self.emit("newField", json.dumps({
            "field": coordinates, "other_fields": self.robot.other_fields(),
            "current_field_name": name, "fields_list": fields}), "/map")


class CheckState(State):

    def __init__(self, robot):
        super().__init__(robot)
        self.statusOfUIObject = {"checkbox": robot.checklist_done}
        self.background(self.send_voltage)

    def on_event(self, event):
        if event == Events.LIST_VALIDATION:
            self.emit("data", {"ACK": "list_validation"}, "/server")
            self.robot.checklist_done = True
            self.stop_threads()
            return WaitWorkingState(self.robot, startup=4)
        self.emit("reload", {}, "/broadcast")
        return self

    def on_socket_data(self, data):
        if data["type"] == "list_validation":
            with open(os.path.join(self.robot.root, "yolo", data["strategy"] + ".conf")):
                pass
        else:
            self.emit("reload", {}, "/broadcast")
        return self


class WaitWorkingState(State):

    def __init__(self, robot, create_field=False, startup=0):
        super().__init__(robot)
        self.can_go_setting = False
        self.hardware.set_speed(0)
        self.clock.sleep(startup)  # opening the VESC and calibrating the Smoothie
        self.statusOfUIObject = controls(
            field=ButtonState.ENABLE, start=ButtonState.ENABLE,
            resume=ButtonState.DISABLE if create_field else ButtonState.ENABLE,
            wheel=ButtonState.DISABLE, remove=ButtonState.ENABLE, joystick=True)
        self.last_joystick = self.clock.now()
        self.background(self.send_voltage)
        self.background(self.send_position)
        self.background(self.watch_joystick)
        self.can_go_setting = True
        self.robot.checklist_done = False

    def watch_joystick(self):
        while self.alive:
            if self.clock.now() - self.last_joystick > JOYSTICK_TIMEOUT:
                self.hardware.set_speed(0)
            self.clock.sleep(0.5)

    def on_event(self, event):
        self.can_go_setting = False
        self.stop_threads()
        if event == Events.CREATE_FIELD:
            return CreateFieldState(self.robot)
        if event == Events.START_MAIN:
            self.statusOfUIObject.startButton = ButtonState.CHARGING
            return StartingState(self.robot)
        if event == Events.CONTINUE_MAIN:
            self.statusOfUIObject.continueButton = ButtonState.CHARGING
            return ResumeState(self.robot)
        if event == Events.CLOSE_APP:
            return self
        self.hardware.stop()
        return ErrorState(self.robot)

    def on_socket_data(self, data):
        kind = data["type"]
        if kind == "joystick":
            self.last_joystick = self.clock.now()
            y = data["y"]
            self.hardware.steer(data["x"] * A_MAX / 100)
            # Same formula as the robot, backward is slower
            self.hardware.set_speed(
                (y / 100 * 0.9 + 0.1) * MAX_SPEED if y > 15 or y < -15 else 0)
            if self.statusOfUIObject.wheelButton:
                self.statusOfUIObject.wheelButton = ButtonState.DISABLE
                self.emit("wheel", "unrelease", "/button")
        elif kind == "getField":
            self.robot.select_field(data["field_name"])
            self.send_fields()
        elif kind == "removeField":
            self.robot.remove_field(data["field_name"])
            self.send_fields()
        elif kind == "wheel":
            released = data["status"] == "release"
            self.statusOfUIObject.wheelButton = ButtonState.ENABLE if released else ButtonState.DISABLE
            self.emit("wheel", "release" if released else "unrelease", "/button")
        return self


class CreateFieldState(State):

    def __init__(self, robot):
        super().__init__(robot)
        self.emit("field", {"status": "pushed"}, "/button")
        self.vesc_engine = self.hardware.engine
        self.point_a = self.point_b = None
        self.length = SLIDER_DEFAULT
        self.manoeuvre = False
        self.statusOfUIObject = controls(field=ButtonState.CHARGING, stop=ButtonState.ENABLE,
                                         joystick=True)

    def measure(self):
        """Average of 8 positions. Like the robot, waits forever without GPS."""
        points = []
        while len(points) < 8:
            if not self.alive:
                raise RuntimeError("restarted")
            position = self.hardware.gps()
            if position is not None:
                points.append(position)
            self.clock.sleep(0.2)
        return [sum(p[0] for p in points) / 8, sum(p[1] for p in points) / 8]

    def compute(self, length):
        self.length = float(length)
        self.statusOfUIObject.slider = self.length
        self.field = geometry.zone(self.point_a, self.point_b, self.length)
        points = [[lon, lat] for lat, lon in self.field]
        self.emit("newField", json.dumps({
            "field": points + points[:1], "other_fields": self.robot.other_fields(),
            "current_field_name": self.robot.current_field() or ""}), "/map")

    def do_manoeuvre(self):
        self.manoeuvre = True
        self.hardware.steer(0)
        self.hardware.set_speed(-MAX_SPEED)
        self.clock.sleep(3)
        self.hardware.stop()
        self.clock.sleep(1)
        self.hardware.steer(-A_MAX)
        self.hardware.set_speed(MAX_SPEED)
        self.clock.sleep(4)
        self.hardware.stop()
        self.hardware.steer(0)
        self.manoeuvre = False

    def on_event(self, event):
        if event == Events.STOP:
            self.emit("stop", {"status": "pushed"}, "/button")
            self.statusOfUIObject.fieldButton = ButtonState.NOT_HERE
            self.statusOfUIObject.stopButton = ButtonState.CHARGING
            self.hardware.stop()
            self.point_b = self.measure()
            self.compute(self.length)
            self.do_manoeuvre()
            self.statusOfUIObject.stopButton = ButtonState.NOT_HERE
            self.statusOfUIObject.fieldButton = ButtonState.VALIDATE
            self.emit("field", {"status": "finish"}, "/button")
            return self
        if event == Events.VALIDATE_FIELD:
            return self
        if event == Events.VALIDATE_FIELD_NAME:
            self.emit("field", {"status": "validate"}, "/button")
            return WaitWorkingState(self.robot, create_field=True)
        self.hardware.stop()
        return ErrorState(self.robot)

    def on_socket_data(self, data):
        kind = data["type"]
        if kind == "joystick":
            if self.statusOfUIObject.fieldButton != ButtonState.VALIDATE and not self.manoeuvre:
                self.hardware.steer(data["x"] / 2 * A_MAX / 100)
        elif kind == "create_field":
            self.length = float(data["value"])
            self.statusOfUIObject.slider = self.length
            self.point_a = self.measure()
            # Known problem of the robot, kept here: nothing but a stop ends this move
            self.hardware.set_speed(MAX_SPEED)
            self.emit("field", {"status": "inRun"}, "/button")
            self.statusOfUIObject.fieldButton = ButtonState.NOT_HERE
        elif kind in ("modifyZone", "validerZone"):
            self.compute(data["value"])
        elif kind == "validate_field_name":
            self.statusOfUIObject.fieldButton = ButtonState.CHARGING
            sides = zip(self.field, self.field[1:])
            if all(geometry.distance(p, q) >= MINIMUM_SIZE_FIELD for p, q in sides):
                self.robot.select_field(self.robot.save_field(data["name"], self.field))
                self.send_fields()
            else:
                self.emit("notification", {
                    "message_name": "not_a_good_zone",
                    "message": self.robot.text("working_zone_too_small")}, "/broadcast")
        return self


class StartingState(State):

    button = "startButton"
    message = "start_main"
    is_resume = False

    def __init__(self, robot, was_blocked=False):
        super().__init__(robot)
        self.was_blocked = was_blocked
        self.emit(self.message, {"status": "pushed"}, "/button")

    def on_event(self, event):
        if event == Events.CONFIG_IS_SET:
            return WorkingState(self.robot, self.is_resume, self.was_blocked)
        return ErrorState(self.robot)


class ResumeState(StartingState):

    button = "continueButton"
    message = "continue_main"
    is_resume = True


class Main:
    """What the user sees of main.py: it owns the robot until it is interrupted."""

    LOADING = 5
    SPEED = 0.6

    def __init__(self, state):
        self.state = state
        self.robot = state.robot
        self.hardware = state.hardware
        self.clock = state.clock
        self.interrupted = threading.Event()
        self.crashed = False
        threading.Thread(target=self.__run, name="main", daemon=True).start()

    def __run(self):
        if self.__wait(self.LOADING):
            self.__close()
            return
        self.state.on_main_start()
        path, index = geometry.spiral(self.robot.current_corners()), 0
        if self.state.isResume:
            index = min(self.robot.path_index, len(path) - 1)
        last_position = last_plants = self.clock.now()
        while not self.__wait(0.1):
            if self.crashed:
                break
            now = self.clock.now()
            position = self.hardware.gps()
            if position is None or self.hardware.bumper or index >= len(path):
                self.hardware.set_speed(0)
            else:
                here, target = self.hardware.position, path[index]
                if geometry.distance(here, target) < 0.5:
                    index += 1
                    self.robot.path_index = index
                else:
                    self.hardware.steer(0)
                    self.hardware.heading = geometry.azimuth(here, target)
                    self.hardware.set_speed(self.SPEED)
            if position is not None and now - last_position >= 1:
                last_position = now
                self.state.on_main_position(position)
            if self.hardware.speed and now - last_plants >= 4:
                last_plants = now
                self.state.on_main_plant()
        self.__close()

    def __wait(self, seconds):
        return self.interrupted.wait(seconds / self.clock.scale)

    def __close(self):
        self.hardware.stop()
        self.clock.sleep(1)
        if not self.crashed:
            self.state.on_main_stopping()


class WorkingState(State):

    def __init__(self, robot, isResume, was_blocked=False):
        super().__init__(robot)
        self.isResume = isResume
        self.was_blocked = was_blocked
        self.statusOfUIObject = controls(stop=ButtonState.ENABLE)
        if was_blocked:
            self.statusOfUIObject.physicalBlocage = PhysicalBlocageFEO.RELOADING
        if isResume:
            self.statusOfUIObject.continueButton = ButtonState.NOT_HERE
        else:
            self.statusOfUIObject.startButton = ButtonState.NOT_HERE
            robot.path_index = 0
            robot.previous_tracks = []
            robot.plants = {}
        self.allPath = []
        self.start_time = datetime.now(timezone.utc)
        self.blocked_points = 0
        self.main_stopped = threading.Event()
        self.listening = True
        self.main = Main(self)
        self.background(lambda: self.send_voltage("Main"))

    # Messages of main.py

    def on_main_start(self):
        if self.isResume:
            self.emit("updateLastPath", json.dumps(self.robot.previous_tracks), "/map")
        self.emit("start_main", {"status": "finish", "audit": False,
                                 "first_point_no_extractions": False}, "/button")
        if self.was_blocked:
            self.statusOfUIObject.physicalBlocage = PhysicalBlocageFEO.DISABLE
            self.emit("popup_modal_hide", {}, "/broadcast")
        if self.robot.config.DISPLAY_INSTRUCTION_PATH:
            path = geometry.spiral(self.robot.current_corners())[:8]
            self.emit("updateDisplayInstructionPath",
                      json.dumps([[lon, lat] for lat, lon in path]), "/map")

    def on_main_position(self, position):
        if not self.listening:
            return
        self.allPath.append([position[1], position[0]])
        self.emit("updatePath", json.dumps([self.allPath, position[2]]), "/map")
        self.emit("updateGPSQuality", position[2], "/gps")
        self.blocked_points = self.blocked_points + 1 if self.hardware.stuck else 0
        if self.blocked_points == 5:
            self.robot.send_event(Events.PHYSICAL_BLOCAGE)

    def on_main_plant(self):
        if self.listening:
            plant = PLANTS[len(self.allPath) % len(PLANTS)]
            self.robot.plants[plant] = self.robot.plants.get(plant, 0) + 1
            self.sendLastStatistics()

    def on_main_stopping(self):
        if self.listening:
            self.main_stopped.set()

    def sendLastStatistics(self):
        self.emit("statistics", {"weeds": self.robot.plants, "time": self.start_time.isoformat(),
                                 "previous_sessions_working_time": None}, "/server")

    def close_main(self):
        # Known problem of the robot, kept here: if main.py died without its
        # last message, this loop never ends.
        while not self.main_stopped.is_set():
            self.main.interrupted.set()
            self.clock.sleep(3)
        self.stop_threads()
        self.listening = False
        self.robot.previous_tracks = self.robot.previous_tracks + [self.allPath]

    def on_event(self, event):
        if event == Events.STOP:
            self.emit("stop", {"status": "pushed"}, "/button")
            self.statusOfUIObject.stopButton = ButtonState.CHARGING
            self.close_main()
            self.emit("stop", {"status": "finish"}, "/button")
            return WaitWorkingState(self.robot, startup=2)
        if event == Events.PHYSICAL_BLOCAGE:
            self.statusOfUIObject = controls(stop=ButtonState.CHARGING, joystick=True,
                                             blocage=PhysicalBlocageFEO.DETECTED)
            self.emit("stop", {"status": "physical_blocage"}, "/button")
            self.close_main()
            return PhysicalBlocageState(self.robot)
        # Known problem of the robot, kept here: main.py goes on working
        self.stop_threads()
        self.listening = False
        return ErrorState(self.robot)

    def on_socket_data(self, data):
        if data["type"] == "getStats":
            self.sendLastStatistics()
        elif data["type"] not in ("getInputVoltage", "getLastPath", "penetrometry_new_params"):
            self.stop_threads()
            self.listening = False
            return ErrorState(self.robot)
        return self


class PhysicalBlocageState(State):

    SPEED = 0.175
    DISTANCE = 5

    def __init__(self, robot):
        super().__init__(robot)
        self.statusOfUIObject = controls(joystick=True, blocage=PhysicalBlocageFEO.REVERSING)
        self.popup("reversing", "Physical_blocage_reversing", "alert-warning")
        self.emit("stop", {"status": "finish"}, "/button")
        self.start = self.hardware.position
        self.background(self.reverse)

    def popup(self, name, text, level):
        self.emit("popup_modal", {"message_name": name, "message": self.robot.text(text),
                                  "type_alert": level}, "/broadcast")

    def reverse(self):
        if not self.robot.stuck_for_good:
            self.hardware.stuck = False
        self.hardware.steer(0)
        self.hardware.set_speed(-self.SPEED)
        seconds = 0
        while self.alive:
            self.clock.sleep(1)
            seconds += 1
            if geometry.distance(self.start, self.hardware.position) > self.DISTANCE:
                self.hardware.stop()
                self.robot.send_event(Events.CONTINUE_MAIN)
                return
            if self.hardware.stuck and seconds >= 12:
                self.hardware.stop()
                self.robot.send_event(Events.ERROR)
                return

    def on_event(self, event):
        self.stop_threads()
        self.hardware.stop()
        if event == Events.CONTINUE_MAIN:
            self.popup("reloading", "Physical_blocage_reloading", "alert-success")
            return ResumeState(self.robot, was_blocked=True)
        self.statusOfUIObject = controls(joystick=True, blocage=PhysicalBlocageFEO.BLOCKED)
        self.popup("blocked", "Physical_blocage_blocked", "alert-danger")
        return self


class ErrorState(State):

    def __init__(self, robot, reason=None):
        super().__init__(robot)
        self.reason = reason
        self.emit("reload", {}, "/broadcast")

    def getReason(self):
        return self.reason


class StateMachine:
    """Same rules as state_machine/StateMachine.py, including its missing lock."""

    def __init__(self, robot, logger):
        self.robot = robot
        self.logger = logger
        self.currentState = CheckState(robot)

    def on_event(self, event):
        self.logger.info("%s received event %s", type(self.currentState).__name__, event)
        try:
            state = self.currentState.on_event(event)
        except Exception as error:
            self.logger.error("on_event: %s", error)
            state = ErrorState(self.robot, str(error))
        if isinstance(state, StartingState):
            state = state.on_event(Events.CONFIG_IS_SET)
        self.change_current_state(state)

    def on_socket_data(self, data):
        try:
            self.currentState = self.currentState.on_socket_data(data)
        except Exception as error:
            self.logger.error("on_socket_data: %s", error)
            self.change_current_state(ErrorState(self.robot, str(error)))

    def change_current_state(self, state):
        self.currentState = state
        self.logger.info("new state: %s", type(state).__name__)

    def getStatusOfControls(self):
        status = self.currentState.getStatusOfControls()
        return status if isinstance(status, dict) else status.to_json()

    def getField(self):
        return self.currentState.getField()


def field_file(name):
    return quote(name, safe="", encoding="utf-8") + ".txt"


def field_name(file_name):
    return unquote(file_name[:-len(".txt")], encoding="utf-8")
