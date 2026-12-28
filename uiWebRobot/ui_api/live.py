"""Turns the events already sent to the legacy page into the API live feed.

The state machine and main.py keep emitting exactly what they emit today. Each
event goes to the legacy page first, then a cleaned copy goes to the API clients.
"""
import json
import threading
import time

from .logger import Logger

logger = Logger.create("UiApiLive")


class LiveFeed:

    def __init__(self, socketio, namespace):
        self.__send = socketio.emit
        self.__namespace = namespace
        self.__lock = threading.Lock()
        self.__voltage = None
        self.__voltage_source = "ui"
        self.__gps = None
        self.__gps_time = None
        self.__recording = False
        self.__work_ready = False
        self.__track = []
        self.__previous = []
        self.__instructions = []
        self.__handlers = {
            ("/voltage", "update"): self.__on_voltage,
            ("/gps", "updateGPSQuality"): self.__on_gps,
            ("/map", "updatePath"): self.__on_path,
            ("/map", "updateLastPath"): self.__on_previous_path,
            ("/map", "updateDisplayInstructionPath"): self.__on_instructions,
            ("/map", "newField"): self.__on_field,
            ("/server", "statistics"): self.__on_statistics,
            ("/broadcast", "notification"): self.__on_notification,
            ("/button", "start_main"): self.__on_work,
            ("/button", "continue_main"): self.__on_work,
            ("/button", "stop"): self.__on_stop,
        }
        socketio.emit = self.__tap

    def __tap(self, event, *args, **kwargs):
        result = self.__send(event, *args, **kwargs)
        handler = self.__handlers.get((kwargs.get("namespace"), event))
        if handler is not None:
            try:
                handler(args[0] if args else None)
            except Exception as error:
                # The live copy must never disturb the robot.
                logger.warning("event %s not relayed: %s", event, error)
        return result

    def publish(self, event, data):
        self.__send(event, data, namespace=self.__namespace)

    # What a page that just connected needs to know

    @property
    def work_ready(self):
        return self.__work_ready

    def telemetry(self):
        with self.__lock:
            gps = None
            if self.__gps is not None:
                gps = {"quality": self.__gps, "age": round(time.monotonic() - self.__gps_time, 1)}
            return {"voltage": self.__voltage, "gps": gps}

    def tracks(self):
        with self.__lock:
            return {"track": list(self.__track), "previous": self.__previous,
                    "instructions": self.__instructions}

    # Legacy events

    def __on_voltage(self, data):
        if data in ("Main", "NotMain"):
            self.__voltage_source = "main" if data == "Main" else "ui"
            return
        status, value = "unknown", None
        if data == "Bumper":
            status = "bumper"
        elif data == "Reseting":
            status = "resetting"
        elif isinstance(data, (int, float)):
            status, value = "ok", data
        voltage = {"status": status, "value": value, "source": self.__voltage_source}
        with self.__lock:
            self.__voltage = voltage
        self.publish("voltage", voltage)

    def __on_gps(self, data):
        quality = int(data)
        with self.__lock:
            self.__gps = quality
            self.__gps_time = time.monotonic()
        self.publish("gps", {"quality": quality})

    def __on_path(self, data):
        coordinates, quality = json.loads(data)
        if not coordinates:
            return
        with self.__lock:
            recording = self.__recording
            if recording:
                self.__track = coordinates
        # Only the new point: the legacy event repeats the whole path every second.
        self.publish("position", {"point": coordinates[-1], "quality": quality,
                                  "index": len(coordinates) if recording else None})

    def __on_previous_path(self, data):
        with self.__lock:
            self.__previous = json.loads(data)
        self.publish("previous_track", self.__previous)

    def __on_instructions(self, data):
        with self.__lock:
            self.__instructions = json.loads(data)
        self.publish("instructions", self.__instructions)

    def __on_field(self, data):
        data = json.loads(data)
        if "fields_list" in data:
            self.publish("fields_changed", {"current": data["current_field_name"] or None})
        else:
            self.publish("field_draft", {"points": data["field"]})

    def __on_statistics(self, data):
        # The actuator screening uses the same event name with another content.
        if "weeds" in data:
            self.publish("statistics", data)

    def __on_notification(self, data):
        self.publish("notification", data)

    def __reset_work(self, recording):
        with self.__lock:
            self.__recording = recording
            self.__track = []
            self.__previous = []
            self.__instructions = []

    def __on_work(self, data):
        if data["status"] == "pushed":
            self.__work_ready = False
            self.__reset_work(True)
        elif data["status"] == "finish":
            self.__work_ready = True
            self.publish("work_started", {
                "first_point_no_extractions": bool(data.get("first_point_no_extractions"))})

    def __on_stop(self, data):
        if data["status"] == "finish":
            self.__work_ready = False
            self.__reset_work(False)
