"""Routes and Socket.IO handlers. See docs/ui-api.md."""
import functools
import json
import os
import threading
import time

from flask import request, redirect, send_from_directory
from werkzeug.exceptions import HTTPException

from . import settings_schema
from .commands import CommandRunner
from .errors import ApiError
from .live import LiveFeed
from .logger import Logger

API_VERSION = "v1"
NAMESPACE = "/api/v1"
UI_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ui")

logger = Logger.create("UiApi")


class UiApi:

    WATCH_PERIOD = 0.1

    def __init__(self, app, socketio, backend, allowed_origins=()):
        self.__app = app
        self.__backend = backend
        self.__allowed_origins = tuple(allowed_origins)
        self.__live = LiveFeed(socketio, NAMESPACE)
        self.__runner = CommandRunner(backend)
        self.__add_routes()
        self.__add_socket_handlers(socketio)
        threading.Thread(target=self.__watch, name="ui_api_watch", daemon=True).start()

    @property
    def busy(self):
        return self.__runner.busy

    # Plumbing

    def __json(self, data, status=200):
        response = self.__app.response_class(
            json.dumps(data), status=status, mimetype="application/json")
        response.headers["Cache-Control"] = "no-store"
        return response

    def __guard(self, view):
        """An unexpected failure must not reach application.handle_exception,
        which puts the whole robot in ErrorState."""
        @functools.wraps(view)
        def wrapped(*args, **kwargs):
            try:
                return view(*args, **kwargs)
            except ApiError as error:
                return self.__json({"error": {"code": error.code, "message": error.message}},
                                   error.status)
            except HTTPException:
                raise
            except Exception as error:
                logger.error("%s %s: %s: %s", request.method, request.path,
                             type(error).__name__, error)
                return self.__json({"error": {"code": "internal", "message": "internal error"}}, 500)
        return wrapped

    @staticmethod
    def __body():
        # A page from another site cannot send this content type without CORS approval.
        if not request.is_json:
            raise ApiError(415, "json_required", "Content-Type must be application/json")
        body = request.get_json(silent=True)
        if not isinstance(body, dict):
            raise ApiError(400, "bad_json", "a JSON object is required")
        return body

    def __add_routes(self):
        routes = [
            ("GET", "/state", self.get_state),
            ("GET", "/languages", self.get_languages),
            ("GET", "/languages/<language>", self.get_language),
            ("GET", "/fields", self.get_fields),
            ("DELETE", "/fields", self.delete_field),
            ("PUT", "/fields/current", self.put_current_field),
            ("POST", "/fields/draft", self.post_draft),
            ("PATCH", "/fields/draft", self.patch_draft),
            ("POST", "/fields/draft/validate", self.post_validate_draft),
            ("GET", "/track", self.get_track),
            ("GET", "/settings", self.get_settings),
            ("PATCH", "/settings", self.patch_settings),
            ("PUT", "/wheels", self.put_wheels),
            ("POST", "/checklist/validate", self.post_checklist),
            ("POST", "/commands/start", self.post_start),
            ("POST", "/commands/continue", self.post_continue),
            ("POST", "/commands/stop", self.post_stop),
            ("POST", "/commands/demo-resume", self.post_demo_resume),
            ("POST", "/system/restart-app", self.post_restart_app),
        ]
        for method, path, view in routes:
            self.__app.add_url_rule("/api/" + API_VERSION + path, "ui_api_" + view.__name__,
                                    self.__guard(view), methods=[method])
        self.__add_page()
        if self.__allowed_origins:
            self.__app.after_request(self.__add_cors)

    def __add_page(self):
        self.__app.add_url_rule("/", "ui_page", lambda: self.get_page("index.html"))
        # One route per file: the page shares the root with the routes of application.py.
        for folder, _, names in os.walk(UI_DIR):
            for name in names:
                path = os.path.relpath(os.path.join(folder, name), UI_DIR).replace(os.sep, "/")
                self.__app.add_url_rule("/" + path, "ui_page_" + path.replace(".", "_"),
                                        functools.partial(self.get_page, path))
        # Former addresses
        self.__app.add_url_rule("/ui/", "ui_page_former", lambda: redirect("/"))
        self.__app.add_url_rule("/setting", "ui_page_setting", lambda: redirect("/settings.html"))

    def __add_cors(self, response):
        origin = request.headers.get("Origin")
        if origin in self.__allowed_origins and request.path.startswith("/api/"):
            response.headers["Access-Control-Allow-Origin"] = origin
            response.headers["Access-Control-Allow-Methods"] = "GET, POST, PUT, PATCH, DELETE"
            response.headers["Access-Control-Allow-Headers"] = "Content-Type"
            response.headers["Vary"] = "Origin"
        return response

    @staticmethod
    def get_page(name):
        response = send_from_directory(UI_DIR, name)
        if name.endswith(".js"):
            response.headers["Content-Type"] = "application/javascript; charset=utf-8"
        response.headers["Cache-Control"] = "no-cache"
        return response

    # Socket.IO

    def __add_socket_handlers(self, socketio):
        socketio.on_event("connect", self.on_connect, namespace=NAMESPACE)
        socketio.on_event("disconnect", self.on_disconnect, namespace=NAMESPACE)
        socketio.on_event("joystick", self.on_joystick, namespace=NAMESPACE)
        socketio.on_event("stop", self.on_stop, namespace=NAMESPACE)

    def on_connect(self):
        pass

    def on_disconnect(self):
        self.__runner.forget(request.sid)

    def on_joystick(self, data):
        try:
            x, y = (max(-100, min(100, int(data[axis]))) for axis in ("x", "y"))
            sequence = data.get("seq")
            if sequence is not None:
                sequence = int(sequence)
        except (KeyError, TypeError, ValueError, AttributeError, OverflowError):
            return
        self.__runner.joystick(request.sid, x, y, sequence)

    def on_stop(self, data=None):
        request_id = data.get("id") if isinstance(data, dict) else None
        return {"status": self.__runner.stop(request_id)}

    def __watch(self):
        last = None
        while True:
            time.sleep(self.WATCH_PERIOD)
            try:
                signature = (self.__backend.signature(), self.__runner.busy, self.__live.work_ready)
                if signature != last:
                    self.__live.publish("state", self.__state())
                    last = signature
            except Exception as error:
                logger.warning("state not sent: %s", error)
                time.sleep(1)

    # Reading

    def __state(self):
        state = {"api": API_VERSION}
        state.update(self.__backend.describe())
        state["busy"] = self.__runner.busy
        state["work_ready"] = self.__live.work_ready
        state["telemetry"] = self.__live.telemetry()
        return state

    def get_state(self):
        state = self.__state()
        # Served by another program, on the same machine as this one.
        state["camera_url"] = self.__backend.camera_url or \
            "http://{}:8080/video".format(request.host.rsplit(":", 1)[0])
        return self.__json(state)

    def get_languages(self):
        return self.__json({"languages": self.__backend.ui_languages["Supported Language"],
                            "current": self.__backend.language()})

    def get_language(self, language):
        texts = self.__backend.ui_languages
        if language not in texts["Supported Language"]:
            raise ApiError(404, "unknown_language", "unknown language")
        return self.__json({"language": language, "texts": {
            key: value.get(language, value.get("en", key))
            for key, value in texts.items() if isinstance(value, dict)}})

    def get_fields(self):
        return self.__json({"current": self.__backend.fields.current(),
                            "fields": self.__backend.fields.all()})

    def get_track(self):
        self.__backend.refresh_statistics()
        return self.__json(self.__live.tracks())

    # Zones

    def put_current_field(self):
        name = self.__backend.require_field(self.__body().get("name"))
        self.__runner.run("select_field", lambda: self.__backend.require("wait_working"),
                          lambda: self.__backend.select_field(name))
        return self.get_fields()

    def delete_field(self):
        name = self.__backend.require_field(request.args.get("name"))
        self.__runner.run("remove_field", lambda: self.__backend.require("wait_working"),
                          lambda: self.__backend.remove_field(name))
        return self.get_fields()

    def post_draft(self):
        length = self.__backend.require_length(self.__body().get("length"))
        self.__runner.start("create_field", lambda: self.__backend.require("wait_working"),
                            lambda: self.__backend.create_field(length))
        return self.__accepted()

    def patch_draft(self):
        length = self.__backend.require_length(self.__body().get("length"))
        self.__runner.run("modify_draft", self.__backend.require_draft,
                          lambda: self.__backend.modify_draft(length))
        return self.__json({"length": length})

    def post_validate_draft(self):
        body = self.__body()
        length = self.__backend.require_length(body.get("length"))
        name = self.__backend.require_field_name(body.get("name"))
        saved = self.__runner.run("validate_draft", self.__backend.require_draft,
                                  lambda: self.__backend.validate_draft(length, name))
        if saved is None:
            raise ApiError(422, "zone_refused", "the zone was not saved")
        return self.__json({"name": saved}, 201)

    # Settings

    def get_settings(self):
        return self.__json({"groups": settings_schema.describe(
            self.__backend.settings_values(), self.__backend.ui_languages["Supported Language"])})

    def patch_settings(self):
        try:
            values = settings_schema.merge(self.__backend.settings_values(), self.__body(),
                                           self.__backend.ui_languages["Supported Language"])
        except ValueError as error:
            raise ApiError(400, "bad_setting", str(error))
        self.__runner.run("save_settings", self.__backend.require_settings,
                          lambda: self.__backend.save_settings(values))
        return self.get_settings()

    # Commands

    def __accepted(self, status="accepted"):
        return self.__json({"status": status}, 202)

    def put_wheels(self):
        released = self.__body().get("released")
        if not isinstance(released, bool):
            raise ApiError(400, "bad_value", "released must be true or false")
        self.__runner.run("wheels", lambda: self.__backend.require("wait_working"),
                          lambda: self.__backend.set_wheels(released))
        return self.__json({"released": released})

    def post_checklist(self):
        strategy = self.__backend.require_strategy(self.__body().get("strategy"))
        self.__runner.start("checklist", lambda: self.__backend.require("check"),
                            lambda: self.__backend.validate_checklist(strategy))
        return self.__accepted()

    def __check_work(self):
        self.__backend.require("wait_working")
        if self.__backend.fields.current() is None:
            raise ApiError(409, "no_field", "no zone is selected")

    def post_start(self):
        self.__body()
        self.__runner.start("start", self.__check_work, self.__backend.start)
        return self.__accepted()

    def post_continue(self):
        self.__body()

        def check():
            self.__check_work()
            if self.__backend.controls()["continueButton"] is not True:
                raise ApiError(409, "wrong_state", "nothing to continue")
        self.__runner.start("continue", check, self.__backend.continue_work)
        return self.__accepted()

    def post_stop(self):
        # Never refused for a missing body: a stop must stay easy to send.
        body = request.get_json(silent=True) if request.is_json else None
        request_id = body.get("id") if isinstance(body, dict) else None
        return self.__accepted(self.__runner.stop(request_id))

    def post_demo_resume(self):
        self.__body()
        self.__backend.require("working")
        self.__backend.resume_demo()
        return self.__accepted()

    def post_restart_app(self):
        self.__body()

        def restart():
            time.sleep(0.5)  # lets the answer leave before the program is killed
            self.__backend.restart_app()
        threading.Thread(target=restart, name="ui_api_restart", daemon=True).start()
        return self.__accepted()


def register_ui_api(app, socketio, backend, allowed_origins=()):
    """Adds the API and the page to an existing Flask application."""
    return UiApi(app, socketio, backend, allowed_origins)
