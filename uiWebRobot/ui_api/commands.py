"""Runs commands one at a time.

The state machine has no lock and some transitions last several seconds. A command
that arrives meanwhile is refused, except the stop, which waits for its turn.
"""
import threading
from collections import deque

from .errors import ApiError
from .logger import Logger

logger = Logger.create("UiApiCommands")

# While one of these runs, a stop is kept even if nothing moves yet.
STARTING = ("start", "continue", "create_field")


class CommandRunner:

    ACQUIRE_TIMEOUT = 1
    JOYSTICK_TIMEOUT = 0.5

    def __init__(self, backend):
        self.__backend = backend
        self.__lock = threading.Lock()
        self.__busy = None
        self.__stop_guard = threading.Lock()
        self.__stop_pending = False
        self.__stop_ids = deque(maxlen=50)
        self.__joystick_guard = threading.Lock()
        self.__joystick = (0, 0)
        self.__joystick_sequence = {}

    @property
    def busy(self):
        return self.__busy

    def __acquire(self, name):
        if self.__busy is not None or not self.__lock.acquire(timeout=self.ACQUIRE_TIMEOUT):
            raise ApiError(409, "busy", "command in progress: {}".format(self.__busy))
        self.__busy = name

    def __release(self):
        self.__busy = None
        self.__lock.release()

    def run(self, name, check, action):
        """Short command: the answer carries the result."""
        self.__acquire(name)
        try:
            check()
            return action()
        finally:
            self.__release()

    def start(self, name, check, action):
        """Long command: answers at once, progress comes with the state."""
        self.__acquire(name)
        try:
            check()
            thread = threading.Thread(target=self.__background, args=(name, action),
                                      name="ui_api_" + name, daemon=True)
            thread.start()
        except BaseException:
            self.__release()
            raise

    def __background(self, name, action):
        try:
            logger.info("%s", name)
            action()
        except Exception as error:
            logger.error("%s failed: %s", name, error)
        finally:
            self.__release()

    def stop(self, request_id=None):
        with self.__stop_guard:
            if request_id is not None:
                # The page may send the same stop by Socket.IO, then by HTTP.
                if request_id in self.__stop_ids:
                    return "duplicate"
                self.__stop_ids.append(request_id)
            decision = self.__backend.stop_decision()
            if decision == "halt":
                self.__backend.halt()
                return "halted"
            if self.__stop_pending or decision == "stopping":
                return "already_stopping"
            if decision == "nothing" and self.__busy not in STARTING:
                return "not_running"
            self.__stop_pending = True
        threading.Thread(target=self.__run_stop, name="ui_api_stop", daemon=True).start()
        return "accepted"

    def __run_stop(self):
        with self.__lock:
            self.__busy = "stop"
            try:
                if self.__backend.stop_decision() == "stop":
                    logger.info("stop")
                    self.__backend.stop()
            except Exception as error:
                logger.error("stop failed: %s", error)
            finally:
                self.__busy = None
                self.__stop_pending = False

    def joystick(self, client, x, y, sequence=None):
        with self.__joystick_guard:
            if sequence is not None:
                if sequence <= self.__joystick_sequence.get(client, -1):
                    return
                self.__joystick_sequence[client] = sequence
            self.__joystick = (x, y)
        if not self.__lock.acquire(timeout=self.JOYSTICK_TIMEOUT):
            return
        try:
            # Always the newest order: waiting messages may wake up in any order.
            self.__backend.joystick(*self.__joystick)
        finally:
            self.__lock.release()

    def forget(self, client):
        with self.__joystick_guard:
            self.__joystick_sequence.pop(client, None)
