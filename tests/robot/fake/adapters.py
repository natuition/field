"""Hardware of the robot, without hardware. test_robot.py checks it against the real adapters.py.

Orders go to $FAKE_DIR/actions. $FAKE_DIR/faults, one word per line, gives the faults.
"""
import math
import os
import threading
import time

FAKE_DIR = os.environ["FAKE_DIR"]
RPM_PER_METRE = -14285
SPEED = 20  # the robot goes that much faster than the real one
METRE = 1 / 111320.0  # in degrees of latitude


def note(text):
    with open(os.path.join(FAKE_DIR, "actions"), "a") as file:
        file.write(text + "\n")


def fault(name):
    try:
        with open(os.path.join(FAKE_DIR, "faults")) as file:
            return name in file.read().split()
    except OSError:
        return False


class World:
    """Where the robot is. It only goes north."""

    def __init__(self):
        self.lock = threading.Lock()
        self.latitude, self.rpm, self.time = 48.0, 0, time.time()

    def update(self, rpm=None):
        with self.lock:
            now = time.time()
            if not fault("blocked"):
                self.latitude += self.rpm / RPM_PER_METRE * SPEED * (now - self.time) * METRE
            self.time = now
            if rpm is not None and rpm != self.rpm:
                self.rpm = rpm
                note("wheels {}".format("stopped" if rpm == 0 else "forward" if rpm < 0 else "backward"))
            return self.latitude


WORLD = World()


class SmoothieAdapter:
    RESPONSE_OK = "ok\r\n"
    opened = 0

    def __init__(self, smoothie_host, calibration_at_init=True):
        # Two connections at once would mix their answers on the serial port
        assert SmoothieAdapter.opened == 0, "smoothie opened twice"
        SmoothieAdapter.opened += 1
        self.__open = True

    def __check(self):
        assert self.__open, "smoothie used after disconnect"

    def disconnect(self):
        self.__check()
        self.__open = False
        SmoothieAdapter.opened -= 1

    def ext_calibrate_cork(self):
        self.__check()
        if fault("cork"):
            raise RuntimeError("Couldn't calibrate X axis, smoothie response:\nerror")
        note("cork calibrated")
        return self.RESPONSE_OK

    def ext_cork_up(self):
        self.__check()
        note("cork up")
        return self.RESPONSE_OK

    def custom_move_to(self, *, X_F=None, Y_F=None, Z_F=None, A_F=None, B_F=None, C_F=None,
                       X=None, Y=None, Z=None, A=None, B=None, C=None):
        self.__check()
        if A is not None:
            note("steering {:.1f}".format(A))
        return self.RESPONSE_OK

    def custom_move_for(self, *, X_F=None, Y_F=None, Z_F=None, A_F=None, B_F=None, C_F=None,
                        X=None, Y=None, Z=None, A=None, B=None, C=None):
        self.__check()
        note("cork moved X={} Y={} Z={}".format(X, Y, Z))
        return self.RESPONSE_OK

    def wait_for_all_actions_done(self):
        self.__check()
        return self.RESPONSE_OK

    def freewheels(self):
        self.__check()
        note("wheels released")

    def tighten_wheels(self):
        self.__check()
        note("wheels tightened")


class VescAdapterV4:
    PROPULSION_KEY = 0
    opened = 0

    def __init__(self, ser_port, ser_baudrate, alive_freq, check_freq, stopper_check_freq, logger_full):
        assert VescAdapterV4.opened == 0, "vesc opened twice"
        VescAdapterV4.opened += 1
        self.__open, self.__target, self.__moving = True, 0, False

    def __check(self):
        assert self.__open, "vesc used after close"

    def __drive(self):
        WORLD.update(self.__target if self.__moving else 0)

    def close(self):
        self.stop_moving(self.PROPULSION_KEY)
        self.__open = False
        VescAdapterV4.opened -= 1

    def set_target_rpm(self, rpm, engine_key):
        self.__check()
        self.__target = rpm
        self.__drive()

    def set_current_rpm(self, rpm, engine_key):
        self.__check()

    def set_time_to_move(self, time_to_move, engine_key):
        self.__check()

    def start_moving(self, engine_key, smooth_acceleration=False, smooth_deceleration=False):
        self.__check()
        self.__moving = True
        self.__drive()

    def stop_moving(self, engine_key):
        self.__check()
        self.__moving = False
        self.__drive()

    def wait_for_stop(self, engine_key):
        self.__check()

    def get_sensors_data(self, report_field_names, engine_key):
        self.__check()
        time.sleep(0.1)
        return {"input_voltage": 3.0 if fault("bumper") else 25.4}

    def get_sensors_data_of_can_id(self, report_field_names, can_id):
        self.__check()
        return {name: 1.0 for name in report_field_names}


class GPSUbloxAdapterWithoutThread:

    def __init__(self, ser_port, ser_baudrate, last_pos_count):
        pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        pass

    def close(self):
        pass

    def get_fresh_position(self):
        time.sleep(0.05)
        # Indoors the robot never has RTK
        return [WORLD.update(), 2.0, "1" if fault("no_rtk") else "4"]

    def get_last_position(self):
        return self.get_fresh_position()


class GPSUbloxAdapter(GPSUbloxAdapterWithoutThread):
    pass
