"""What replaces the VESC, the Smoothie, the GPS and the battery."""
import math
import random
import threading
import time

from . import geometry

START = [46.60000, 2.40000]  # open country, not a customer zone
MAX_SPEED = 1.0  # m/s, SI_SPEED_UI
A_MAX = 11
LOW_VOLTAGE = 21.0


class Clock:
    """Every duration of the robot, divided by `scale` in the tests."""

    def __init__(self, scale=1.0):
        self.scale = scale

    def sleep(self, seconds):
        time.sleep(seconds / self.scale)

    def now(self):
        return time.monotonic() * self.scale


class Engine:
    """The part of VescAdapterV4 that the API may call."""

    PROPULSION_KEY = 1

    def __init__(self, hardware):
        self.__hardware = hardware

    def stop_moving(self, engine_key):
        self.__hardware.stop()


class Hardware:

    TICK = 0.05

    def __init__(self, clock):
        self.clock = clock
        self.engine = Engine(self)
        self.bumper = False
        self.gps_lost = False
        self.low_battery = False
        self.stuck = False
        self.reset()
        threading.Thread(target=self.__run, name="hardware", daemon=True).start()

    def reset(self):
        self.position = list(START)
        self.heading = 90.0
        self.speed = 0.0
        self.target_speed = 0.0
        self.steering = 0.0
        self.battery = 26.0
        self.bumper = self.gps_lost = self.low_battery = self.stuck = False

    def set_speed(self, speed):
        self.target_speed = speed

    def stop(self):
        self.target_speed = 0.0
        self.speed = 0.0

    def steer(self, angle):
        """Negative is right, as in CreateFieldState.manoeuvre."""
        self.steering = max(-A_MAX, min(A_MAX, angle))

    def voltage(self):
        if self.bumper:
            return 0.5
        if self.low_battery:
            return LOW_VOLTAGE
        return self.battery - abs(self.speed) * 0.5

    def gps(self):
        """[latitude, longitude, quality], or None when the GPS is silent."""
        if self.gps_lost:
            return None
        noise = [random.gauss(0, 0.005) / geometry.METRES_PER_DEGREE for _ in range(2)]
        return [self.position[0] + noise[0], self.position[1] + noise[1], "4"]

    def __run(self):
        last = self.clock.now()
        while True:
            time.sleep(self.TICK)
            now = self.clock.now()
            elapsed, last = now - last, now
            if self.bumper:
                self.speed = 0.0  # the bumper cuts the power
                continue
            # Same order of magnitude as the smooth start: full speed in 0.6 s
            step = elapsed * MAX_SPEED / 0.6
            gap = self.target_speed - self.speed
            self.speed += max(-step, min(step, gap))
            self.battery = max(22.0, self.battery - elapsed * 0.0002)
            if self.stuck or not self.speed:
                continue
            turn = math.degrees(self.speed * math.tan(math.radians(self.steering * 2.5)))
            self.heading = (self.heading - turn * elapsed) % 360
            self.position = geometry.destination(self.position, self.heading, self.speed * elapsed)
