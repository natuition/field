"""Starts the real uiWebRobot/application.py on the fake hardware, with shorter waits."""
import os
import sys
import time
import types

sys.path.append("..")
real_sleep = time.sleep
time.sleep = lambda seconds: real_sleep(seconds if seconds < 1 else seconds / 5)
for name in ("cv2", "detection"):
    sys.modules[name] = types.ModuleType(name)

import adapters
import utility

utility.get_smoothie_vesc_addresses = lambda: {"smoothie": "fake", "vesc": "fake"}
utility.life_line_reset = lambda: adapters.note("life line reset")

import application

application.main()
