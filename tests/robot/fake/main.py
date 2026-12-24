"""Stands for main.py: same messages to the interface, no work."""
import json
import os
import signal
import sys
import time

import posix_ipc

from config import config

FAKE_DIR = os.environ["FAKE_DIR"]
queue = posix_ipc.MessageQueue(config.QUEUE_NAME_UI_MAIN)
# The interface reads nothing before this one exists
posix_ipc.MessageQueue(config.PENETROMETRY_DATA_QUEUE_NAME, posix_ipc.O_CREAT)


def send(**message):
    queue.send(json.dumps(message))


def stop(*_):
    send(stopping=True)
    sys.exit()


signal.signal(signal.SIGINT, stop)
with open(os.path.join(FAKE_DIR, "actions"), "a") as file:
    file.write("main started, continue={}\n".format(config.CONTINUE_PREVIOUS_PATH))
time.sleep(0.5)
send(start=True)
send(input_voltage="Main")
latitude = 48.0
while True:
    send(last_gps=[latitude, 2.0, "4"])
    send(datacollector=[{"Daisy": 3}, {"Daisy": 2}, 12.0])
    send(input_voltage=25.4)
    with open(os.path.join(FAKE_DIR, "faults")) as file:
        if "blocked" not in file.read().split():
            latitude += 1 / 111320.0
    time.sleep(0.1)
