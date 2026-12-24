# The Python and Flask versions of the robots, without any of their hardware.
FROM python:3.6
RUN useradd -m violette && pip install --no-cache-dir \
    Flask==2.0.3 Flask-SocketIO==4.3.2 Werkzeug==2.0.3 Jinja2==3.0.3 MarkupSafe==2.0.1 itsdangerous==2.0.1 click==8.0.4 \
    python-engineio==3.14.2 python-socketio==4.6.1 requests websocket-client python-dotenv posix_ipc==1.0.5 \
    numpy scipy haversine psutil pyserial pytz
COPY tests/robot/fake/sudo /usr/local/bin/sudo
RUN chmod +x /usr/local/bin/sudo
COPY . /src
WORKDIR /src
CMD ["python", "-m", "unittest", "-v", "tests.robot.test_robot"]
