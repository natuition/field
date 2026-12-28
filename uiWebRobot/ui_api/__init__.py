"""HTTP and Socket.IO API between the phone page and the robot.

The contract is described in docs/ui-api.md. Python 3.6 compatible.
"""
from .server import API_VERSION, NAMESPACE, register_ui_api

__all__ = ["API_VERSION", "NAMESPACE", "register_ui_api"]
