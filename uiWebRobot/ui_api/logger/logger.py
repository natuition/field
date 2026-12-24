import logging
import os
from datetime import datetime

COLORS = {
    "DEBUG": "\033[35m",
    "INFO": "\033[36m",
    "WARNING": "\033[33m",
    "ERROR": "\033[31m",
    "CRITICAL": "\033[41m",
    "RESET": "\033[0m",
}


class CustomFormatter(logging.Formatter):
    def __init__(self, tag: str):
        super().__init__()
        self.tag = tag

    def format(self, record):
        # Timestamp (Gunicorn style)
        created = datetime.fromtimestamp(record.created).astimezone()
        timestamp = created.strftime("[%Y-%m-%d %H:%M:%S %z]")

        pid = os.getpid()

        level = record.levelname
        color = COLORS.get(level, "")
        reset = COLORS["RESET"]

        message = record.getMessage()

        line = record.lineno  # line number of logging call

        return (
            f"{timestamp} [{pid}] [{color}{level}{reset}] [{self.tag}:{line}] {message}"
        )


class Logger:
    """Custom logger with color support and global log level configuration.

    Usage:
        ```python
        Logger.setLevel("DEBUG")  # Set global log level
        logger = Logger.create("MyTag")
        logger.info("This is an info message")
        ```
    """

    @staticmethod
    def setLevel(level):
        """Set the global log level for all loggers."""
        if isinstance(level, str):
            level = getattr(logging, level.upper(), logging.INFO)
        logging.getLogger().setLevel(level)

    @staticmethod
    def create(tag: str):
        """Create a logger with the specified tag. The tag will be included in all log messages from this logger."""
        logger = logging.getLogger(tag)
        if not logger.hasHandlers():
            handler = logging.StreamHandler()
            handler.setFormatter(CustomFormatter(tag))
            logger.addHandler(handler)
        return logger
