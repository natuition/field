class ApiError(Exception):
    """Refused request. Never reaches the state machine."""

    def __init__(self, status, code, message):
        super().__init__(message)
        self.status = status
        self.code = code
        self.message = message
