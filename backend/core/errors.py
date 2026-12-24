"""Errors shared by service owners and their HTTP consumers."""

class TeleoperationError(RuntimeError):
    """Raised when the teleoperation process cannot be managed."""


class TeleoperationStateError(TeleoperationError):
    """Raised when a start/stop request conflicts with the current state."""


class RobotServiceError(RuntimeError):
    """Raised when robot services cannot be read or changed."""


class RobotServiceBusyError(RobotServiceError):
    """Raised when another service request is still running."""


class RobotServiceProtectedError(RobotServiceError):
    """Raised when a protected service is selected."""
