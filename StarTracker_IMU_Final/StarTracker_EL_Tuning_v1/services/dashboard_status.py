"""Read-only status snapshot for the web dashboard.

Plain Python (no Flask) so it can be tested without the web server. Every
field is read defensively: the dashboard must never raise into, or lock, the
tracking threads.
"""

import math
from datetime import datetime, timezone

import config


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value) if math.isfinite(value) else None


def _wrapped_difference(target, current):
    if target is None or current is None:
        return None
    return (target - current + 180.0) % 360.0 - 180.0


def _pointing(motor):
    target_alt = _number(getattr(motor, "target_alt", None))
    current_alt = _number(getattr(motor, "current_alt", None))
    target_az = _number(getattr(motor, "target_az", None))
    current_az = _number(getattr(motor, "current_az", None))
    error_alt = None if target_alt is None or current_alt is None else target_alt - current_alt
    return {"target_alt": target_alt, "current_alt": current_alt, "error_alt": error_alt,
            "target_az": target_az, "current_az": current_az,
            "error_az": _wrapped_difference(target_az, current_az),
            "alt_tolerance": float(config.IMU_TRACKING_PID["tolerance"]),
            "az_tolerance": float(config.ANGLE_TOLERANCE)}


def _imu(motor):
    imu = getattr(motor, "imu_feedback", None)
    if imu is None:
        return {"enabled": False}
    return {"enabled": True,
            "fault": getattr(imu, "fault", None),
            "recovering": getattr(imu, "recovery_started", None) is not None,
            "recovery_cause": getattr(imu, "recovery_cause", None),
            "deadline_events": int(getattr(imu, "deadline_events", 0)),
            "jump_events": int(getattr(imu, "jump_events", 0)),
            "recovery_successes": int(getattr(imu, "recovery_successes", 0)),
            "recovery_failures": int(getattr(imu, "recovery_failures", 0))}


def _session(tracking, event_limit):
    logger = getattr(tracking, "logger", None)
    snapshot = getattr(logger, "snapshot", None)
    if snapshot is None:
        return None
    try:
        return snapshot(event_limit)
    except Exception as error:
        return {"error": str(error)}


def build_status(tracking, camera, settings, event_limit=12):
    state = getattr(getattr(tracking, "state", None), "get_state", lambda: None)()
    motor = getattr(tracking, "motor", None)
    progress = getattr(tracking, "sequence_progress", None)
    streaming = getattr(camera, "is_streaming", None)
    return {
        "time_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "state": getattr(state, "name", None),
        "tracking": bool(getattr(tracking, "is_tracking", False)),
        "capture_completed": bool(getattr(tracking, "capture_completed", False)),
        "stop_reason": getattr(tracking, "stop_reason", None),
        "target": {"ra": _number(getattr(tracking, "target_ra", None)),
                   "dec": _number(getattr(tracking, "target_dec", None))},
        "pointing": _pointing(motor) if motor is not None else None,
        "imu": _imu(motor) if motor is not None else {"enabled": False},
        "corrections": {"count": int(getattr(tracking, "correction_count", 0)),
                        "consecutive_failures": int(getattr(tracking, "consecutive_correction_failures", 0)),
                        "max_consecutive_failures": int(config.MAX_CONSECUTIVE_CORRECTION_FAILURES)},
        "sequence": dict(progress) if progress else None,
        "settings": settings.snapshot() if settings is not None else None,
        "camera": {"streaming": bool(streaming()) if callable(streaming) else False},
        "session": _session(tracking, event_limit),
    }
