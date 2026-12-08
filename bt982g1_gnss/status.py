# SPDX-License-Identifier: MulanPSL-2.0
"""GNSS status payloads.

The typed fields follow the canonical gnss/msg/GnssStatus message (contract
robonix/primitive/gnss/rtk_status, version 1); the JSON payload mirrors them
for the legacy String topic. Kept free of ROS imports so both can be tested
offline.
"""
from __future__ import annotations

import math

from .nmea import FIX_NAMES, STATE_NAMES

FIX_FRESH_S = 2.0

# Numeric values of the canonical gnss/msg/GnssStatus constants. Kept here so
# the field builder stays ROS-free; the values are fixed by contract version 1.
STATE_VALUES = {
    "NO_DATA": 0,
    "STALE": 1,
    "NO_FIX": 2,
    "SINGLE": 3,
    "DGPS": 4,
    "PPS": 5,
    "RTK_FIXED": 6,
    "RTK_FLOAT": 7,
    "DEAD_RECKONING": 8,
    "MANUAL": 9,
    "SIMULATION": 10,
    "UNKNOWN_QUALITY": 11,
}
QUALITY_UNKNOWN = -1
SATELLITES_UNKNOWN = 65535
COVARIANCE_SOURCE_UNKNOWN = 0
COVARIANCE_SOURCE_RECEIVER = 1
LINK_UP = 1
LINK_DOWN = 2
CORRECTION_UNKNOWN = 0
CORRECTION_DISABLED = 1
CORRECTION_DOWN = 2
CORRECTION_UP = 3


def _round(value, digits):
    if value is None:
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return round(value, digits) if math.isfinite(value) else None


def _stamp(value):
    """ROS stamp seconds as JSON number; never rounded (consumers key on it)."""
    if value is None:
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _finite(value) -> float:
    """Float value for typed messages; NaN when the value is missing."""
    if value is None or isinstance(value, bool):
        return math.nan
    try:
        value = float(value)
    except (TypeError, ValueError):
        return math.nan
    return value if math.isfinite(value) else math.nan


def _split_stamp(value) -> tuple[int, int] | None:
    """ROS stamp seconds -> (sec, nanosec) for builtin_interfaces/Time."""
    seconds = _stamp(value)
    if seconds is None or seconds < 0.0:
        return None
    sec = math.floor(seconds)
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec = 0
    return sec, nanosec


def _time_stamp(value) -> tuple[int, int] | None:
    """Exact (sec, nanosec) when a stamp tuple is available, else split a
    float stamp; None when neither is usable."""
    if isinstance(value, (tuple, list)) and len(value) == 2:
        sec, nanosec = value
        if (isinstance(sec, int) and not isinstance(sec, bool)
                and isinstance(nanosec, int) and not isinstance(nanosec, bool)
                and sec >= 0 and 0 <= nanosec < 1_000_000_000):
            return sec, nanosec
        return None
    return _split_stamp(value)


def _fix_stamp(snapshot: dict) -> tuple[int, int] | None:
    """Exact (sec, nanosec) of the latest published fix, else split seconds."""
    stamp = snapshot.get("fix_stamp")
    if isinstance(stamp, (tuple, list)) and len(stamp) == 2:
        sec, nanosec = stamp
        if (isinstance(sec, int) and isinstance(nanosec, int)
                and sec >= 0 and 0 <= nanosec < 1_000_000_000):
            return sec, nanosec
    return _split_stamp(snapshot.get("fix_stamp_s"))


def position_covariance(sigma) -> tuple[float, float, float] | None:
    """Map verified GST sigmas to NavSatFix diagonal variances (lon, lat, alt)."""
    if not isinstance(sigma, dict):
        return None
    try:
        values = [float(sigma[key]) for key in
                  ("longitude_sigma_m", "latitude_sigma_m", "altitude_sigma_m")]
    except (KeyError, TypeError, ValueError):
        return None
    if any(not math.isfinite(value) or value <= 0.0 for value in values):
        return None
    return tuple(value * value for value in values)


def solution_state(snapshot: dict) -> str:
    """String solution state shared by the typed and JSON payloads."""
    quality = snapshot["quality"]
    gga_age = snapshot.get("gga_age_s", snapshot["fix_age_s"])
    if quality is None:
        return "NO_DATA"
    if (not snapshot["serial_connected"] or gga_age is None
            or not math.isfinite(float(gga_age)) or gga_age > FIX_FRESH_S):
        return "STALE"
    return STATE_NAMES.get(quality, "UNKNOWN_QUALITY")


def build_gnss_status(snapshot: dict, ntrip: dict, frame_id: str) -> dict:
    """Field values for the canonical typed GnssStatus message.

    Floating-point fields use NaN, integer sentinels use their *_UNKNOWN
    value, text fields are empty and the sample stamps are exposed separately
    so the ROS bridge can fill std_msgs/Header and builtin_interfaces/Time.
    """
    quality = snapshot["quality"]
    velocity = snapshot.get("velocity") or {}
    state = solution_state(snapshot)
    ntrip_state = ntrip.get("state")
    if ntrip_state == "disabled":
        correction_state = CORRECTION_DISABLED
    elif ntrip_state == "up":
        correction_state = CORRECTION_UP
    elif ntrip_state in ("down", "auth-error"):
        correction_state = CORRECTION_DOWN
    else:
        correction_state = CORRECTION_UNKNOWN
    if isinstance(quality, bool) or not isinstance(quality, int) \
            or not -128 <= quality <= 127:
        receiver_quality = QUALITY_UNKNOWN
    else:
        receiver_quality = quality
    sats = snapshot.get("sats")
    if isinstance(sats, bool) or not isinstance(sats, int) or sats < 0:
        satellites = SATELLITES_UNKNOWN
    else:
        satellites = min(sats, SATELLITES_UNKNOWN - 1)
    sigma = snapshot.get("sigma")
    covariance_source = (COVARIANCE_SOURCE_RECEIVER
                         if position_covariance(sigma) is not None
                         else COVARIANCE_SOURCE_UNKNOWN)
    connected = snapshot["serial_connected"] is True
    fix_stamp = _fix_stamp(snapshot)
    velocity_stamp = _time_stamp(velocity.get("stamp"))
    if velocity_stamp is None:
        velocity_stamp = _split_stamp(velocity.get("stamp_s"))
    velocity_stamp_valid = bool(velocity_stamp is not None
                                and velocity.get("valid") is True
                                and velocity.get("fresh") is True)
    fix_utc = snapshot.get("fix_utc_time")
    velocity_matches_fix = bool(velocity_stamp_valid and fix_utc is not None
                                and velocity.get("utc_time") == fix_utc)
    solution_epoch_ms = snapshot.get("solution_epoch_ms")
    solution_epoch_valid = bool(fix_stamp is not None
                                and isinstance(solution_epoch_ms, int)
                                and not isinstance(solution_epoch_ms, bool)
                                and solution_epoch_ms >= 0)
    return {
        "frame_id": frame_id,
        "state": STATE_VALUES[state],
        "receiver_quality": receiver_quality,
        "fix_age_s": _finite(snapshot.get("fix_age_s")),
        "measurement_age_s": _finite(snapshot.get("measurement_age_s")),
        "satellites": satellites,
        "hdop": _finite(snapshot.get("hdop")),
        "differential_age_s": _finite(snapshot.get("diff_age_s")),
        "utc_time": snapshot.get("utc_time") or "",
        "fix_stamp": fix_stamp,
        "position_covariance_source": covariance_source,
        "link_state": LINK_UP if connected else LINK_DOWN,
        "link_error": "" if connected else (snapshot.get("serial_status") or ""),
        "correction_state": correction_state,
        "correction_age_s": _finite(ntrip.get("rtcm_age_s")),
        "corrections_fresh": ntrip.get("corrections_fresh") is True,
        "velocity_age_s": _finite(velocity.get("age_s")),
        "velocity_stamp": velocity_stamp,
        "velocity_stamp_valid": velocity_stamp_valid,
        "velocity_matches_fix": velocity_matches_fix,
        "speed_accuracy_mps": _finite(snapshot.get("speed_accuracy_mps")),
        "solution_epoch_ms": (solution_epoch_ms
                              if solution_epoch_valid else None),
        "solution_epoch_valid": solution_epoch_valid,
    }


def build_status(snapshot: dict, ntrip: dict, frame_id: str) -> dict:
    """Legacy JSON payload for the String topic; additive-only compatibility."""
    quality = snapshot["quality"]
    fix_age = snapshot["fix_age_s"]
    gga_age = snapshot.get("gga_age_s", fix_age)
    state = solution_state(snapshot)
    velocity = snapshot.get("velocity") or {}
    sigma = snapshot.get("sigma")
    covariance_source = "NMEA_GST" if position_covariance(sigma) is not None else "UNKNOWN"
    return {
        "timestamp_source": "HOST_SERIAL_RECEIVE",
        "serial_connected": snapshot["serial_connected"],
        "serial_status": snapshot["serial_status"],
        "serial_state": "OPEN" if snapshot["serial_connected"] else "DISCONNECTED",
        "serial_error": "" if snapshot["serial_connected"] else snapshot["serial_status"],
        "port": snapshot["port"],
        "baud": snapshot["baud"],
        "frame_id": frame_id,
        "state": state,
        "rtk_fixed": bool(state == "RTK_FIXED" and snapshot["valid"]),
        "receiver_quality": quality,
        "receiver_quality_name": FIX_NAMES.get(quality) if quality is not None else None,
        "fix_age_s": _round(fix_age, 3),
        "gga_age_s": _round(gga_age, 3),
        "valid_fix_age_s": _round(snapshot.get("valid_fix_age_s"), 3),
        "measurement_age_s": _round(snapshot["measurement_age_s"], 3),
        "fix_stamp_s": _stamp(snapshot.get("fix_stamp_s")),
        "utc_time": snapshot.get("utc_time"),
        "valid": snapshot["valid"],
        "lat": _round(snapshot["lat"], 9),
        "lon": _round(snapshot["lon"], 9),
        "alt_m": _round(snapshot["alt_m"], 3),
        "alt_ellipsoid_m": _round(snapshot.get("alt_ellipsoid_m"), 3),
        "sats": snapshot["sats"],
        "satellites": snapshot["sats"],
        "hdop": _round(snapshot["hdop"], 2),
        "diff_age_s": _round(snapshot["diff_age_s"], 2),
        "differential_age_s": _round(snapshot["diff_age_s"], 2),
        "speed_mps": _round(snapshot["speed_mps"], 3),
        "course_deg": _round(snapshot["course_deg"], 2),
        "velocity": {
            "source": velocity.get("source", "NMEA_RMC"),
            "fresh": velocity.get("fresh") is True,
            "age_s": _round(velocity.get("age_s"), 3),
            "utc_time": velocity.get("utc_time"),
            "stamp_s": _stamp(velocity.get("stamp_s")),
            "reference_frame": velocity.get("reference_frame", "ENU"),
            "covariance_known": False,
        },
        "position_covariance_source": covariance_source,
        "heading_deg": _round(snapshot["heading_deg"], 2),
        "heading_pitch_deg": _round(snapshot["heading_pitch_deg"], 2),
        "heading_source": snapshot["heading_source"],
        "counts": dict(snapshot["counts"]),
        "checksum_errors": snapshot["checksum_errors"],
        "bad_nmea": snapshot["checksum_errors"],
        "ntrip": dict(ntrip),
    }
