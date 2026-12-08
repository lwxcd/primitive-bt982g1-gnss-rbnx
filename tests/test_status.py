# SPDX-License-Identifier: MulanPSL-2.0
import json
import math

import pytest

from bt982g1_gnss.status import (build_gnss_status, build_status, position_covariance,
                                 COVARIANCE_SOURCE_RECEIVER, COVARIANCE_SOURCE_UNKNOWN,
                                 CORRECTION_DISABLED, CORRECTION_DOWN, CORRECTION_UP,
                                 LINK_DOWN, LINK_UP, QUALITY_UNKNOWN, SATELLITES_UNKNOWN)

NTRIP = {"state": "up", "rtcm_age_s": 0.5, "corrections_fresh": True}

SNAPSHOT = {
    "serial_connected": True,
    "serial_status": "open",
    "port": "/dev/rtk",
    "baud": 115200,
    "valid": True,
    "quality": 4,
    "fix_age_s": 0.123456,
    "gga_age_s": 0.123456,
    "valid_fix_age_s": 0.123456,
    "measurement_age_s": 0.2,
    "utc_time": "023034.00",
    "fix_stamp_s": 1731000000.55,
    "fix_stamp": (1731000000, 550000000),
    "fix_utc_time": "023034.00",
    "solution_epoch_ms": 9034000,
    "velocity": {
        "source": "NMEA_RMC",
        "valid": True,
        "fresh": True,
        "age_s": 0.13,
        "utc_time": "023034.00",
        "stamp_s": 1731000000.57,
        "stamp": (1731000000, 570000000),
        "reference_frame": "ENU",
        "covariance_known": False,
    },
    "sigma": {
        "utc_time": "023034.00",
        "latitude_sigma_m": 0.6,
        "longitude_sigma_m": 0.4,
        "altitude_sigma_m": 0.9,
    },
    "lat": 31.206434666,
    "lon": 121.4549545,
    "alt_m": 12.345,
    "alt_ellipsoid_m": 4.345,
    "sats": 28,
    "hdop": 0.6,
    "diff_age_s": 1.2,
    "speed_mps": 0.1,
    "course_deg": 45.0,
    "heading_deg": 90.5,
    "heading_pitch_deg": None,
    "heading_source": "THS",
    "counts": {"gga": 1, "rmc": 1, "vtg": 1, "gst": 1, "ths": 1, "tra": 0, "other": 0},
    "checksum_errors": 0,
}


def test_status_payload_provides_outdoor_map_fields():
    payload = build_status(SNAPSHOT, {"state": "up"}, "gnss_link")
    assert payload["receiver_quality"] == 4
    assert payload["receiver_quality_name"] == "RTK fixed"
    assert payload["state"] == "RTK_FIXED"
    assert payload["rtk_fixed"] is True
    assert payload["fix_age_s"] == 0.123
    assert payload["valid_fix_age_s"] == 0.123
    assert payload["measurement_age_s"] == 0.2
    assert payload["alt_ellipsoid_m"] == 4.345
    assert payload["valid"] is True
    assert payload["frame_id"] == "gnss_link"
    assert payload["ntrip"] == {"state": "up"}
    json.dumps(payload, allow_nan=False)


def test_status_payload_provides_localization_contract_fields():
    payload = build_status(SNAPSHOT, {"state": "up"}, "gnss_link")
    assert payload["fix_stamp_s"] == SNAPSHOT["fix_stamp_s"]
    assert payload["utc_time"] == "023034.00"
    assert payload["differential_age_s"] == 1.2
    assert payload["satellites"] == 28
    assert payload["serial_state"] == "OPEN"
    assert payload["velocity"] == {
        "source": "NMEA_RMC",
        "fresh": True,
        "age_s": 0.13,
        "utc_time": "023034.00",
        "stamp_s": SNAPSHOT["velocity"]["stamp_s"],
        "reference_frame": "ENU",
        "covariance_known": False,
    }
    assert payload["position_covariance_source"] == "NMEA_GST"
    json.dumps(payload, allow_nan=False)


@pytest.mark.parametrize("quality,connected,age,state", [
    (None, True, None, "NO_DATA"),
    (4, True, 3.0, "STALE"),
    (4, False, 0.1, "STALE"),
    (5, True, 0.1, "RTK_FLOAT"),
    (2, True, 0.1, "DGPS"),
    (0, True, 0.1, "NO_FIX"),
    (99, True, 0.1, "UNKNOWN_QUALITY"),
])
def test_status_state_gate(quality, connected, age, state):
    snapshot = {**SNAPSHOT, "quality": quality,
                "serial_connected": connected, "gga_age_s": age,
                "fix_age_s": age}
    payload = build_status(snapshot, {"state": "up"}, "gnss_link")
    assert payload["state"] == state
    expected_fixed = state == "RTK_FIXED" and snapshot["valid"]
    assert payload["rtk_fixed"] is expected_fixed


def test_status_passes_position_diff_velocity_source():
    snapshot = {**SNAPSHOT,
                "velocity": {**SNAPSHOT["velocity"], "source": "POSITION_DIFF"}}
    payload = build_status(snapshot, {"state": "up"}, "gnss_link")
    assert payload["velocity"]["source"] == "POSITION_DIFF"
    json.dumps(payload, allow_nan=False)


def test_rtk_fixed_requires_a_published_fix():
    snapshot = {**SNAPSHOT, "valid": False}
    payload = build_status(snapshot, {"state": "up"}, "gnss_link")
    assert payload["state"] == "RTK_FIXED"
    assert payload["rtk_fixed"] is False


def test_fix_age_tracks_latest_position_sample_even_without_fix():
    snapshot = {**SNAPSHOT, "valid": False, "quality": 0, "fix_age_s": 0.4,
                "gga_age_s": 0.4, "valid_fix_age_s": 5.0}
    payload = build_status(snapshot, {"state": "up"}, "gnss_link")
    assert payload["state"] == "NO_FIX"
    assert payload["fix_age_s"] == 0.4
    assert payload["valid_fix_age_s"] == 5.0


def test_position_covariance_uses_gst_or_stays_unknown():
    assert position_covariance(SNAPSHOT["sigma"]) == pytest.approx((0.16, 0.36, 0.81))
    assert position_covariance(None) is None
    assert position_covariance({**SNAPSHOT["sigma"], "longitude_sigma_m": 0.0}) is None
    payload = build_status({**SNAPSHOT, "sigma": None}, {"state": "up"}, "gnss_link")
    assert payload["position_covariance_source"] == "UNKNOWN"


def test_typed_status_maps_a_fixed_solution():
    fields = build_gnss_status(SNAPSHOT, NTRIP, "gnss_link")
    assert fields["frame_id"] == "gnss_link"
    assert fields["state"] == 6  # STATE_RTK_FIXED
    assert fields["receiver_quality"] == 4
    assert fields["fix_age_s"] == 0.123456
    assert fields["measurement_age_s"] == 0.2
    assert fields["satellites"] == 28
    assert fields["hdop"] == 0.6
    assert fields["differential_age_s"] == 1.2
    assert fields["utc_time"] == "023034.00"
    assert fields["fix_stamp"] == (1731000000, 550000000)
    assert fields["position_covariance_source"] == COVARIANCE_SOURCE_RECEIVER
    assert fields["link_state"] == LINK_UP
    assert fields["link_error"] == ""
    assert fields["correction_state"] == CORRECTION_UP
    assert fields["correction_age_s"] == 0.5
    assert fields["corrections_fresh"] is True
    assert fields["velocity_age_s"] == 0.13
    assert fields["velocity_stamp"] == (1731000000, 570000000)
    assert fields["velocity_stamp_valid"] is True
    assert fields["velocity_matches_fix"] is True
    assert math.isnan(fields["speed_accuracy_mps"])
    assert fields["solution_epoch_ms"] == 9034000
    assert fields["solution_epoch_valid"] is True


def test_typed_status_velocity_not_matching_fix_epoch():
    snapshot = {**SNAPSHOT,
                "velocity": {**SNAPSHOT["velocity"], "utc_time": "023035.00"}}
    fields = build_gnss_status(snapshot, NTRIP, "gnss_link")
    assert fields["velocity_stamp_valid"] is True
    assert fields["velocity_matches_fix"] is False


def test_typed_status_velocity_stamp_needs_valid_fresh_sample():
    for velocity in ({**SNAPSHOT["velocity"], "fresh": False},
                     {**SNAPSHOT["velocity"], "valid": False},
                     {**SNAPSHOT["velocity"], "stamp": None, "stamp_s": None}):
        fields = build_gnss_status({**SNAPSHOT, "velocity": velocity},
                                   NTRIP, "gnss_link")
        assert fields["velocity_stamp_valid"] is False
        assert fields["velocity_matches_fix"] is False


def test_typed_status_solution_epoch_requires_fix_stamp():
    snapshot = {**SNAPSHOT, "fix_stamp": None, "fix_stamp_s": None}
    fields = build_gnss_status(snapshot, NTRIP, "gnss_link")
    assert fields["solution_epoch_ms"] is None
    assert fields["solution_epoch_valid"] is False


def test_typed_status_no_data_uses_unknown_sentinels():
    snapshot = {**SNAPSHOT, "quality": None, "fix_age_s": None, "gga_age_s": None,
                "measurement_age_s": None, "sats": None, "hdop": None,
                "diff_age_s": None, "utc_time": None, "fix_stamp_s": None,
                "fix_stamp": None, "fix_utc_time": None,
                "solution_epoch_ms": None, "sigma": None, "velocity": {}}
    fields = build_gnss_status(snapshot, {"state": "disabled"}, "gnss_link")
    assert fields["state"] == 0  # STATE_NO_DATA
    assert fields["receiver_quality"] == QUALITY_UNKNOWN
    assert math.isnan(fields["fix_age_s"])
    assert math.isnan(fields["measurement_age_s"])
    assert fields["satellites"] == SATELLITES_UNKNOWN
    assert math.isnan(fields["hdop"])
    assert math.isnan(fields["differential_age_s"])
    assert fields["utc_time"] == ""
    assert fields["fix_stamp"] is None
    assert fields["position_covariance_source"] == COVARIANCE_SOURCE_UNKNOWN
    assert fields["correction_state"] == CORRECTION_DISABLED
    assert math.isnan(fields["correction_age_s"])
    assert fields["corrections_fresh"] is False
    assert math.isnan(fields["velocity_age_s"])
    assert fields["velocity_stamp"] is None
    assert fields["velocity_stamp_valid"] is False
    assert fields["velocity_matches_fix"] is False
    assert math.isnan(fields["speed_accuracy_mps"])
    assert fields["solution_epoch_ms"] is None
    assert fields["solution_epoch_valid"] is False


@pytest.mark.parametrize("quality,state", [
    (None, 0),       # NO_DATA
    (0, 2),          # NO_FIX
    (1, 3),          # SINGLE
    (2, 4),          # DGPS
    (3, 5),          # PPS
    (4, 6),          # RTK_FIXED
    (5, 7),          # RTK_FLOAT
    (6, 8),          # DEAD_RECKONING
    (7, 9),          # MANUAL
    (8, 10),         # SIMULATION
    (99, 11),        # UNKNOWN_QUALITY
])
def test_typed_status_state_values(quality, state):
    snapshot = {**SNAPSHOT, "quality": quality}
    fields = build_gnss_status(snapshot, NTRIP, "gnss_link")
    assert fields["state"] == state


def test_typed_status_stale_state_and_disconnected_link():
    snapshot = {**SNAPSHOT, "serial_connected": False,
                "serial_status": "open failed: permission denied", "gga_age_s": 0.1}
    fields = build_gnss_status(snapshot, NTRIP, "gnss_link")
    assert fields["state"] == 1  # STATE_STALE
    assert fields["link_state"] == LINK_DOWN
    assert fields["link_error"] == "open failed: permission denied"


@pytest.mark.parametrize("ntrip_state,correction_state", [
    ("disabled", CORRECTION_DISABLED),
    ("down", CORRECTION_DOWN),
    ("auth-error", CORRECTION_DOWN),
    ("up", CORRECTION_UP),
    ("weird", 0),  # CORRECTION_UNKNOWN
])
def test_typed_status_correction_state(ntrip_state, correction_state):
    fields = build_gnss_status(SNAPSHOT, {"state": ntrip_state}, "gnss_link")
    assert fields["correction_state"] == correction_state


def test_typed_status_covariance_source_tracks_gst():
    fields = build_gnss_status({**SNAPSHOT, "sigma": None}, NTRIP, "gnss_link")
    assert fields["position_covariance_source"] == COVARIANCE_SOURCE_UNKNOWN


def test_typed_status_satellites_clamped_below_sentinel():
    fields = build_gnss_status({**SNAPSHOT, "sats": 70000}, NTRIP, "gnss_link")
    assert fields["satellites"] == SATELLITES_UNKNOWN - 1


def test_typed_status_stamp_seconds_roll_over():
    fields = build_gnss_status({**SNAPSHOT, "fix_stamp": None,
                                "fix_stamp_s": 1731000000.9999999999},
                               NTRIP, "gnss_link")
    assert fields["fix_stamp"] == (1731000001, 0)


def test_typed_status_prefers_exact_fix_stamp_tuple():
    fields = build_gnss_status(SNAPSHOT, NTRIP, "gnss_link")
    assert fields["fix_stamp"] == (1731000000, 550000000)


def test_status_payload_cleans_non_finite_values():
    snapshot = {**SNAPSHOT, "hdop": float("nan"), "lat": float("inf"),
                "fix_age_s": float("nan"), "gga_age_s": float("nan"),
                "fix_stamp_s": float("nan"),
                "velocity": {**SNAPSHOT["velocity"], "age_s": float("nan"),
                             "stamp_s": float("inf")}}
    payload = build_status(snapshot, {"state": "disabled"}, "gnss_link")
    assert payload["hdop"] is None
    assert payload["lat"] is None
    assert payload["fix_age_s"] is None
    assert payload["fix_stamp_s"] is None
    assert payload["velocity"]["age_s"] is None
    assert payload["velocity"]["stamp_s"] is None
    assert payload["state"] == "STALE"
    json.dumps(payload, allow_nan=False)
