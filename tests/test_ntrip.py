# SPDX-License-Identifier: MulanPSL-2.0
import time

from bt982g1_gnss.ntrip import NtripStatus


def test_rtcm_age_tracks_written_corrections():
    status = NtripStatus(enabled=True, correction_timeout_s=15.0)
    snapshot = status.snapshot()
    assert snapshot["rtcm_age_s"] is None
    assert snapshot["corrections_fresh"] is False
    status.add_rtcm(100, True)
    snapshot = status.snapshot()
    assert 0.0 <= snapshot["rtcm_age_s"] < 1.0
    assert snapshot["corrections_fresh"] is True


def test_dropped_rtcm_does_not_refresh_correction_age():
    status = NtripStatus(enabled=True, correction_timeout_s=15.0)
    status.add_rtcm(100, False)
    snapshot = status.snapshot()
    assert snapshot["rtcm_age_s"] is None
    assert snapshot["corrections_fresh"] is False
    assert snapshot["rtcm_dropped"] == 100
    assert snapshot["rtcm_bytes"] == 0


def test_corrections_age_out_after_the_timeout():
    status = NtripStatus(enabled=True, correction_timeout_s=0.05)
    status.add_rtcm(100, True)
    assert status.snapshot()["corrections_fresh"] is True
    time.sleep(0.06)
    snapshot = status.snapshot()
    assert snapshot["rtcm_age_s"] >= 0.05
    assert snapshot["corrections_fresh"] is False


def test_disabled_status_reports_no_corrections():
    snapshot = NtripStatus(enabled=False).snapshot()
    assert snapshot["state"] == "disabled"
    assert snapshot["rtcm_age_s"] is None
    assert snapshot["corrections_fresh"] is False
