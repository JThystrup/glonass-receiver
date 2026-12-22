"""Tests for scripts/nmea_map.py (viewer) and scripts/nmea_sim.py (simulator).

Run with:  python -m pytest -o addopts="" tests/test_nmea_map.py
No serial port is opened anywhere here (sources are --replay / --tcp / in-process only).
"""
import gzip
import http.client
import json
import math
import os
import random
import socket
import sys
import threading
import time
import urllib.error
import urllib.request

import pytest

_SCRIPTS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scripts")
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)

import nmea_map as m      # noqa: E402
import nmea_sim as sim    # noqa: E402


def S(body):
    """'GLGGA,...' -> '$GLGGA,...*CS\\r\\n' with a correct checksum."""
    return "$%s*%s\r\n" % (body, m.nmea_checksum(body))


TRUTH = (55.7522, 37.6156, 150.0)


# --------------------------------------------------------------------------- checksum / split

def test_checksum_known_vector():
    # gpsd "NMEA Revealed" GGA example
    body = "GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"
    assert m.nmea_checksum(body) == "47"
    assert m.split_sentence("$" + body + "*47") == (
        "GP", "GGA", body.split(",")[1:])


def test_bad_or_missing_checksum_dropped_and_counted():
    st = m.NmeaState()
    good = S("GLGGA,120000.00,5545.13,N,03736.93,E,1,07,1.0,150.0,M,14.0,M,,")
    bad = good.replace("*", "*0")[:-3] + "\r\n"          # wrong digits
    nocs = "$GLGGA,120000.00,5545.13,N,03736.93,E,1,07,1.0,150.0,M,14.0,M,,\r\n"
    junk = "hello world\r\n"
    assert m.split_sentence(bad) is False
    assert m.split_sentence(nocs) is False
    assert m.split_sentence(junk) is None
    assert m.split_sentence(good.replace(",N,", ",S,")) is False   # one changed byte breaks the XOR
    st.feed_line(bad)
    st.feed_line(nocs)
    st.feed_line(junk)
    st.feed_line(good)
    snap = st.snapshot()
    assert snap["counters"]["bad_checksum"] == 2
    assert snap["counters"]["sentences"] == 3          # junk is not a sentence
    assert snap["counters"]["non_nmea"] == 1
    assert snap["fix_count"] == 1


def test_lowercase_hex_checksum_accepted():
    body = "GLGGA,120000.00,5545.13,N,03736.93,E,1,07,1.0,150.0,M,14.0,M,,"
    cs = m.nmea_checksum(body)
    assert m.split_sentence("$" + body + "*" + cs.lower()) is not False


def test_host_timestamp_prefix_is_ignored():
    body = "GLRMC,120000.00,A,5545.13,N,03736.93,E,0.10,45.0,300926,,,A"
    line = "2026-09-30T12:00:00.123Z\t" + S(body)
    talker, stype, fields = m.split_sentence(line)
    assert (talker, stype) == ("GL", "RMC")
    assert fields[1] == "A"


# --------------------------------------------------------------------------- field parsing

@pytest.mark.parametrize("value,hemi,expect", [
    ("4807.038", "N", 48 + 7.038 / 60),
    ("4807.038", "S", -(48 + 7.038 / 60)),
    ("01131.000", "E", 11 + 31.0 / 60),
    ("01131.000", "W", -(11 + 31.0 / 60)),
    ("17959.9999", "W", -(179 + 59.9999 / 60)),
    ("0000.0000", "N", 0.0),
    ("", "N", None),
    ("4807.038", "", None),
])
def test_parse_latlon(value, hemi, expect):
    got = m.parse_latlon(value, hemi)
    if expect is None:
        assert got is None
    else:
        assert got == pytest.approx(expect, abs=1e-9)


def test_time_and_date_parsing():
    assert m.parse_utc_time("123519") == 12 * 3600 + 35 * 60 + 19
    assert m.parse_utc_time("235959.75") == pytest.approx(86399.75)
    assert m.parse_utc_time("") is None
    assert m.parse_utc_time("12") is None
    assert m.format_utc_time(45296.5) == "12:34:56.50"
    assert m.parse_date_ddmmyy("300926") == "2026-09-30"
    assert m.parse_date_ddmmyy("010199") == "1999-01-01"
    assert m.parse_date_ddmmyy("") is None
    assert m.parse_date_ddmmyy("311326") is None      # month 13


def test_glonass_id_mapping():
    assert m.sat_system("GL", 65) == ("GLONASS", 1, "R01")
    assert m.sat_system("GN", 96) == ("GLONASS", 32, "R32")
    assert m.sat_system("GL", 5) == ("GLONASS", 5, "R05")          # GL talker with 1..32
    assert m.sat_system("GP", 5) == ("GPS", 5, "G05")
    assert m.sat_system("GN", 12) == ("GPS", 12, "G12")
    assert m.sat_system("GP", 33) == ("SBAS", 120, "S120")
    assert m.sat_system("GN", 200)[0] == "OTHER"


# --------------------------------------------------------------------------- sentence handlers

def test_gga_southern_western_hemisphere_and_fields():
    st = m.NmeaState()
    st.feed_line(S("GPGGA,023045.20,3352.1234,S,15112.5678,W,2,09,0.8,25.3,M,20.1,M,3.0,0123"))
    f = st.snapshot()["fix"]
    assert f["lat"] == pytest.approx(-(33 + 52.1234 / 60))
    assert f["lon"] == pytest.approx(-(151 + 12.5678 / 60))
    assert f["quality"] == 2 and f["quality_text"] == "DGPS"
    assert f["sats_used"] == 9
    assert f["hdop"] == 0.8
    assert f["alt"] == 25.3
    assert f["geoid_sep"] == 20.1
    assert f["utc_time_text"] == "02:30:45.20"
    assert f["talker"] == "GP"
    assert f["valid"] is True


def test_gga_quality_zero_with_empty_fields_is_not_a_fix():
    st = m.NmeaState()
    st.feed_line(S("GLGGA,120000.00,,,,,0,00,,,M,,M,,"))
    snap = st.snapshot()
    assert snap["fix"]["quality"] == 0
    assert snap["fix"]["valid"] is False
    assert snap["fix"]["lat"] is None
    assert snap["fix_count"] == 0
    assert snap["counters"]["gga_nofix"] == 1
    assert snap["ttff"]["receiver_s"] is None
    # quality 0 but a (stale) position present: still not counted as a fix
    st.feed_line(S("GLGGA,120001.00,5545.13,N,03736.93,E,0,03,9.9,150.0,M,14.0,M,,"))
    assert st.snapshot()["fix_count"] == 0


def test_gga_quality_7_time_only_epoch_is_not_a_fix():
    """A time-only epoch repeats the held position with quality 7; the map keeps the last real fix."""
    st = m.NmeaState()
    st.feed_line(S("GNGGA,120000.00,4908.651664,N,01252.735602,E,1,03,2.7,620.5,M,45.4,M,,"))
    st.feed_line(S("GNGGA,120001.00,4908.660000,N,01252.720000,E,7,01,,620.5,M,45.4,M,,"))
    snap = st.snapshot()
    assert snap["fix_count"] == 1 and snap["counters"]["gga_time_only"] == 1
    assert snap["fix"]["quality"] == 7 and snap["fix"]["valid"] is False
    assert snap["fix"]["quality_text"] == "manual / time only"
    assert snap["fix"]["lat"] == pytest.approx(49 + 8.651664 / 60)  # the real fix's, not the held position


def test_rmc_fields_date_and_void():
    st = m.NmeaState()
    st.feed_line(S("GLRMC,120000.00,V,,,,,,,300926,,,N"))
    f = st.snapshot()["fix"]
    assert f["status"] == "V" and f["utc_date"] == "2026-09-30" and f["valid"] is False
    st.feed_line(S("GLRMC,120001.00,A,5545.1300,N,03736.9300,E,12.50,271.3,300926,,,A"))
    snap = st.snapshot()
    f = snap["fix"]
    assert f["status"] == "A" and f["speed_kn"] == 12.5 and f["speed_kmh"] == pytest.approx(23.15)
    assert f["course"] == 271.3 and f["mode"] == "A"
    assert f["lat"] == pytest.approx(55 + 45.13 / 60)
    # no GGA in the stream -> RMC A counts as the fix
    assert snap["fix_count"] == 1 and f["valid"] is True
    assert snap["ttff"]["receiver_s"] == pytest.approx(1.0)


def test_gga_present_means_rmc_does_not_double_count():
    st = m.NmeaState()
    for k in range(3):
        st.feed_line(S("GLGGA,12000%d.00,5545.13,N,03736.93,E,1,07,1.0,150.0,M,14.0,M,," % k))
        st.feed_line(S("GLRMC,12000%d.00,A,5545.13,N,03736.93,E,0.1,0.0,300926,,,A" % k))
    assert st.snapshot()["fix_count"] == 3


def test_gsa_vtg_zda():
    st = m.NmeaState()
    st.feed_line(S("GLGSA,A,3,66,69,72,78,80,81,86,87,88,,,,1.6,0.9,1.4"))
    st.feed_line(S("GLVTG,322.8,T,,M,7.36,N,13.63,K,A"))
    st.feed_line(S("GLZDA,120025.00,30,09,2026,00,00"))
    f = st.snapshot()["fix"]
    assert f["fix_type"] == 3 and f["fix_type_text"] == "3D"
    assert (f["pdop"], f["hdop"], f["vdop"]) == (1.6, 0.9, 1.4)
    assert f["course"] == 322.8 and f["speed_kn"] == 7.36
    assert f["utc_time_text"] == "12:00:25.00" and f["utc_date"] == "2026-09-30"
    # VTG with only km/h
    st.feed_line(S("GLVTG,10.0,T,,M,,N,18.52,K,A"))
    assert st.snapshot()["fix"]["speed_kn"] == pytest.approx(10.0)


def test_gsv_assembly_three_sentences_in_order():
    st = m.NmeaState()
    st.feed_line(S("GLGSV,3,1,09,66,41,274,40,69,70,213,46,72,80,137,46,78,49,275,41"))
    assert st.snapshot()["sats"] == []               # incomplete -> not published
    st.feed_line(S("GLGSV,3,2,09,80,81,334,42,81,57,067,42,86,80,152,44,87,76,305,45"))
    st.feed_line(S("GLGSV,3,3,09,88,40,062,"))       # empty C/N0 field
    snap = st.snapshot()
    sats = snap["sats"]
    assert [s["label"] for s in sats] == ["R02", "R05", "R08", "R14", "R16", "R17", "R22", "R23", "R24"]
    assert sats[0]["el"] == 41 and sats[0]["az"] == 274 and sats[0]["cn0"] == 40
    assert sats[-1]["cn0"] is None
    assert snap["sats_in_view"] == 9
    assert all(s["used"] is False for s in sats)
    st.feed_line(S("GLGSA,A,3,66,69,,,,,,,,,,,1.6,0.9,1.4"))
    used = {s["label"] for s in st.snapshot()["sats"] if s["used"]}
    assert used == {"R02", "R05"}


def test_gsv_out_of_order_and_missing_pieces():
    st = m.NmeaState()
    # out of order: 2, 3, 1 -> still assembled
    st.feed_line(S("GLGSV,3,2,09,80,81,334,42,81,57,067,42,86,80,152,44,87,76,305,45"))
    st.feed_line(S("GLGSV,3,3,09,88,40,062,42"))
    assert st.snapshot()["sats"] == []
    st.feed_line(S("GLGSV,3,1,09,66,41,274,40,69,70,213,46,72,80,137,46,78,49,275,41"))
    assert len(st.snapshot()["sats"]) == 9
    # a new cycle that never completes (piece 2 missing) is discarded when the next starts
    st.feed_line(S("GLGSV,2,1,05,66,41,274,40,69,70,213,46,72,80,137,46,78,49,275,41"))
    st.feed_line(S("GLGSV,2,1,05,66,42,275,40,69,71,214,46,72,81,138,46,78,50,276,41"))  # restart
    st.feed_line(S("GLGSV,2,2,05,88,40,062,42"))
    snap = st.snapshot()
    assert len(snap["sats"]) == 5
    assert snap["sats"][0]["el"] == 42                   # the restarted cycle won
    assert snap["counters"]["gsv_incomplete"] == 1
    # per-talker: a GP cycle does not disturb the GL one
    st.feed_line(S("GPGSV,1,1,02,05,30,100,35,12,60,200,44"))
    snap = st.snapshot()
    assert snap["sats_in_view"] == 7
    assert {s["system"] for s in snap["sats"]} == {"GLONASS", "GPS"}
    # NMEA 4.11 trailing signal-ID field does not break the grouping
    st.feed_line(S("GLGSV,1,1,01,70,10,020,30,1"))
    assert [s["label"] for s in st.snapshot()["sats"] if s["system"] == "GLONASS"] == ["R06"]


def test_gl_talker_with_small_ids_maps_to_slot():
    st = m.NmeaState()
    st.feed_line(S("GLGSV,1,1,02,03,30,100,35,17,60,200,44"))
    assert [s["label"] for s in st.snapshot()["sats"]] == ["R03", "R17"]


def test_unknown_sentence_type_counted_not_crash():
    st = m.NmeaState()
    st.feed_line(S("GLGLL,5545.13,N,03736.93,E,120000.00,A,A"))
    st.feed_line(S("PMTK001,314,3"))
    st.feed_line(S("GLGSV,x,1,09"))   # malformed numbers
    c = st.snapshot()["counters"]
    assert c["unknown_type"] == 2 and c["sentences"] == 3 and c["bad_checksum"] == 0


def test_reset_stats_keeps_fix_clears_accumulators():
    st = m.NmeaState(truth=TRUTH)
    for k in range(5):
        st.feed_line(S("GLGGA,12000%d.00,5545.13,N,03736.93,E,1,07,1.0,150.0,M,14.0,M,," % k))
    assert st.snapshot()["fix_count"] == 5
    st.reset_stats()
    snap = st.snapshot()
    assert snap["fix_count"] == 0 and snap["errors"]["n"] == 0 and snap["counters"]["sentences"] == 0
    assert snap["fix"]["valid"] is True     # current fix survives


# --------------------------------------------------------------------------- stats math

def test_percentile_linear_interpolation():
    v = list(range(1, 101))
    assert m.percentile(v, 50) == pytest.approx(50.5)
    assert m.percentile(v, 95) == pytest.approx(95.05)
    assert m.percentile(v, 0) == 1 and m.percentile(v, 100) == 100
    assert m.percentile([7.0], 50) == 7.0
    assert m.percentile([], 50) is None


def test_horizontal_stats_known_set():
    h = m.horizontal_stats([3.0, 4.0, 0.0, 5.0])
    assert h["rms"] == pytest.approx(math.sqrt((9 + 16 + 0 + 25) / 4))
    assert h["max"] == 5.0 and h["mean"] == 3.0
    assert h["cep50"] == pytest.approx(3.5)
    assert m.horizontal_stats([])["rms"] is None


def test_enu_offset_metres():
    lat, lon = 55.0, 37.0
    e, n = m.enu_offset(lat + 1e-5, lon, lat, lon)       # 1e-5 deg lat at 55 N is ~1.114 m
    assert n == pytest.approx(1.114, rel=0.01) and abs(e) < 1e-6
    e, n = m.enu_offset(lat, lon + 0.001, lat, lon)
    # 0.001 deg lon at 55 N is about 63.9 m
    assert e == pytest.approx(0.001 * math.pi / 180 * 6378137 * math.cos(math.radians(55)), rel=0.01)
    # antimeridian wrap
    e, n = m.enu_offset(0.0, -179.9995, 0.0, 179.9995)
    assert e == pytest.approx(0.001 * math.pi / 180 * 6378137, rel=0.01)


def test_error_stats_points_on_circle_vs_truth():
    """Fixes on a 5 m circle around truth: RMS = CEP50 = CEP95 = max = 5 m."""
    lat0, lon0 = 55.7522, 37.6156
    fixes = []
    for k in range(36):
        a = math.radians(k * 10)
        e, n = 5 * math.sin(a), 5 * math.cos(a)
        dlat = math.degrees(n / 6378137 / (1 - m._E2) * (1 - m._E2 * math.sin(math.radians(lat0)) ** 2) ** 1.5)
        dlon = math.degrees(e / (6378137 / math.sqrt(1 - m._E2 * math.sin(math.radians(lat0)) ** 2)
                                 * math.cos(math.radians(lat0))))
        fixes.append((lat0 + dlat, lon0 + dlon, 150.0 + (2.0 if k % 2 else -2.0)))
    st = m.error_stats(fixes, truth=(lat0, lon0, 150.0))
    h, v = st["horizontal"], st["vertical"]
    assert st["n"] == 36 and st["reference"]["is_truth"]
    for key in ("rms", "cep50", "cep95", "max", "mean"):
        assert h[key] == pytest.approx(5.0, abs=0.01), key
    assert v["mean"] == pytest.approx(0.0, abs=1e-9)
    assert v["rms"] == pytest.approx(2.0) and v["max_abs"] == pytest.approx(2.0)


def test_error_stats_running_mean_when_no_truth():
    lat0, lon0 = -33.9, 151.2
    fixes = [(lat0 + d, lon0, 10.0 + 4 * d / 1e-5) for d in (-1e-5, 0.0, 1e-5)]
    st = m.error_stats(fixes, truth=None)
    ref = st["reference"]
    assert not ref["is_truth"]
    assert ref["lat"] == pytest.approx(lat0) and ref["lon"] == pytest.approx(lon0)
    assert ref["alt"] == pytest.approx(10.0)
    step = 1e-5 * math.pi / 180 * 6335439.3 * (1 - m._E2 * math.sin(math.radians(lat0)) ** 2) ** -1.5
    assert st["horizontal"]["max"] == pytest.approx(step, rel=1e-3)
    assert st["horizontal"]["cep50"] == pytest.approx(step, rel=1e-3)   # median of (s, 0, s)
    assert st["vertical"]["mean"] == pytest.approx(0.0, abs=1e-9)
    assert st["vertical"]["rms"] == pytest.approx(math.sqrt(32 / 3))


def test_cep50_of_rayleigh_distribution():
    """CEP50 of 2D Gaussian errors (sigma per axis) is 1.1774 sigma; RMS is sqrt(2) sigma."""
    rng = random.Random(7)
    sigma = 3.0
    errs = [math.hypot(rng.gauss(0, sigma), rng.gauss(0, sigma)) for _ in range(20000)]
    h = m.horizontal_stats(errs)
    assert h["cep50"] == pytest.approx(1.1774 * sigma, rel=0.03)
    assert h["rms"] == pytest.approx(math.sqrt(2) * sigma, rel=0.03)
    assert h["cep95"] == pytest.approx(math.sqrt(-2 * math.log(0.05)) * sigma, rel=0.03)


def test_truth_argument_parsing():
    assert m.parse_truth("55.7522,37.6156") == (55.7522, 37.6156, None)
    assert m.parse_truth("55.7522, 37.6156, 150") == (55.7522, 37.6156, 150.0)
    with pytest.raises(Exception):
        m.parse_truth("95,0")
    with pytest.raises(Exception):
        m.parse_truth("1")


# --------------------------------------------------------------------------- simulator

def test_simulator_sentences_valid_and_fix_after_nofix():
    g = sim.GlonassSim(TRUTH, sigma_h=3.0, sigma_v=6.0, nofix=5.0, seed=42, nsats=7)
    st = m.NmeaState(truth=TRUTH)
    for epoch in range(12):
        lines = g.epoch()
        types = [ln[1:6] for ln in lines]
        assert types[:4] == ["GLZDA", "GLGGA", "GLRMC", "GLGSA"]
        assert types[-1] == "GLVTG"
        assert types.count("GLGSV") == 2            # 7 sats -> 2 sentences
        for ln in lines:
            assert m.split_sentence(ln) not in (None, False), ln
            assert ln.startswith("$GL") and "*" in ln
            st.feed_line(ln + "\r\n")
        snap = st.snapshot()
        if epoch < 5:
            assert snap["fix"]["quality"] == 0 and snap["fix"]["status"] == "V"
            assert snap["fix"]["fix_type"] == 1 and snap["fix_count"] == 0
        else:
            assert snap["fix"]["quality"] == 1 and snap["fix"]["status"] == "A"
            assert snap["fix"]["fix_type"] == 3 and snap["fix_count"] == epoch - 4
            assert snap["fix"]["geoid_sep"] == 14.0
            assert snap["fix"]["sats_used"] == sum(1 for s in snap["sats"] if s["used"])
            assert 1 <= snap["fix"]["sats_used"] <= 7
    assert snap["counters"]["bad_checksum"] == 0
    assert snap["ttff"]["receiver_s"] == pytest.approx(5.0)
    assert snap["sats_in_view"] == 7
    assert all(s["system"] == "GLONASS" and 1 <= s["num"] <= 24 for s in snap["sats"])
    assert all(8 <= s["el"] <= 85 and 0 <= s["az"] < 360 and 20 <= s["cn0"] <= 55 for s in snap["sats"])
    assert snap["fix"]["utc_date"] == "2026-09-30"
    assert snap["fix"]["utc_time_text"] == "12:00:11.00"
    # position is near truth (within a handful of sigma)
    assert snap["current_error"]["horizontal"] < 20
    assert abs(snap["current_error"]["vertical"]) < 30


def test_simulator_is_deterministic_with_seed():
    a = sim.GlonassSim(TRUTH, seed=3)
    b = sim.GlonassSim(TRUTH, seed=3)
    for _ in range(5):
        assert a.epoch() == b.epoch()


def test_simulator_latlon_formatting_roundtrip():
    for lat, lon in [(55.7522, 37.6156), (-33.86, 151.21), (0.0, -0.5), (89.99, 179.99)]:
        la, lah = sim.fmt_lat(lat)
        lo, loh = sim.fmt_lon(lon)
        assert m.parse_latlon(la, lah) == pytest.approx(lat, abs=2e-8)
        assert m.parse_latlon(lo, loh) == pytest.approx(lon, abs=2e-8)


def test_simulator_cli_to_file_and_stats_vs_sigma(tmp_path):
    out = tmp_path / "sim.nmea"
    rc = sim.main(["--truth", "55.7522,37.6156,150", "--seed", "11", "--nofix", "3",
                   "--duration", "200", "--sigma-h", "3", "--sigma-v", "6", "--out", str(out)])
    assert rc == 0
    text = out.read_bytes().decode("ascii")             # keep CRLF (read_text would normalise it)
    assert b"\n" not in out.read_bytes().replace(b"\r\n", b"")
    lines = text.split("\r\n")
    n_gsv = sum(1 for ln in lines if ln.startswith("$GLGSV"))
    assert lines[-1] == "" and len(lines) - 1 == 200 * 5 + n_gsv     # ZDA GGA RMC GSA VTG + GSVs
    st = m.NmeaState(truth=TRUTH)
    for ln in lines:
        if ln:
            st.feed_line(ln + "\r\n")
    snap = st.snapshot()
    assert snap["counters"]["bad_checksum"] == 0
    assert snap["fix_count"] == 197
    h, v = snap["errors"]["horizontal"], snap["errors"]["vertical"]
    assert 0.5 * math.sqrt(2) * 3 < h["rms"] < 2.0 * math.sqrt(2) * 3
    assert 0.5 * 6 < v["rms"] < 2.0 * 6
    assert h["cep50"] <= h["cep95"] <= h["max"]


# --------------------------------------------------------------------------- sources

def test_replay_pacing_and_prefix(tmp_path):
    p = tmp_path / "log.nmea"
    body = [
        "2026-09-30T12:00:00.000Z\t" + S("GLGGA,120000.00,5545.13,N,03736.93,E,1,07,1.0,150.0,M,14.0,M,,").strip(),
        S("GLRMC,120000.00,A,5545.13,N,03736.93,E,0.1,0.0,300926,,,A").strip(),
        "garbage line without dollar",
        S("GLGGA,120001.00,5545.13,N,03736.93,E,1,07,1.0,150.0,M,14.0,M,,").strip(),
        S("GLGGA,120002.00,5545.13,N,03736.93,E,1,07,1.0,150.0,M,14.0,M,,").strip(),
    ]
    p.write_text("\n".join(body) + "\n", encoding="ascii")
    stop = threading.Event()
    t0 = time.monotonic()
    got = [raw for _, raw in m.iter_replay(str(p), speed=10.0, stop=stop)]
    dt = time.monotonic() - t0
    assert len(got) == 4                                 # garbage skipped
    assert all(raw.startswith(b"$") and raw.endswith(b"\r\n") for raw in got)
    assert 0.15 <= dt < 1.5                              # 2 s of receiver time at x10
    # speed 0 -> no pacing
    t0 = time.monotonic()
    got = list(m.iter_replay(str(p), speed=0, stop=stop))
    assert len(got) == 4 and time.monotonic() - t0 < 0.2
    assert m.replay_timestamp("$GLRMC,235959.50,A,") == pytest.approx(86399.5)
    assert m.replay_timestamp("$GLGSV,3,1,09,66,41,274,40") is None


def test_tcp_source_reads_simulator_broadcast():
    bc = sim.TcpBroadcast("127.0.0.1", 0)
    g = sim.GlonassSim(TRUTH, nofix=0, seed=5, nsats=6)
    stop = threading.Event()
    got = []

    def reader():
        for _, raw in m.iter_tcp("127.0.0.1", bc.port, stop, reconnect=False):
            got.append(raw)
            if len(got) >= 8:
                stop.set()
                return

    th = threading.Thread(target=reader, daemon=True)
    th.start()
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and not bc.clients:
        time.sleep(0.02)
    assert bc.clients, "viewer did not connect"
    while time.monotonic() < deadline and len(got) < 8:
        bc.write(("".join(s + "\r\n" for s in g.epoch())).encode("ascii"))
        time.sleep(0.05)
    stop.set()
    th.join(3)
    bc.close()
    assert len(got) >= 8
    assert all(m.split_sentence(raw.decode()) not in (None, False) for raw in got[:8])


# --------------------------------------------------------------------------- end to end

def _get_json(url):
    with urllib.request.urlopen(url, timeout=3) as r:
        return json.loads(r.read().decode("utf-8"))


def test_end_to_end_replay_http(tmp_path):
    nmea = tmp_path / "run.nmea"
    log = tmp_path / "viewer.log"
    nofix, dur, sig_h, sig_v = 15, 135, 3.0, 6.0
    assert sim.main(["--truth", "55.7522,37.6156,150", "--seed", "21", "--nofix", str(nofix),
                     "--duration", str(dur), "--sigma-h", str(sig_h), "--sigma-v", str(sig_v),
                     "--out", str(nmea)]) == 0

    args = m.build_parser().parse_args([
        "--replay", str(nmea), "--speed", "100", "--truth", "55.7522,37.6156,150",
        "--http", "127.0.0.1:0", "--log", str(log)])
    v = m.viewer_from_args(args).start()
    try:
        base = "http://127.0.0.1:%d" % v.port
        html = urllib.request.urlopen(base + "/", timeout=3).read().decode("utf-8")
        assert "<title>NMEA map</title>" in html and "leaflet" in html and "/state" in html
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(base + "/nope", timeout=3)

        deadline = time.monotonic() + 20
        st = None
        while time.monotonic() < deadline:
            st = _get_json(base + "/state")
            if st["app"]["source_status"] == "replay finished" and st["fix_count"] >= dur - nofix:
                break
            time.sleep(0.1)
        assert st is not None
        assert v.finished.wait(5)
        st = _get_json(base + "/state")
        assert st["app"]["source_status"] == "replay finished"
        assert st["fix_count"] == dur - nofix
        assert st["counters"]["bad_checksum"] == 0
        assert st["counters"]["sentences"] > dur * 6
        assert st["counters"]["per_type"]["GLGGA"] == dur
        assert st["fix"]["valid"] and st["fix"]["quality"] == 1 and st["fix"]["fix_type"] == 3
        assert st["truth"] == {"lat": 55.7522, "lon": 37.6156, "alt": 150.0}
        assert st["ttff"]["receiver_s"] == pytest.approx(nofix, abs=0.01)
        assert st["ttff"]["from_first_sentence_s"] is not None
        assert 0 < st["ttff"]["from_first_sentence_s"] < 5     # x100 replay of 15 s
        assert st["ttff"]["from_app_start_s"] >= st["ttff"]["from_first_sentence_s"]
        h, vv = st["errors"]["horizontal"], st["errors"]["vertical"]
        assert st["errors"]["reference"]["is_truth"]
        assert h["n"] == dur - nofix
        assert 0.5 * math.sqrt(2) * sig_h < h["rms"] < 2.0 * math.sqrt(2) * sig_h
        assert 0.5 * 1.1774 * sig_h < h["cep50"] < 2.0 * 1.1774 * sig_h
        assert h["cep50"] <= h["cep95"] <= h["max"]
        assert 0.5 * sig_v < vv["rms"] < 2.0 * sig_v
        assert abs(vv["mean"]) < 1.5 * sig_v
        assert st["current_error"]["horizontal"] < 6 * sig_h
        assert len(st["trail"]) == dur - nofix and st["trail_total"] == dur - nofix
        assert len(st["alt_history"]) == dur - nofix
        assert 6 <= len(st["sats"]) <= 9 and st["sats_in_view"] == len(st["sats"])
        assert any(s["used"] for s in st["sats"])
        assert len(st["raw"]) == 10 and all(r.startswith("$GL") for r in st["raw"])
        assert st["app"]["log"] == str(log)
        assert st["counters"]["rate_sps"] > 0
        # the page at least parses as HTML with the stats ids it fills
        for eid in ("qual", "latlon", "rms", "cep", "ttffrx", "bars", "sky", "spark", "raw"):
            assert 'id="%s"' % eid in html
        # reset via the endpoint
        _get_json(base + "/reset-stats")
        st2 = _get_json(base + "/state")
        assert st2["fix_count"] == 0 and st2["errors"]["n"] == 0 and st2["fix"]["valid"]
    finally:
        v.stop()
    # log file: one line per sentence with a host timestamp prefix
    lines = log.read_text(encoding="ascii").splitlines()
    assert len(lines) == st["counters"]["sentences"]
    assert lines[0].split("\t")[1].startswith("$GLZDA") and lines[0].endswith("*" + lines[0][-2:])
    assert lines[0].split("\t")[0].endswith("Z")
    # and the log is itself replayable (prefix stripped)
    stop = threading.Event()
    n = sum(1 for _ in m.iter_replay(str(log), 0, stop))
    assert n == len(lines)


def test_serial_auto_without_device_errors_without_opening(monkeypatch):
    """--port auto without the carrier's STM32 must exit with a port listing, never open a port."""
    class P:
        def __init__(self, dev, desc, vid, pid):
            self.device, self.description, self.vid, self.pid = dev, desc, vid, pid
    monkeypatch.setattr(m, "list_serial_ports", lambda: [P("COMX", "Some other CDC", 0x1234, 0x5678)])
    args = m.build_parser().parse_args(["--no-log"])
    with pytest.raises(SystemExit) as ei:
        m.viewer_from_args(args)
    assert "1209:0001" in str(ei.value) and "COMX" in str(ei.value)
    stm32 = P("COM5", "USB Serial Device", 0x1209, 0x0001)
    monkeypatch.setattr(m, "list_serial_ports", lambda: [P("COMX", "Some other CDC", 0x1234, 0x5678), stm32])
    assert m.find_receiver_port() == "COM5"
    with pytest.raises(SystemExit, match="more than one"):  # two boards: the user has to say which
        m.find_receiver_port([stm32, P("COM6", "USB Serial Device", 0x1209, 0x0001)])
    with pytest.raises(SystemExit):
        m.build_parser().parse_args(["--truth", "1"])


# --------------------------------------------------------------------------- long-run robustness

def _gga(q, nsat=3, time_="120000.00", pos=True, talker="GN"):
    """A GGA of this receiver's shape at a synthetic position a few metres from TRUTH."""
    p = "5545.130000,N,03736.930000,E" if pos else ",,,"
    hdop = "2.0" if q not in (0, 7) else ""
    return S("%sGGA,%s,%s,%d,%02d,%s,150.0,M,14.0,M,," % (talker, time_, p, q, nsat, hdop))


def test_non_finite_and_out_of_range_fields_never_reach_the_json():
    """'nan' / 'inf' parse with float(): they used to land in the JSON as NaN (the page's JSON.parse then
    fails on every poll) or raise OverflowError in int() (which stopped the reader thread for good)."""
    assert m._f("nan") is None and m._f("inf") is None and m._f("-Infinity") is None and m._f("1e999") is None
    assert m._i("inf") is None and m._i("nan") is None and m._i("7") == 7 and m._i("7.9") == 7
    assert m.parse_utc_time("1200nan") is None and m.parse_utc_time("250000") is None
    assert m.parse_utc_time("126000") is None and m.parse_utc_time("12000a") is None
    assert m.parse_utc_time("235960.5") == pytest.approx(86400.5)          # a leap second is fine
    assert m.format_utc_time(float("nan")) is None
    assert m.parse_latlon("5560.00", "N") is None                          # 60 minutes
    assert m.parse_latlon("9100.00", "N") is None and m.parse_latlon("18100.00", "E") is None
    assert m.parse_latlon("5545.13", "X") is None                          # no such hemisphere
    assert m.parse_latlon("05545.13", "e") == pytest.approx(55 + 45.13 / 60)
    st = m.NmeaState(truth=TRUTH)
    for body in ("GLGGA,1200nan,5545.13,N,03736.93,E,1,inf,nan,nan,M,inf,M,,",
                 "GLRMC,120000.00,A,5545.13,N,03736.93,E,nan,inf,300926,,,A",
                 "GLGSA,A,inf,66,nan,,,,,,,,,,,nan,inf,-inf",
                 "GLGSV,1,1,02,66,nan,inf,nan,inf,10,20,30",
                 "GLVTG,nan,T,,M,inf,N,nan,K,A",
                 "GLZDA,120000.00,30,09,99999999999999999999,00,00",
                 "PGLNS,S,inf,F,nan,1e999,3,3,zz,-",
                 "PGLNS,K,1,1,1,inf,3,0,nan,74,3,1,0,0"):
        st.feed_line(S(body))
    snap = st.snapshot()
    json.dumps(snap, allow_nan=False)                                       # raises on NaN / Infinity
    assert snap["fix_count"] == 1 and snap["fix"]["alt"] is None and snap["fix"]["sats_used"] is None
    assert snap["fix"]["utc_date"] == "2026-09-30"                         # from RMC; ZDA's year was rejected
    assert snap["receiver"]["S"]["uptime_s"] is None and snap["receiver"]["S"]["health"] is None


def test_a_handler_exception_is_counted_never_raised(monkeypatch):
    st = m.NmeaState()

    def boom(*_):
        raise RuntimeError("boom")
    monkeypatch.setattr(st, "_h_VTG", boom)
    assert st.feed_line(S("GLVTG,322.8,T,,M,7.36,N,13.63,K,A")) == "VTG"
    assert st.counters["malformed"] == 1
    st.feed_line(_gga(1, 7))
    assert st.snapshot()["fix_count"] == 1


def test_memory_stays_bounded_when_no_page_polls():
    """The rate window used to be pruned only by snapshot(): unattended (no page open) it grew by every
    sentence, about 1.7 million entries a day at this receiver's 20 sentences/s."""
    t = [0.0]
    st = m.NmeaState(clock=lambda: t[0])
    line = S("GLGSV,1,1,01,66,41,274,40")
    for k in range(20000):                       # 20 sentences/s for 1000 s, nobody polls
        t[0] = k * 0.05
        st.feed_line(line, t=t[0])
    assert len(st._rate_win) <= 20 * st.RATE_WINDOW + 2
    for k in range(200):                         # checksum-valid garbage types cannot grow the counter
        st.feed_line(S("GLX%03d,1" % k), t=t[0])
    assert len(st.per_type) <= st.MAX_TYPES + 1 and st.per_type["other"] > 0
    st.feed_line(S("GLTXT," + "A" * 5000), t=t[0])
    assert len(st.raw[-1]) <= st.RAW_MAX_LEN + 3
    for k in range(100):                         # channel numbers are capped
        st.feed_line(S("PGLNS,C,%d,-7T46EAS,+2T44EAS,+0T43EAS,+1T40EAS,+3T41EAS" % (k * 5)), t=t[0])
    assert len(st._channels) <= st.MAX_CHANNELS
    hist = m.History(bucket_s=60, keep_s=600)
    for k in range(100):
        hist.note_epoch(k * 60.0, "fix", 3)
    assert len(hist.rows) == 10 and len(hist.rows_since()) == 11


# --------------------------------------------------------------------------- $PGLNS and the status bar

def test_pglns_status_time_filter_and_channels():
    st = m.NmeaState()
    for body in ("PGLNS,T,V,34,-199995032,419569,0,O,1234,0,0,0,F",
                 "PGLNS,S,14,F,25,700,3,3,0,-",
                 "PGLNS,C,0,-7T46EAS,+2T44EAS,+0P-99,-,-",
                 "PGLNS,C,5,-,-,-,-,-",
                 "PGLNS,K,11002,1,1,6,6,0,272,222,6,0,0,0",
                 "PGLNS,Q,10002,0,8,6,6,0,0,76208,201826840,31,0"):
        st.feed_line(S(body))
    snap = st.snapshot()
    c = snap["counters"]
    assert c["unknown_type"] == 0 and c["malformed"] == 0 and c["per_type"]["PGLNS"] == 6
    rx = snap["receiver"]
    assert (rx["S"]["uptime_s"], rx["S"]["mode_text"], rx["S"]["tracked"], rx["S"]["used"]) == (14, "fix", 3, 3)
    assert (rx["S"]["cpu_pct"], rx["S"]["isr_us"], rx["S"]["health_text"]) == (25, 700, "OK")
    assert (rx["T"]["state_text"], rx["T"]["unc_ns"], rx["T"]["pps_text"], rx["T"]["edges"], rx["T"]["src"]) == \
        ("valid", 34, "on", 1234, "F")
    assert (rx["K"]["quality"], rx["K"]["n_pr"], rx["K"]["sigma_h_m"], rx["K"]["sigma_v_m"]) == (1, 6, 27.2, 22.2)
    assert [(ch["ch"], ch["k"], ch["state"], ch["cn0"], ch["flags"]) for ch in rx["channels"]] == [
        (0, -7, "T", 46, "EAS"), (1, 2, "T", 44, "EAS"), (2, 0, "P", None, "")]
    st.feed_line(S("PGLNS,S,15,A-7,99,5,0,0,84,-"))          # acquiring k=-7, HEALTH bits 2 and 7
    st.feed_line(S("PGLNS,K,12002,1,0,0,0,0,65535,65535,6,1,2,0"))
    rx = st.snapshot()["receiver"]
    assert rx["S"]["mode_text"] == "acquiring" and rx["S"]["acq_k"] == -7
    assert rx["S"]["health"] == 0x84 and rx["S"]["health_text"] == "SEQ_GAP, UART_DROP"
    assert rx["K"]["sigma_h_m"] is None and rx["K"]["stopped_text"] == "refusals"
    assert m.health_text(0x1001) == "DUMP_OVERRUN, 0x1000"
    assert m.NmeaState().snapshot()["receiver"] is None       # a plain NMEA receiver


def test_a_receiver_restart_is_seen_when_its_uptime_goes_back():
    t = [100.0]
    st = m.NmeaState(clock=lambda: t[0], wall_clock=lambda: 1_000_000.0)
    for up in (500, 501, 502, 3, 4, 4):        # a reboot after 502 s; a repeated line is no restart
        t[0] += 1
        st.feed_line(S("PGLNS,S,%d,T,10,100,1,0,0,-" % up), t=t[0])
    snap = st.snapshot()
    assert snap["receiver"]["restarts"] == 1 and snap["receiver"]["restart_age_s"] == pytest.approx(2.0)
    assert any("restarted" in w[1] for w in snap["status"]["warnings"])
    assert sum(r[m.History.COLS.index("restarts")] for r in st.history.rows_since()) == 1


def test_status_bar_reads_no_fix_and_coasting_calmly_and_a_dead_link_loudly():
    t = [1000.0]
    st = m.NmeaState(clock=lambda: t[0], stale_after=10)

    def feed(line):
        st.feed_line(line, t=t[0])
    s = st.status()
    assert (s["state"], s["level"]) == ("WAITING FOR DATA", "idle")
    t[0] += 60
    assert st.status()["level"] == "bad"                       # still nothing after a minute
    feed(S("PGLNS,S,10,T,20,100,1,0,0,-"))
    feed(_gga(0, 0, pos=False))
    s = st.status()
    assert (s["state"], s["level"], s["detail"]) == ("NO FIX", "idle", "tracking 1 satellite")
    assert s["fix_age_s"] is None and s["data_age_s"] == 0
    feed(S("GNGSA,A,2,74,84,75,,,,,,,,,,3.8,3.7,1.0"))
    feed(_gga(1, 3))
    s = st.status()
    assert (s["state"], s["level"], s["detail"]) == ("FIX", "ok", "height-aided, 3 satellites")
    feed(S("GNGSA,A,3,74,84,75,76,,,,,,,,,2.0,1.0,1.7"))
    feed(_gga(1, 4))
    assert st.status()["detail"] == "3D, 4 satellites"
    t[0] += 5
    feed(_gga(6, 0))
    s = st.status()
    assert (s["state"], s["level"]) == ("COASTING", "info")
    assert s["fix_age_s"] == pytest.approx(5.0)                # a coasting position is not a fix
    feed(_gga(7, 1))
    s = st.status()
    assert (s["state"], s["level"]) == ("TIME ONLY", "info") and "from 1 satellite" in s["detail"]
    t[0] += 11
    s = st.status()
    assert (s["state"], s["level"]) == ("NO DATA", "bad") and "11 s" in s["detail"]
    feed(S("PGLNS,S,40,T,20,100,0,0,0,-"))                    # the receiver up, but no epochs
    assert (st.status()["state"], st.status()["level"]) == ("NO EPOCHS", "warn")
    feed(S("PGLNS,S,41,E,20,100,0,0,0,-"))
    assert (st.status()["state"], st.status()["level"]) == ("RECEIVER FAULT", "bad")
    bad = "$GNGGA,120000*00\r\n"
    assert m.split_sentence(bad) is False
    feed(bad)
    assert ["info", "1 bad checksum in the last 10 min"] in st.status()["warnings"]
    assert st.status_line().startswith("RECEIVER FAULT: ")


def test_current_error_only_while_there_is_a_fix():
    st = m.NmeaState(truth=TRUTH)
    st.feed_line(_gga(1, 7))
    assert st.snapshot()["current_error"]["horizontal"] < 10
    st.feed_line(_gga(0, 0, pos=False))
    snap = st.snapshot()
    assert snap["current_error"] is None and snap["fix"]["lat"] is not None   # the last fix stays on the map


def test_satellites_of_a_talker_that_stopped_drop_out():
    t = [0.0]
    st = m.NmeaState(clock=lambda: t[0], stale_after=10)
    st.feed_line(S("GPGSV,1,1,01,05,30,100,35"), t=0.0)
    st.feed_line(S("GLGSV,1,1,01,66,41,274,40"), t=0.0)
    assert {s["system"] for s in st.snapshot()["sats"]} == {"GPS", "GLONASS"}
    t[0] = 30.0
    st.feed_line(S("GLGSV,1,1,01,66,41,274,41"), t=30.0)
    snap = st.snapshot()
    assert [s["label"] for s in snap["sats"]] == ["R02"] and snap["sats_in_view"] == 1
    t[0] = 50.0
    assert st.snapshot()["sats_age_s"] == pytest.approx(20.0)


# --------------------------------------------------------------------------- statistics window, trail protocol

def test_accuracy_statistics_are_computed_once_per_new_fix(monkeypatch):
    calls = []
    real = m.error_stats
    monkeypatch.setattr(m, "error_stats", lambda *a, **k: calls.append(1) or real(*a, **k))
    st = m.NmeaState(truth=TRUTH)
    st.feed_line(_gga(1, 7))
    for _ in range(5):
        st.snapshot()
    assert len(calls) == 1
    st.feed_line(_gga(1, 7, time_="120001.00"))
    st.snapshot()
    st.snapshot()
    assert len(calls) == 2
    st.reset_stats()
    assert st.snapshot()["errors"]["n"] == 0 and len(calls) == 3


def test_the_statistics_window_is_labelled():
    t = [0.0]
    st = m.NmeaState(truth=TRUTH, clock=lambda: t[0])
    st.MAX_TRAIL = 3
    for k in range(5):
        t[0] = float(k)
        st.feed_line(_gga(1, 7, time_="1200%02d.00" % k), t=t[0])
    snap = st.snapshot()
    assert snap["fix_count"] == 5 and snap["errors"]["n"] == 3
    assert snap["stats_window"] == {"n": 3, "max": 3, "span_s": 2.0}


def test_incremental_state_sends_only_the_new_trail_points():
    st = m.NmeaState(truth=TRUTH)
    for k in range(5):
        st.feed_line(_gga(1, 7, time_="1200%02d.00" % k))
    full = st.snapshot()
    assert len(full["trail"]) == 5 and len(full["alt_history"]) == 5 and len(full["raw"]) == 5
    sid = full["sid"]
    inc = st.snapshot(since=5, sid=sid, raw=False)
    assert inc["trail"] == [] and inc["trail_from"] == 5 and "raw" not in inc and "alt_history" not in inc
    st.feed_line(_gga(1, 7, time_="120005.00"))
    inc = st.snapshot(since=5, sid=sid, raw=False)
    assert inc["trail_from"] == 5 and len(inc["trail"]) == 1 and inc["trail"][0][2] == 150.0
    assert len(json.dumps(inc)) < 4000
    st.reset_stats()                              # the page sees a new sid and starts its trail again
    st.feed_line(_gga(1, 7, time_="120006.00"))
    inc = st.snapshot(since=6, sid=sid)
    assert inc["sid"] != sid and inc["trail_from"] == 0 and len(inc["trail"]) == 1
    st.TRAIL_SEND = 3                             # a page far behind gets at most TRAIL_SEND points
    for k in range(10):
        st.feed_line(_gga(1, 7, time_="1201%02d.00" % k))
    inc = st.snapshot(since=0, sid=inc["sid"])
    assert inc["trail_total"] == 11 and inc["trail_from"] == 8 and len(inc["trail"]) == 3


# --------------------------------------------------------------------------- history

def test_history_buckets_count_outcomes_satellites_and_errors():
    t = [0.0]
    st = m.NmeaState(truth=TRUTH, clock=lambda: t[0], wall_clock=lambda: 6000.0,
                     history=m.History(bucket_s=60, keep_s=600))
    for k in range(180):                          # a minute each of fix, no fix and time-only epochs
        t[0] = float(k)
        q = 1 if k < 60 else 0 if k < 120 else 7
        st.feed_line(S("PGLNS,S,%d,%s,10,100,3,%d,0,-" % (k, "F" if q == 1 else "T", 3 if q == 1 else 0)), t=t[0])
        st.feed_line(_gga(q, 3 if q == 1 else 0, time_="12%02d%02d.00" % (k // 60, k % 60), pos=q != 0), t=t[0])
        st.feed_line(S("GLGSV,1,1,02,66,41,274,40,69,70,213,46"), t=t[0])
    h = st.history_json()
    C = {c: i for i, c in enumerate(h["cols"])}
    rows = h["rows"]
    assert h["bucket_s"] == 60 and h["ref"] == "truth" and h["now"] == pytest.approx(6179.0)
    assert [r[C["t"]] for r in rows] == [6000, 6060, 6120]
    assert [(r[C["fix"]], r[C["nofix"]], r[C["time"]], r[C["coast"]]) for r in rows] == [
        (60, 0, 0, 0), (0, 60, 0, 0), (0, 0, 60, 0)]
    assert all(r[C["alive"]] == 60 and r[C["sent"]] == 180 for r in rows)
    assert [r[C["trk"]] for r in rows] == [3.0, 3.0, 3.0] and [r[C["used"]] for r in rows] == [3.0, 0.0, 0.0]
    assert all(r[C["cn0"]] == 46.0 for r in rows)
    e, n = m.enu_offset(55 + 45.13 / 60, 37 + 36.93 / 60, TRUTH[0], TRUTH[1])
    assert rows[0][C["errn"]] == 60 and rows[0][C["err50"]] == pytest.approx(math.hypot(e, n), abs=0.01)
    assert rows[1][C["errn"]] == 0 and rows[1][C["err50"]] is None
    assert [r[C["t"]] for r in st.history_json(since=6060)["rows"]] == [6060, 6120]
    st.reset_stats()                              # the history is a timeline: a stats reset keeps it
    assert len(st.history_json()["rows"]) == 3


def test_history_file_survives_a_restart(tmp_path):
    path = tmp_path / "hist.jsonl"
    base = int(time.time() // 60) * 60 - 600
    h = m.History(bucket_s=60, keep_s=3600, path=str(path))
    for k in range(5):
        h.note_epoch(base + 60 * k + 1, "fix", 3)
    assert len(path.read_text(encoding="ascii").splitlines()) == 4          # the open bucket is not written
    with open(path, "a", encoding="ascii") as fh:
        fh.write("not json\n" + json.dumps({"b": 30, "r": [base] + [1] * 13}) + "\n")  # another bucket size
        fh.write(json.dumps({"b": 60, "r": [base + 900] + [None] * 12 + [float("nan")]}) + "\n")
    h2 = m.History(bucket_s=60, keep_s=3600, path=str(path))
    assert [r[0] for r in h2.rows] == [base + 60 * k for k in range(4)] and h2.error is None
    h2.note_epoch(base + 60 * 4 + 30, "nofix", 0)
    assert [r[0] for r in h2.rows_since()] == [base + 60 * k for k in range(5)]
    old = [json.dumps({"b": 60, "r": [base - 60 * k] + [0] * 13}) for k in range(300)]
    path.write_text("\n".join(old) + "\n", encoding="ascii")                # older than kept, too long
    h3 = m.History(bucket_s=60, keep_s=3600, path=str(path))
    assert len(h3.rows) == 50 and len(path.read_text(encoding="ascii").splitlines()) == 50


# --------------------------------------------------------------------------- sources: restarts and reconnects

def test_a_live_source_that_raises_is_started_again(monkeypatch):
    monkeypatch.setattr(m.Viewer, "RESTART_DELAY_S", 0.05)
    calls = []

    def factory(stop, status):
        calls.append(1)
        status("tcp test:1 connected")
        if len(calls) == 1:
            raise RuntimeError("unexpected")
        yield time.monotonic(), _gga(1, 7).encode("ascii")
        stop.wait(10)
    st = m.NmeaState()
    v = m.Viewer(st, factory, "127.0.0.1", 0, None, "test", restart_on_error=True).start()
    try:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and st.snapshot()["fix_count"] < 1:
            time.sleep(0.02)
        assert st.snapshot()["fix_count"] == 1 and len(calls) == 2 and st.source_connects == 2
    finally:
        v.stop()
    # a replay that fails is reported and not started again
    calls.clear()
    v = m.Viewer(m.NmeaState(), factory, "127.0.0.1", 0, None, "test").start()
    try:
        assert v.finished.wait(5) and len(calls) == 1
        assert v.state.source_status.startswith("source failed")
    finally:
        v.stop()


def test_tcp_source_reconnects_and_drops_endless_garbage():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(2)
    port = srv.getsockname()[1]
    line1, line2 = _gga(1, 7).encode("ascii"), _gga(1, 7, time_="120001.00").encode("ascii")

    def serve():
        c, _ = srv.accept()
        c.sendall(b"G" * (m.TCP_MAX_LINE + 4096))          # no newline: must not be buffered for ever
        c.sendall(b"tail\n" + line1)
        c.close()                                          # the feed restarts ...
        c, _ = srv.accept()                                # ... and the viewer comes back
        c.sendall(line2)
        time.sleep(1.0)
        c.close()
    th_s = threading.Thread(target=serve, daemon=True)
    th_s.start()
    got, statuses, stop = [], [], threading.Event()

    def reader():
        for _, raw in m.iter_tcp("127.0.0.1", port, stop, statuses.append):
            got.append(raw)
            if sum(1 for g in got if g.startswith(b"$")) >= 2:
                stop.set()
                return
    th = threading.Thread(target=reader, daemon=True)
    th.start()
    th.join(10)
    stop.set()
    srv.close()
    assert [g for g in got if g.startswith(b"$")] == [line1, line2]
    assert max(len(g) for g in got) < m.TCP_MAX_LINE
    assert sum(1 for s in statuses if s.endswith(" connected")) == 2 and any("closed by peer" in s for s in statuses)


# --------------------------------------------------------------------------- HTTP

def _http(port, method, path, headers=None):
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    try:
        c.request(method, path, headers=headers or {})
        r = c.getresponse()
        return r, r.read()
    finally:
        c.close()


def test_host_names_that_dns_rebinding_cannot_forge():
    ok = ("127.0.0.1:8765", "100.64.1.2:8765", "[::1]:8765", "localhost:8765", "pi:8765", "pi.tail1234.ts.net",
          "raspberrypi.local:8765", "box.lan", "PI:8765", "", None)
    for h in ok:
        assert m.host_allowed(h), h
    for h in ("evil.example.com:8765", "attacker.net", "127.0.0.1.nip.io:8765"):
        assert not m.host_allowed(h), h
    assert m.host_allowed("viewer.example.org:8765", ("viewer.example.org",))
    assert m.host_allowed("evil.example.com", ("*",))


def test_http_guards_compression_keepalive_and_endpoints(tmp_path):
    nmea = tmp_path / "run.nmea"
    nmea.write_bytes("".join([S("PGLNS,S,14,F,25,700,3,3,0,-")] + [_gga(1, 7, time_="1200%02d.00" % k)
                                                                    for k in range(20)]).encode("ascii"))
    args = m.build_parser().parse_args(["--replay", str(nmea), "--speed", "0", "--http", "127.0.0.1:0",
                                        "--no-log", "--truth", "55.7522,37.6156"])
    v = m.viewer_from_args(args).start()
    try:
        assert v.finished.wait(5)
        port, base = v.port, "http://127.0.0.1:%d" % v.port
        r, body = _http(port, "GET", "/")
        assert r.status == 200 and "frame-ancestors 'none'" in r.headers["Content-Security-Policy"]
        assert r.headers["X-Frame-Options"] == "DENY" and body.count(b'integrity="sha256-') == 2
        for eid in (b"stState", b"ageData", b"ageFix", b"rxMode", b"hAvail", b"hErr", b"rawbox"):
            assert b'id="' + eid + b'"' in body
        # DNS rebinding: a page on a public name that resolves to this address gets nothing
        assert _http(port, "GET", "/state", {"Host": "evil.example.com:%d" % port})[0].status == 403
        assert _http(port, "GET", "/status.txt", {"Host": "pi.tail1234.ts.net:%d" % port})[0].status == 200
        # reset-stats from another site is refused; from the page itself (same origin) it works
        assert _get_json(base + "/state")["fix_count"] == 20
        assert _http(port, "POST", "/reset-stats", {"Sec-Fetch-Site": "cross-site"})[0].status == 403
        assert _http(port, "GET", "/reset-stats", {"Sec-Fetch-Site": "cross-site"})[0].status == 403
        assert _http(port, "POST", "/reset-stats", {"Origin": "http://evil.example"})[0].status == 403
        assert _get_json(base + "/state")["fix_count"] == 20
        r, _ = _http(port, "POST", "/reset-stats", {"Sec-Fetch-Site": "same-origin",
                                                    "Origin": "http://127.0.0.1:%d" % port})
        assert r.status == 200 and _get_json(base + "/state")["fix_count"] == 0
        # gzip only for a client that asks for it
        r, body = _http(port, "GET", "/state", {"Accept-Encoding": "gzip, deflate"})
        assert r.headers["Content-Encoding"] == "gzip" and json.loads(gzip.decompress(body))["status"]["state"] == "FIX"
        st = _get_json(base + "/state")
        r, body = _http(port, "GET", "/state?since=%d&sid=%s&raw=0" % (st["trail_total"], st["sid"]))
        inc = json.loads(body)
        assert inc["trail"] == [] and "raw" not in inc and len(body) < 4000
        assert _http(port, "GET", "/state?since=-5&sid=<script>")[0].status == 200       # ignored, not echoed
        assert _http(port, "GET", "/state?" + "&".join("a%d=1" % i for i in range(20)))[0].status == 400
        r, body = _http(port, "GET", "/status.txt")
        assert r.status == 200 and body.startswith(b"FIX: ") and b" ago" in body
        h = _get_json(base + "/history")
        assert h["cols"] == list(m.History.COLS) and len(h["rows"]) >= 1 and h["ref"] == "truth"
        assert _http(port, "HEAD", "/")[0].status == 200
        c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)     # one connection, several polls
        try:
            for _ in range(3):
                c.request("GET", "/status.txt")
                r = c.getresponse()
                assert r.status == 200 and r.read().startswith(b"FIX")
        finally:
            c.close()
    finally:
        v.stop()


def test_the_log_failing_does_not_stop_the_viewer(tmp_path):
    nmea = tmp_path / "run.nmea"
    nmea.write_bytes(_gga(1, 7).encode("ascii"))
    args = m.build_parser().parse_args(["--replay", str(nmea), "--speed", "0", "--http", "127.0.0.1:0",
                                        "--log", str(tmp_path / "no" / "such" / "dir" / "x.log")])
    v = m.viewer_from_args(args).start()
    try:
        assert v.finished.wait(5)
        st = _get_json("http://127.0.0.1:%d/state" % v.port)
        assert st["fix_count"] == 1 and any(w[1].startswith("log file:") for w in st["status"]["warnings"])
    finally:
        v.stop()


def test_new_cli_flags_have_sensible_defaults():
    a = m.build_parser().parse_args([])
    assert (a.stale_after, a.history_bucket, a.history_days, a.history_file, a.allow_host) == (10.0, 300, 14.0, None, [])
    a = m.build_parser().parse_args(["--tcp", "127.0.0.1:1", "--http", "viewer.example.org:0", "--no-log",
                                     "--history-bucket", "60", "--history-days", "1", "--allow-host", "x.example"])
    v = m.viewer_from_args(a)
    assert v.restart_on_error and v.state.history.bucket_s == 60 and v.state.history.maxlen == 1440
    assert v.allowed_hosts == ("x.example", "viewer.example.org")


def test_status_line_before_any_data():
    st = m.NmeaState()
    st.source_status = "tcp error: refused (retrying)"
    assert st.status_line() == ("WAITING FOR DATA: tcp error: refused (retrying); data never, last fix never")


def test_the_map_canvases_stay_transparent():
    """The page's charts get a dark canvas background; Leaflet draws the fixes on canvases too, and an opaque
    background on those hides every map tile (a dark map with only the markers)."""
    css = m.PAGE_HTML
    assert "canvas{" in css and ".leaflet-container canvas{" in css
    rule = css[css.index(".leaflet-container canvas{"):]
    rule = rule[:rule.index("}")]
    assert "background:transparent" in rule
    assert css.index(".leaflet-container canvas{") > css.index("canvas{")  # later in the sheet: it wins


def test_every_tile_request_says_where_it_comes_from():
    """OSM's tile policy forbids a referrer policy that hides the page from tile.openstreetmap.org: desktop Chrome got
    "Access blocked" for every tile (HTTP 200 and a normal picture, so no error anywhere).  The page
    itself sends no-referrer; each tile layer must override it with a policy that sends at least the origin."""
    import re

    layers = re.findall(r"L\.tileLayer\((.*?)\)\.addTo", m.PAGE_HTML, re.S)
    assert layers
    for call in layers:
        policy = re.search(r"referrerPolicy:'([a-z-]+)'", call)
        assert policy, "a tile layer without referrerPolicy inherits the page's no-referrer"
        assert policy.group(1) in ("origin", "strict-origin", "origin-when-cross-origin",
                                   "strict-origin-when-cross-origin", "unsafe-url"), policy.group(1)
        assert "openstreetmap.org/copyright" in call  # the licence credit the policy asks for
    assert "leaflet@1.9." in m.PAGE_HTML  # L.tileLayer knows referrerPolicy from 1.9.0 on
