"""firmware/lib/nav/nmea.c, geoid.c and nav_report.c: sentences parsed back by scripts/nmea_map.py's
parser and checked with an independent checksum; geoid table vs GeographicLib EGM96 values.

Run:  .venv/Scripts/python -m pytest -q -o addopts="" tests/test_fw_nmea.py
"""
from __future__ import annotations

import ctypes as C
import datetime as dt
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "host_tests"))
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "scripts"))

import fwnav as F  # noqa: E402
import nmea_map  # noqa: E402
from glonass import pvt  # noqa: E402

DATA = REPO / "tests" / "data"


@pytest.fixture(scope="module")
def L(mingw_gcc):  # skips without the mingw-w64 gcc (conftest.py)
    return F.lib()


def independent_checksum(sentence: str) -> bool:
    assert sentence.startswith("$") and sentence.endswith("\r\n")
    body, cs = sentence[1:-2].split("*")
    x = 0
    for ch in body.encode("ascii"):
        x ^= ch
    return "%02X" % x == cs and all(32 <= ord(c) < 127 for c in body)


# --------------------------------------------------------------------------
# formatting primitives and checksum
# --------------------------------------------------------------------------
class TestPrimitives:
    def test_put_uint_and_fixed(self, L):
        buf = C.create_string_buffer(32)
        for v, d, exp in [(0, 1, "0"), (7, 2, "07"), (123, 2, "123"), (4294967295, 1, "4294967295"), (5, 4, "0005")]:
            n = L.nmea_put_uint(buf, v, d)
            assert buf.raw[:n].decode() == exp
        for s, dec, mind, exp in [(1234, 2, 1, "12.34"), (5, 2, 1, "0.05"), (-5, 2, 1, "-0.05"), (-1234567, 3, 2, "-1234.567"),
                                  (90, 1, 1, "9.0"), (0, 6, 2, "00.000000"), (123456789012, 6, 2, "123456.789012")]:
            n = L.nmea_put_fixed(buf, s, dec, mind)
            assert buf.raw[:n].decode() == exp

    def test_checksum(self, L):
        body = b"GLGGA,120000.00,5545.132000,N,03736.936000,E,1,08,0.9,150.0,M,14.0,M,,"
        assert L.nmea_checksum(body, len(body)) == int(nmea_map.nmea_checksum(body.decode()), 16)


# --------------------------------------------------------------------------
# sentences
# --------------------------------------------------------------------------
def _fix(valid=True, n_view=9):
    f = F.NmeaFix()
    f.valid = 1 if valid else 0
    f.quality = 1
    f.fix_type = 3 if valid else 1
    f.has_time = 1
    f.utc_cs = 12 * 360000 + 34 * 6000 + 56 * 100 + 78  # 12:34:56.78
    f.has_date = 1
    f.year, f.month, f.day = 2026, 9, 30
    f.lat_e7 = 557522000  # 55.7522 N
    f.lon_e7 = -376156000  # 37.6156 W (sign exercised)
    f.alt_msl_cm = 15043
    f.geoid_sep_cm = 1447
    f.hdop_x100, f.pdop_x100, f.vdop_x100 = 95, 180, 153
    f.has_velocity = 1
    f.speed_mmps = 1234  # 1.234 m/s = 2.40 kn
    f.course_mdeg = 271456
    used = [1, 2, 5, 9, 14, 17, 22, 24]
    f.n_used = len(used)
    for i, s in enumerate(used):
        f.used_slots[i] = s
    f.n_view = n_view
    for i in range(n_view):
        f.view[i].slot = i + 1
        f.view[i].el_deg = 5 + 9 * i if i != 3 else -1
        f.view[i].az_deg = (37 * i) % 360
        f.view[i].cn0_dbhz = 30 + i if i != 5 else -1
    return f


class TestSentences:
    def test_course_empty_at_standstill(self, L):
        """Below NMEA_COURSE_MIN_MMPS (0.1 m/s) the course field is empty in RMC and VTG (a static
        receiver would otherwise print the heading of its velocity noise); speed is still printed."""
        f = _fix()
        f.course_mdeg = 203800
        for mmps, crs, kn in ((0, "", "0.00"), (99, "", "0.19"), (100, "203.8", "0.19"), (1234, "203.8", "2.40")):
            f.speed_mmps = mmps
            rmc = F.sentence("nmea_rmc", f)
            vtg = F.sentence("nmea_vtg", f)
            assert rmc.split(",")[7] == kn and rmc.split(",")[8] == crs, rmc
            assert vtg.split(",")[1] == crs and vtg.split(",")[5] == kn, vtg
            for sent in (rmc, vtg):
                body = sent[1:sent.index("*")]
                assert sent[sent.index("*") + 1:sent.index("*") + 3] == nmea_map.nmea_checksum(body)

    def test_estimated_fix_quality_6_mode_e(self, L):
        """The navigation filter coasting without satellites (nmea.h NMEA_QUALITY_ESTIMATED): GGA quality 6, RMC and
        VTG mode indicator E; a quality-1 fix keeps A."""
        f = _fix()
        assert F.sentence("nmea_rmc", f).split("*")[0].endswith(",A")
        f.quality = 6
        gga, rmc, vtg = (F.sentence(n, f) for n in ("nmea_gga", "nmea_rmc", "nmea_vtg"))
        assert gga.split(",")[6] == "6", gga
        assert rmc.split(",")[2] == "A" and rmc.split("*")[0].endswith(",E"), rmc
        assert vtg.split("*")[0].endswith(",E"), vtg
        for sent in (gga, rmc, vtg):
            body = sent[1:sent.index("*")]
            assert sent[sent.index("*") + 1:sent.index("*") + 3] == nmea_map.nmea_checksum(body)

    def test_epoch_parses_in_nmea_map(self, L):
        f = _fix()
        buf = C.create_string_buffer(2048)
        n = L.nmea_epoch(f, buf, 2048)
        text = buf.raw[:n].decode("ascii")
        lines = text.split("\r\n")[:-1]
        assert [ln[3:6] for ln in lines] == ["ZDA", "GGA", "RMC", "GSA", "GSV", "GSV", "GSV", "VTG"]
        state = nmea_map.NmeaState()
        for ln in lines:
            assert independent_checksum(ln + "\r\n"), ln
            assert nmea_map.split_sentence(ln) not in (None, False), ln
            state.feed_line(ln)
        fx = state.fix
        assert state.counters["bad_checksum"] == 0 and state.counters["malformed"] == 0
        assert fx["lat"] == pytest.approx(55.7522, abs=2e-8) and fx["lon"] == pytest.approx(-37.6156, abs=2e-8)
        assert fx["alt"] == 150.4 and fx["geoid_sep"] == 14.5 and fx["quality"] == 1 and fx["sats_used"] == 8
        assert fx["hdop"] == 1.0 and fx["pdop"] == 1.8 and fx["vdop"] == 1.5 and fx["fix_type"] == 3
        assert fx["utc_time"] == pytest.approx(12 * 3600 + 34 * 60 + 56.78) and fx["utc_date"] == "2026-09-30"
        assert fx["status"] == "A" and fx["mode"] == "A"
        assert fx["speed_kn"] == pytest.approx(1.234 / 0.514444, abs=0.006) and fx["course"] == 271.5
        sats = state.satellites()
        assert [s["num"] for s in sats] == list(range(1, 10)) and all(s["system"] == "GLONASS" for s in sats)
        assert [s["id"] for s in sats] == [65 + i for i in range(9)]
        assert sats[3]["el"] is None and sats[5]["cn0"] is None and sats[2]["cn0"] == 32 and sats[2]["el"] == 23
        assert sats[8]["az"] == (37 * 8) % 360
        used = {s["num"] for s in sats if s["used"]}
        assert used == {1, 2, 5, 9}  # slots in view and in GSA
        assert state.sats_in_view() == 9
        assert len(state.fixes) == 1

    def test_no_fix_epoch(self, L):
        f = _fix(valid=False, n_view=3)
        buf = C.create_string_buffer(1024)
        n = L.nmea_epoch(f, buf, 1024)
        lines = buf.raw[:n].decode().split("\r\n")[:-1]
        state = nmea_map.NmeaState()
        for ln in lines:
            assert independent_checksum(ln + "\r\n")
            state.feed_line(ln)
        gga = [ln for ln in lines if "GGA" in ln][0]
        assert gga.startswith("$GLGGA,123456.78,,,,,0,08,,,M,,M,,*")
        rmc = [ln for ln in lines if "RMC" in ln][0]
        assert rmc.startswith("$GLRMC,123456.78,V,,,,,,,300926,,,N*")
        gsa = [ln for ln in lines if "GSA" in ln][0]
        assert gsa.startswith("$GLGSA,A,1,,,,,,,,,,,,,,,*")
        assert state.fixes == [] and state.counters["gga_nofix"] == 1 and state.fix["quality"] == 0
        assert state.sats_in_view() == 3

    def test_gsv_multi_sentence_and_limits(self, L):
        for n_view in (0, 1, 4, 5, 12, 16):
            f = _fix(n_view=n_view)
            assert L.nmea_gsv_count(f) == max(1, (n_view + 3) // 4)
            state = nmea_map.NmeaState()
            for i in range(L.nmea_gsv_count(f)):
                s = F.sentence("nmea_gsv", f, i)
                assert independent_checksum(s)
                state.feed_line(s)
            assert len(state.satellites()) == n_view
            assert state.counters["gsv_incomplete"] == 0
        # a satellite tracked before the first fix: its C/N0 is known, its place in the sky is not (empty fields)
        f = F.NmeaFix()
        f.valid, f.n_view = 0, 2
        f.view[0].slot, f.view[0].el_deg, f.view[0].az_deg, f.view[0].cn0_dbhz = 1, -1, 0, 44
        f.view[1].slot, f.view[1].el_deg, f.view[1].az_deg, f.view[1].cn0_dbhz = 2, 30, 123, 40
        s = F.sentence("nmea_gsv", f, 0)
        assert ",65,,,44," in s and ",66,30,123,40" in s, s
        # buffer too small -> 0, nothing written past cap
        f = _fix()
        small = C.create_string_buffer(40)
        assert L.nmea_gga(f, small, 40) == 0

    def test_latlon_formatting_edges(self, L):
        f = _fix()
        for lat, lon in [(0, 0), (-899999999, 1799999999), (900000000, -1800000000), (12, -7), (-333333333, 1234567891)]:
            f.lat_e7, f.lon_e7 = lat, lon
            s = F.sentence("nmea_gga", f)
            talker, typ, fields = nmea_map.split_sentence(s)
            assert nmea_map.parse_latlon(fields[1], fields[2]) == pytest.approx(lat / 1e7, abs=2e-8)
            assert nmea_map.parse_latlon(fields[3], fields[4]) == pytest.approx(lon / 1e7, abs=2e-8)
            assert len(fields[1].split(".")[0]) == 4 and len(fields[3].split(".")[0]) == 5

    def test_speed_units(self, L):
        f = _fix()
        f.speed_mmps = 10000  # 10 m/s
        f.course_mdeg = 359960  # rounds to 0.0
        s = F.sentence("nmea_vtg", f)
        _, _, fields = nmea_map.split_sentence(s)
        assert fields[0] == "0.0" and fields[4] == "19.44" and fields[6] == "36.0" and fields[8] == "A"
        s = F.sentence("nmea_rmc", f)
        _, _, fields = nmea_map.split_sentence(s)
        assert fields[6] == "19.44" and fields[7] == "0.0"


# --------------------------------------------------------------------------
# geoid
# --------------------------------------------------------------------------
GEOID_SAMPLES = [  # (lat, lon, EGM96 m) GeographicLib GeoidEval, off-node check points
    (5, 75, -100.9321), (-5, 75, -90.0144), (15, 85, -83.1445), (-5, 145, 70.4041), (5, 125, 63.6957),
    (-15, 65, -30.9441), (35, 75, -28.4350), (45, 35, 21.6511), (-55, -65, 12.2516), (-45, 45, 45.6429),
    (65, -35, 55.9712), (25, -75, -43.2787), (-5, -75, 14.6103), (55, -55, 12.5062), (-25, 135, 13.3892),
    (35, 135, 36.3545), (-35, -175, 25.4425), (15, -65, -39.7866), (45, -125, -26.9045), (-65, 15, 19.7463),
    (5, -5, 25.6144), (65, 85, -20.8583), (-45, 165, -2.8349), (75, 15, 40.4073), (-15, -145, -2.7659),
    (35, -15, 46.4126), (-75, 105, -16.9115), (25, 55, -33.1228), (55, 105, -34.4851), (-35, 25, 26.0156),
    (55.7522, 37.6156, 14.4725), (-27.1250, -109.3443, -4.9998), (49.1442, 12.8789, 46.8553),
]
GEOID_NODES = [  # (lat, lon, EGM96 m) a few grid nodes, must be reproduced to the cm
    (90, 0, 13.6050), (-90, 0, -29.5350), (0, 0, 17.1630), (60, 0, 48.2280), (50, 0, 45.0389), (0, 80, -102.6869),
    (-10, 150, 78.4443), (30, -120, -42.4047), (80, 170, 1.9626), (-80, -180, -52.6083),
]


class TestGeoid:
    def test_nodes_exact(self, L):
        for lat, lon, n in GEOID_NODES:
            got = L.geoid_egm96_cm(int(round(lat * 1e7)), int(round(lon * 1e7)))
            assert abs(got / 100.0 - n) <= 0.011, (lat, lon, got, n)
        # longitude wrap: +180 == -180, and +190 == -170
        assert L.geoid_egm96_cm(-800000000, 1800000000) == L.geoid_egm96_cm(-800000000, -1800000000)
        assert L.geoid_egm96_cm(-800000000, 1900000000) == L.geoid_egm96_cm(-800000000, -1700000000)

    def test_bilinear_error_at_check_points(self, L):
        errs = []
        for lat, lon, truth in GEOID_SAMPLES:
            got = L.geoid_egm96_cm(int(round(lat * 1e7)), int(round(lon * 1e7))) / 100.0
            errs.append(got - truth)
        errs = np.array(errs)
        print(f"\ngeoid 10x10 bilinear vs EGM96 at {len(errs)} check points: rms {np.sqrt(np.mean(errs**2)):.2f} m, "
              f"max {np.max(np.abs(errs)):.2f} m")
        assert np.max(np.abs(errs)) < 15.0  # measured 14.1 m at 35N 75E (Karakoram)
        assert np.sqrt(np.mean(errs ** 2)) < 5.0
        # populated test sites: Moscow, Easter Island, Wettzell within 1.5 m
        for lat, lon, truth in GEOID_SAMPLES[-3:]:
            got = L.geoid_egm96_cm(int(round(lat * 1e7)), int(round(lon * 1e7))) / 100.0
            assert abs(got - truth) < 1.5

    def test_matches_python_bilinear_model(self, L):
        """The C fixed-point interpolation equals a float bilinear interpolation of the same table
        to 1 cm on a dense random sample (catches indexing/rounding slips)."""
        # rebuild the table from the C source (rows lat -90..90, cols lon -180..170)
        src = (REPO / "firmware" / "lib" / "nav" / "geoid.c").read_text(encoding="utf-8")
        rows = []
        for ln in src.splitlines():
            if ln.strip().startswith("/* lat"):
                rows.append([int(v) for v in ln.split("{")[1].split("}")[0].split(",")])
        grid = np.array(rows) / 100.0
        assert grid.shape == (19, 36)
        rng = np.random.default_rng(51)
        for _ in range(2000):
            lat = rng.uniform(-90, 90)
            lon = rng.uniform(-180, 180)
            fi, fj = (lat + 90) / 10, ((lon + 180) % 360) / 10
            i, j = min(int(fi), 17), int(fj)
            ti, tj = fi - i, fj - j
            j2 = (j + 1) % 36
            ref = (grid[i, j] * (1 - ti) * (1 - tj) + grid[i, j2] * (1 - ti) * tj + grid[i + 1, j] * ti * (1 - tj)
                   + grid[i + 1, j2] * ti * tj)
            got = L.geoid_egm96_cm(int(round(lat * 1e7)), int(round(lon * 1e7))) / 100.0
            assert abs(got - ref) < 0.02, (lat, lon, got, ref)


# --------------------------------------------------------------------------
# PVT solution -> NMEA (nav_report) using a reference vector
# --------------------------------------------------------------------------
class TestReport:
    def test_solution_to_sentences(self, L):
        doc = json.loads((DATA / "pvt_vectors.json").read_text(encoding="ascii"))
        case = [c for c in doc["cases"] if c["name"] == "wtzr_allsat_noisy_moving"][0]
        ephs = [pvt.ephemeris_from_json(e) for e in case["ephemerides"]]
        obs = [pvt.observation_from_json(o) for o in case["observations"]]
        cfg = pvt.config_from_json(case["config"])
        date = dt.date.fromisoformat(case["date"])
        day = F.day_from_date(date)
        sol = F.solve([F.obs_from_py(o) for o in obs], [F.eph_from_py(e) for e in ephs], case["receiver_time_s"], day,
                      F.config_from_py(cfg))
        assert sol.status == 0
        view = (F.ReportSat * len(obs))(*[F.ReportSat(o.slot, 1, o.cn0_dbhz) for o in obs])
        fix = F.NmeaFix()
        tau_c = -2.7939677238e-9
        L.nav_report_fix(sol, day, tau_c, view, len(obs), fix)
        assert fix.valid and fix.has_time and fix.has_date
        buf = C.create_string_buffer(2048)
        n = L.nmea_epoch(fix, buf, 2048)
        lines = buf.raw[:n].decode().split("\r\n")[:-1]
        state = nmea_map.NmeaState()
        for ln in lines:
            assert independent_checksum(ln + "\r\n")
            state.feed_line(ln)
        fx = state.fix
        exp = case["expected"]
        assert fx["lat"] == pytest.approx(exp["lat_deg"], abs=6e-8)  # 1e-7 deg quantisation = 1.1 cm
        assert fx["lon"] == pytest.approx(exp["lon_deg"], abs=6e-8)
        # UTC = GLONASS time - 3 h + tau_c, date rolls back to the UTC day
        t_glo = dt.datetime.combine(date, dt.time()) + dt.timedelta(seconds=exp["time_s"])
        t_utc = t_glo - dt.timedelta(hours=3) + dt.timedelta(seconds=tau_c)
        sod = t_utc.hour * 3600 + t_utc.minute * 60 + t_utc.second + t_utc.microsecond / 1e6
        assert fx["utc_time"] == pytest.approx(sod, abs=0.006) and fx["utc_date"] == t_utc.date().isoformat()
        # MSL altitude = ellipsoidal height - N (Wettzell N = 46.86 m EGM96; table gives 45.44)
        assert fx["geoid_sep"] == pytest.approx(45.4, abs=0.06)
        assert fx["alt"] == pytest.approx(exp["height_m"] - fx["geoid_sep"], abs=0.06)
        assert fx["sats_used"] == exp["n_used"] and fx["hdop"] == pytest.approx(exp["hdop"], abs=0.051)
        assert fx["pdop"] == pytest.approx(exp["pdop"], abs=0.051) and fx["vdop"] == pytest.approx(exp["vdop"], abs=0.051)
        # velocity: moving receiver case, ENU speed / course of the ECEF velocity
        v = np.array(exp["velocity_mps"])
        lat, lon = math.radians(exp["lat_deg"]), math.radians(exp["lon_deg"])
        e_ = np.array([-math.sin(lon), math.cos(lon), 0.0]) @ v
        n_ = np.array([-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)]) @ v
        assert fx["speed_kn"] == pytest.approx(math.hypot(e_, n_) / 0.514444, abs=0.006)
        assert fx["course"] == pytest.approx(math.degrees(math.atan2(e_, n_)) % 360, abs=0.06)
        sats = state.satellites()
        assert len(sats) == len(obs)
        used = sorted(s["num"] for s in sats if s["used"])
        assert used == sorted(int(s) for s in exp["residuals_m"])
        for s in sats:
            info = exp["sats"][str(s["num"])]
            assert s["el"] == round(info["elevation_deg"]) and s["az"] == round(info["azimuth_deg"]) % 360
            assert s["cn0"] == 45
        # a failed solve gives a no-fix epoch that still lists the satellites
        bad = F.PvtSolution.from_buffer_copy(sol)
        bad.status = 3
        L.nav_report_fix(bad, day, tau_c, view, len(obs), fix)
        assert not fix.valid and fix.n_view == len(obs) and fix.fix_type == 1
        s = F.sentence("nmea_gga", fix)
        assert ",0,00,,,M,,M,," in s
