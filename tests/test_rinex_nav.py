"""Tests for glonass.rinex_nav (RINEX 3.04 Table A10 / 2.11 GLONASS nav records).

Expected numbers are copied by hand from tests/data/glonass_brdc_2026263_trim.rnx.
"""

from __future__ import annotations

import datetime as dt
import gzip
from pathlib import Path

import pytest

from glonass import rinex_nav as rn

FIXTURE = Path(__file__).parent / "data" / "glonass_brdc_2026263_trim.rnx"


@pytest.fixture(scope="module")
def parsed():
    return rn.read_glonass_nav(FIXTURE)


def test_header(parsed):
    hdr, _ = parsed
    assert hdr.version == 3.04
    assert hdr.tau_c_s == pytest.approx(2.7939677238e-09, rel=1e-10)  # GLUT a0 = -TauC
    assert hdr.leap_seconds == 18


def test_records(parsed):
    _, ephs = parsed
    assert len(ephs) == 48
    groups = rn.by_slot(ephs)
    assert sorted(groups) == [1, 2, 14, 17]
    assert {s: g[0].freq_num for s, g in groups.items()} == {1: 1, 2: -4, 14: -7, 17: 4}
    assert all(len(g) == 12 for g in groups.values())
    assert all(e.healthy() for e in ephs)


def test_first_record_values_and_units(parsed):
    # R01 2026 09 20 18 15 00 1.861816272140E-04 9.094947017730E-13 6.480000000000E+04
    #      1.370304833980E+04 1.878437042240E+00-9.313225746150E-10 0.000000000000E+00
    #     -1.470133398440E+04-1.061170578000E+00 0.000000000000E+00 1.000000000000E+00
    #      1.570611474610E+04-2.630371093750E+00-1.862645149230E-09 0.000000000000E+00
    _, ephs = parsed
    e = ephs[0]
    assert e.slot == 1 and rn.toc_utc(e) == dt.datetime(2026, 9, 20, 18, 15)
    assert e.tb_s == 21 * 3600 + 15 * 60  # toc + 3 h, Moscow time
    assert e.date == dt.date(2026, 9, 20)
    assert e.tau_n_s == -1.861816272140e-04
    assert e.gamma_n == 9.094947017730e-13
    assert e.pos_m == pytest.approx((13703048.33980, -14701333.98440, 15706114.74610), abs=1e-6)
    assert e.vel_mps == pytest.approx((1878.437042240, -1061.170578000, -2630.371093750), abs=1e-9)
    assert e.acc_mps2 == pytest.approx((-9.313225746150e-7, 0.0, -1.862645149230e-6), abs=1e-18)
    assert e.age_days == 0 and e.health == 0
    assert e.extra["frame_time_s"] == 64800.0


def test_date_rolls_at_glonass_midnight(parsed):
    _, ephs = parsed
    e = next(x for x in ephs if x.slot == 1 and rn.toc_utc(x) == dt.datetime(2026, 9, 20, 21, 15))
    assert (e.tb_s, e.date) == (900.0, dt.date(2026, 9, 21))


def test_gzip_and_text_inputs(tmp_path, parsed):
    text = FIXTURE.read_text()
    gz = tmp_path / "x.rnx.gz"
    with gzip.open(gz, "wt") as fh:
        fh.write(text)
    assert rn.read_glonass_nav(gz)[1] == parsed[1]
    assert rn.parse_glonass_nav(text)[1] == parsed[1]


def test_duplicates_dropped_and_other_systems_skipped():
    text = FIXTURE.read_text()
    head, body = text.split("END OF HEADER\n")
    rec = body.splitlines()[:4]
    gps = [
        "G05 2026 09 20 18 00 00-1.000000000000E-04 0.000000000000E+00 0.000000000000E+00",
        *["     0.000000000000E+00 0.000000000000E+00 0.000000000000E+00 0.000000000000E+00"] * 7,
    ]
    t2 = head + "END OF HEADER\n" + "\n".join(gps + rec + rec) + "\n"
    _, ephs = rn.parse_glonass_nav(t2)
    assert len(ephs) == 1 and ephs[0].slot == 1


def test_rinex2_glonass_file():
    lines = [
        "     2.11           GLONASS NAV DATA                        RINEX VERSION / TYPE",
        "  2026     9    20    0.279396772380D-08                    CORR TO SYSTEM TIME",
        "                                                            END OF HEADER",
        " 1 26  9 20 18 15  0.0 0.186181627214D-03 0.909494701773D-12 0.648000000000D+05",
        "    0.137030483398D+05 0.187843704224D+01-0.931322574615D-09 0.000000000000D+00",
        "   -0.147013339844D+05-0.106117057800D+01 0.000000000000D+00 0.100000000000D+01",
        "    0.157061147461D+05-0.263037109375D+01-0.186264514923D-08 0.000000000000D+00",
    ]
    hdr, ephs = rn.parse_glonass_nav("\n".join(lines) + "\n")
    # RINEX 2 "CORR TO SYSTEM TIME" also stores -TauC
    assert hdr.tau_c_s == pytest.approx(-2.79396772380e-9)
    assert len(ephs) == 1
    e = ephs[0]
    assert rn.toc_utc(e) == dt.datetime(2026, 9, 20, 18, 15) and e.tb_s == 76500.0
    assert e.pos_m == pytest.approx((13703048.3398, -14701333.9844, 15706114.7461), abs=1e-4)
    assert e.freq_num == 1 and e.tau_n_s == pytest.approx(-1.86181627214e-4)


def test_rinex4_rejected():
    with pytest.raises(ValueError, match="RINEX 4"):
        rn.parse_glonass_nav(
            "     4.01           NAVIGATION DATA     M                   RINEX VERSION / TYPE\n"
            "                                                            END OF HEADER\n"
        )
