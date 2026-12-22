"""scripts/make_scenarios.py: the scenario files a harness build plays, and the sidecars that say what is in them.

Most of it runs on one short scenario (Wettzell, 60 s) made here from the broadcast ephemerides in tests/data.  The
four full scenarios are checked where they have been generated (<build-root>/scenarios).
"""

from __future__ import annotations

import json
import sys
import zlib
from pathlib import Path

import pytest

from glonass import boards, devpaths
from glonass import scenario as S

REPO = Path(__file__).resolve().parents[1]
for _p in (str(REPO / "scripts"), str(REPO / "firmware" / "host_tests")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import carrier_load  # noqa: E402
import make_scenarios as MS  # noqa: E402

MINI = MS.GateScenario("t_mini", "test: Wettzell 60 s", 49.1442, 12.8789, 666.0, 76198.2, duration_s=60.0,
                       seed=5, max_channels=6, expect_sats=(6, 6))


@pytest.fixture(scope="module")
def scen_dir(tmp_path_factory):
    d = tmp_path_factory.mktemp("scen")
    sc = MS.make(MINI, d, log=lambda m: None)
    assert not sc["problems"], sc["problems"]
    return d


@pytest.fixture(scope="module")
def sidecar(scen_dir):
    sc, d = MS.load_sidecar("t_mini", scen_dir)
    assert d == scen_dir
    return sc


def test_the_sidecar_describes_the_file(scen_dir, sidecar):
    glsc = (scen_dir / sidecar["glsc"]).read_bytes()
    hdr = S.read_scenario_header(glsc)
    assert hdr["file_length"] == len(glsc) == sidecar["glsc_bytes"]
    assert f"{zlib.crc32(glsc) & 0xFFFFFFFF:08x}" == sidecar["glsc_crc32"]
    assert hdr["t0_s"] == sidecar["time"]["t0_glonass_s"] == 76198.2
    assert abs(hdr["duration_s"] - 60.0) < 1e-9 and hdr["n_ch"] == sidecar["n_satellites"] == 6
    assert sidecar["time"]["utc_start"] == "2026-09-20T18:09:58.200"
    assert all(s["nmea_id"] == 64 + s["slot"] for s in sidecar["satellites"])
    assert sidecar["expected_result"] == "PASS" and "expected_fail_reason" not in sidecar
    # the scenario file decodes (records + symbols), as the firmware will replay it
    f = S.read_scenario_file(scen_dir / sidecar["glsc"])
    assert [c["slot"] for c in f.channels] == [s["slot"] for s in sidecar["satellites"]]


def test_the_sidecar_carries_the_truth(sidecar):
    t = sidecar["truth"]
    assert (t["lat_deg"], t["lon_deg"], t["height_ellipsoid_m"]) == (49.1442, 12.8789, 666.0)
    assert t["height_msl_fw_m"] == pytest.approx(666.0 - t["geoid_sep_fw_m"])
    assert 40 < t["geoid_sep_fw_m"] < 50  # EGM96 at Wettzell ~ 47 m (coarse firmware table)
    assert sidecar["viewer_truth"].count(",") == 2


def test_the_file_fits_the_boards_scenario_region(scen_dir, sidecar):
    region = boards.CARRIER.flash.region("scenario")
    fit = sidecar["flash"]
    assert fit["fits"] and int(fit["offset"], 0) == region.offset == S.SCENARIO_FLASH_OFFSET
    assert region.size == S.SCENARIO_FLASH_MAX and int(fit["end"], 0) <= region.end
    assert carrier_load.scenario_problems(scen_dir / sidecar["glsc"]) == []
    # scenario_flash_fit's edges: the last byte of the region, one more, and an offset off the erase blocks
    assert S.scenario_flash_fit(S.SCENARIO_FLASH_MAX)["fits"] and not S.scenario_flash_fit(S.SCENARIO_FLASH_MAX + 1)["fits"]
    assert not S.scenario_flash_fit(1000, offset=S.SCENARIO_FLASH_OFFSET + 0x100)["fits"]
    assert not S.scenario_flash_fit(1000, offset=S.SCENARIO_FLASH_OFFSET - 0x10000)["fits"]  # the firmware's region


def test_the_loader_refuses_what_is_no_scenario_or_too_long(scen_dir, sidecar, tmp_path):
    glsc = (scen_dir / sidecar["glsc"]).read_bytes()
    p = tmp_path / "x.glsc"
    p.write_bytes(b"XXXX" + glsc[4:])
    assert any("not a GLSC scenario file" in m for m in carrier_load.scenario_problems(p))
    p.write_bytes(glsc[:64] + bytes(S.SCENARIO_FLASH_MAX + 1 - 64))
    assert any("scenario region holds 0xF0000 B" in m for m in carrier_load.scenario_problems(p))
    with pytest.raises(ValueError, match="not a GLSC v1"):
        S.read_scenario_header(b"XXXX" + glsc[4:])
    with pytest.raises(ValueError, match="shorter than"):
        S.read_scenario_header(glsc[:63])


def test_glsc_v1_duration_limit():
    """n_samples is a 32-bit count: 223.7 s at 19.2 MSPS."""
    with pytest.raises(ValueError, match="u32"):
        MS.build(MS.GateScenario("x", "", 49.1, 12.9, 600.0, 76198.2, duration_s=230.0))


def test_scenario_definitions():
    a, a6, b, c = (MS.SCENARIOS[n] for n in ("a_wtzr_cold", "a6_wtzr_gate", "b_syd_1p5ppm", "c_bou_weak"))
    assert (a.lat_deg, a.t0_s) == (49.1442, 76198.2) and a.duration_s >= 150
    assert (a6.lat_deg, a6.t0_s, a6.seed, a6.max_channels) == (a.lat_deg, a.t0_s, a.seed, 6)
    assert b.clock_ppm == 1.5 and (b.lat_deg, b.lon_deg) != (a.lat_deg, a.lon_deg) and b.t0_s != a.t0_s
    assert b.expect_sats == (7, 9)
    assert c.cn0_lo_hi == (36.0, 40.0)
    for gs in (a, a6, b, c):
        assert gs.duration_s * 19.2e6 <= MS.GLSC_V1_MAX_SAMPLES
    assert S.SineCn0Model(37, 47)(30.0) == pytest.approx(S.default_cn0_model(30.0))
    assert [n for n, gs in MS.SCENARIOS.items() if gs.expected_fail] == ["c_bou_weak"]  # the sensitivity probe


def test_doppler_span_against_the_firmwares_search():
    """The span is read from gnss_cfg.h; a scenario with a satellite outside it could never pass."""
    assert MS.firmware_acq_span_hz() == {"fd_max_hz": 8000, "step_hz": 500, "covered_hz": 8250.0}
    assert MS.acq_span_problem({"acq_search_needed_hz": 6655.8}) is None
    assert "cannot be acquired" in MS.acq_span_problem({"acq_search_needed_hz": 8300.0})


def test_geoid_port_matches_the_firmwares_table(mingw_gcc):
    """geoid_fw_m is a Python port of firmware/lib/nav/geoid.c: equal to the compiled one to the centimetre."""
    import fwnav

    L = fwnav.lib()
    for lat, lon in [(49.1442, 12.8789), (-33.8688, 151.2093), (64.15, -21.94), (0.0, 0.0), (89.9, 179.99),
                     (-90.0, -180.0), (35.0, 75.0), (12.3456789, -45.6789)]:
        want = L.geoid_egm96_cm(int(round(lat * 1e7)), int(round(lon * 1e7)))
        assert round(MS.geoid_fw_m(lat, lon) * 100) == want, (lat, lon)


GEN = devpaths.build("scenarios")


@pytest.mark.skipif(not (GEN / "index.json").exists(), reason="scenarios not generated (scripts/make_scenarios.py)")
@pytest.mark.parametrize("name", list(MS.SCENARIOS))
def test_generated_scenarios(name):
    sc, d = MS.load_sidecar(name, GEN)
    glsc = (d / sc["glsc"]).read_bytes()
    assert f"{zlib.crc32(glsc) & 0xFFFFFFFF:08x}" == sc["glsc_crc32"]
    assert sc["flash"]["fits"] and carrier_load.scenario_problems(d / sc["glsc"]) == []
    lo, hi = MS.SCENARIOS[name].expect_sats
    assert lo <= sc["n_satellites"] <= hi and sc["time"]["duration_s"] >= 150
    assert sc["truth"]["clock_ppm"] == MS.SCENARIOS[name].clock_ppm
    assert MS.acq_span_problem(sc) is None
    assert sc["expected_result"] == ("FAIL" if name == "c_bou_weak" else "PASS")
    if name == "c_bou_weak":
        assert all(36.0 <= s["cn0_dbhz"] <= 40.0 for s in sc["satellites"])
    if name == "b_syd_1p5ppm":
        assert sc["truth"]["apparent_lo_offset_hz"] == pytest.approx(-2403.0)
        assert sc["truth"]["lat_deg"] < 0 < sc["truth"]["lon_deg"]
    truth = json.loads((d / sc["full_truth"]).read_text())
    assert truth["receiver"]["clock_ppm"] == sc["truth"]["clock_ppm"]
