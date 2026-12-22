"""scripts/handoff_truth.py: the truth conventions of the hand-off debug sentences ($PGLNS,A / H / D,
firmware/gnss/nmea_out.h).  Synthetic sentences carrying the exact truth must grade to ~0 error; a
LOAD whose start_sample had passed must be graded at the sample where the channel really started."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
for p in (REPO, REPO / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import handoff_truth as HT  # noqa: E402


def _nmea(body: str) -> str:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}"


@pytest.fixture(scope="module")
def truth():
    return HT.Truth("a6_wtzr_gate")


def test_synthetic_truth_grades_to_zero(truth, tmp_path):
    k = 2
    ref = 40 * 19_200_000 + 1234
    cp = truth.code_phase(k, ref)
    dop = truth.doppler(k, ref)
    start = ref + 3 * 19_200_000
    cps = truth.code_phase(k, start)
    fcw = round((k * 562_500 + truth.doppler(k, start)) * 2**32 / 19.2e6) & 0xFFFFFFFF
    frac = round((cps % 1) * 2**32) & 0xFFFFFFFF
    late_now = start + 2_335_046   # a LOAD 121.6 ms late
    ep = start + int((511 - cps) / truth.code_rate(k, start) * 19.2e6) + 1  # the next code epoch
    assert truth.code_phase(k, ep) < 1.0
    epf = round(truth.code_phase(k, ep) * 2**32) & 0xFFFFFFFF  # replica at chip 0 + frac: ep must be an epoch
    lines = [
        "1.000 " + _nmea(f"PGLNS,A,40000,+{k},7,{round(dop)},{round(cp * 65536):X},{ref & 0xFFFFFFFF:X},4000,420"),
        "2.000 " + _nmea(f"PGLNS,H,43000,1,+{k},{start & 0xFFFFFFFF:X},{late_now & 0xFFFFFFFF:X},{int(cps)},{frac:X},"
                         f"{fcw:X},{ref & 0xFFFFFFFF:X}"),
        "2.100 " + _nmea(f"PGLNS,D,1,50,{ep & 0xFFFFFFFF:X},{epf:X},30000,100,20000,20000,{fcw:X},T"),
        "2.200 $PGLNS,A,1,+0,0,0,0,0,0,0*00",   # bad checksum: ignored
    ]
    log = tmp_path / "u.log"
    log.write_text("\n".join(lines))
    res = HT.analyse(HT.parse_log(log), truth, records=True)
    (a,) = res["acq"]
    assert abs(a["code_err_chips"]) < 1e-3 and abs(a["doppler_err_hz"]) < 0.6
    (h,) = res["handoff"]
    assert abs(h["code_err_at_start_chips"]) < 1e-6
    assert abs(h["doppler_err_hz"]) < 0.01
    assert abs(h["late_ms"] - 121.617) < 0.01
    # started 121.6 ms late with phases for start_sample: ~0.617 code periods off
    want = HT.wrap_chips(-(late_now - start) / 19.2e6 * truth.code_rate(k, start))
    assert abs(h["code_err_at_actual_start_chips"] - want) < 0.01 and abs(want) > 150
    assert abs(h["age_s"] - 3.0) < 1e-6 and abs(h["drift_from_doppler_err_chips"]) < 1e-3
    (r,) = res["records"]
    assert abs(r["code_err_chips"]) < 1e-6 and r["k"] == k


def test_no_satellite_on_k(truth, tmp_path):
    log = tmp_path / "u.log"
    log.write_text(_nmea("PGLNS,A,1000,-5,0,6500,1F509FE,9324C00,952,343"))
    res = HT.analyse(HT.parse_log(log), truth)
    assert res["acq"][0]["k"] == -5 and "code_err_chips" not in res["acq"][0]
