#!/usr/bin/env python
"""Build the harness scenarios (GLSC files + truth sidecars) from a real broadcast-ephemeris file.

    python scripts/make_scenarios.py [--out <build-root>/scenarios] [--only a_wtzr_cold ...]
    python scripts/make_scenarios.py --list

A scenario is what the virtual front end of a harness build plays in place of the antenna (glonass/scenario.py,
docs/reference/SCENARIO_E2E.md); ``carrier_load.py flash --scenario <name>.glsc`` writes it to the board.
Four of them, all from ``tests/data/glonass_brdc_2026263_1815_all.rnx`` (IGS BRDC 2026-09-20, tb 21:15 /
21:45 Moscow time) through :func:`glonass.scenario.build_scenario`:

  a_wtzr_cold    Wettzell (49.1442 N, 12.8789 E, 666 m), t0 = 76198.2 (a cold start 1.8 s before a
                 frame starts), 9 satellites, TCXO +0.42 ppm, RTC +0.37 s, default C/N0 model
                 37 + 10 sin(el) dB-Hz.
  a6_wtzr_gate   a_wtzr_cold restricted to its 6 highest satellites (same place, time, clock, seed):
                 6 tracked channels leave CPU time in every 1 Hz epoch of an XIP image, 9 do not.
  b_syd_1p5ppm   Sydney (33.8688 S, 151.2093 E, 58 m), t0 = 78200.0 (the 21:45 ephemeris set),
                 8 satellites (none shared with Wettzell's 'high' set, southern + eastern
                 hemisphere for the NMEA sign paths), TCXO +1.5 ppm (-2.4 kHz apparent LO offset:
                 acquisition search range + clock-drift estimation), RTC -0.8 s.
  c_bou_weak     Boulder (40.0150 N, 105.2705 W, 1655 m), t0 = 77950.0, 8 satellites, weak signals
                 36 + 4 sin(el) dB-Hz (36-40 dB-Hz), TCXO -0.6 ppm, RTC +0.2 s.

Duration: 210 s each.  The GLSC v1 header stores ``n_samples`` as u32, so a scenario at
19.2 MSPS can be at most 223.7 s long (``glonass.scenario.scenario_to_bytes`` raises beyond that).
210 s covers a cold start (strings 1-4 of every satellite within ~40 s of the first frame start even
with one lost string) and leaves > 150 s of 1 Hz fixes.

Outputs per scenario in ``--out``:
  <name>.glsc         the binary scenario (checked against the flash's 960 KiB scenario region)
  <name>.truth.json   :meth:`Scenario.truth_record` (per-second ranges, Doppler, clock...)
  <name>.json         the sidecar: truth lat/lon/h (ellipsoidal AND the firmware's MSL via its own
                      EGM96 table, firmware/lib/nav/geoid.c), clock, UTC start, satellite list with
                      Doppler extremes, flash fit, CRC-32, pass criteria
  index.json          name -> sidecar
"""

from __future__ import annotations

import argparse
import datetime as _dt
import json
import math
import re
import sys
import time
import zlib
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from glonass import devpaths  # noqa: E402  (build root + toolchain locations, env-overridable)

RINEX = ROOT / "tests" / "data" / "glonass_brdc_2026263_1815_all.rnx"
DEFAULT_OUT = devpaths.build("scenarios")
GEOID_C = ROOT / "firmware" / "lib" / "nav" / "geoid.c"
SIDECAR_FORMAT = "glonass-scenario-v1"
GLSC_V1_MAX_SAMPLES = 0xFFFF_FFFF

# Pass criteria for a run of the receiver on the scenario (in the sidecar, so a scenario can relax them).
# The receiver's accuracy goal is 5-10 m 3D RMS (static, open sky).  These scenarios are
# idealised -- the troposphere the scenario inserts is the one PVT removes, no ionosphere, no multipath,
# satellites on exactly the broadcast ephemeris -- so the error is tracking noise only (host run: H RMS
# ~3 m, V RMS ~6 m, 3D RMS ~7 m, mean E/N/U < 1 m).  A systematic error (geoid sign, datum, timing
# bias) of a few metres must fail: 3D RMS <= 10 m AND every mean ENU component < 3 m.  The mean
# horizontal / |vertical| figures are diagnostics (not part of the verdict).
DEFAULT_CRITERIA = {
    "ttff_max_s": 120.0,  # first fix after playback start
    "availability_min": 0.90,  # fraction of 1 Hz epochs with a fix, first fix .. end of window
    "rms3d_max_m": 10.0,  # 3D RMS of (E, N, dh) over the scored fixes
    "bias_max_m": 3.0,  # |mean E|, |mean N|, |mean U| each
    "min_fixes": 30,  # fewer scored fixes than this cannot pass
    "truth_min_fixes": 30,  # 'position fix vs truth VERIFIED' needs the accuracy checks on this many
    "h_mean_max_m": 5.0,  # diagnostic: mean horizontal (radial) error
    "v_mean_max_m": 10.0,  # diagnostic: mean |vertical| error (ellipsoidal: GGA MSL + GGA geoid separation)
}
GNSS_CFG_H = ROOT / "firmware" / "gnss" / "gnss_cfg.h"


def firmware_acq_span_hz(cfg_h: Path = GNSS_CFG_H) -> dict:
    """The firmware's cold-search Doppler span (gnss_cfg.h GNSS_ACQ_FD_MAX_HZ / GNSS_ACQ_FD_STEP_HZ): the
    outermost bins are centred at +-fd_max, so a satellite is covered up to fd_max + step / 2
    (b_syd_1p5ppm needs 6.66 kHz)."""
    text = Path(cfg_h).read_text(encoding="utf-8")
    fd = re.search(r"#define\s+GNSS_ACQ_FD_MAX_HZ\s+(\d+)", text)
    st = re.search(r"#define\s+GNSS_ACQ_FD_STEP_HZ\s+(\d+)", text)
    fd_max, step = int(fd.group(1)), int(st.group(1))
    return {"fd_max_hz": fd_max, "step_hz": step, "covered_hz": fd_max + step / 2}


@dataclass(frozen=True)
class GateScenario:
    name: str
    description: str
    lat_deg: float
    lon_deg: float
    height_m: float  # WGS-84 ellipsoidal
    t0_s: float
    duration_s: float = 210.0
    clock_offset_s: float = 0.37
    clock_ppm: float = 0.42
    cn0_lo_hi: tuple[float, float] = (37.0, 47.0)  # SineCn0Model(lo, hi); (37, 47) = default model
    seed: int = 7
    max_channels: int = 9
    mask_deg: float = 10.0
    date: str = "2026-09-20"
    expect_sats: tuple[int, int] = (6, 9)
    criteria: dict = field(default_factory=lambda: dict(DEFAULT_CRITERIA))
    # None: expected to PASS; else why it is expected to FAIL (a sensitivity probe)
    expected_fail: str | None = None


SCENARIOS: dict[str, GateScenario] = {s.name: s for s in (
    GateScenario("a_wtzr_cold", "Wettzell cold start (the default), 9 satellites, +0.42 ppm",
                 49.1442, 12.8789, 666.0, 76198.2, clock_offset_s=0.37, clock_ppm=0.42, seed=7,
                 expect_sats=(6, 9)),
    GateScenario("a6_wtzr_gate", "Wettzell cold start, the 6 highest satellites of a_wtzr_cold (6 channels fit the "
                 "1 Hz CPU budget of an XIP image)",
                 49.1442, 12.8789, 666.0, 76198.2, clock_offset_s=0.37, clock_ppm=0.42, seed=7, max_channels=6,
                 expect_sats=(6, 6)),
    GateScenario("b_syd_1p5ppm", "Sydney, other satellites/hemisphere, TCXO +1.5 ppm (acq range + clock estimation)",
                 -33.8688, 151.2093, 58.0, 78200.0, clock_offset_s=-0.8, clock_ppm=1.5, seed=21,
                 expect_sats=(7, 9)),
    GateScenario("c_bou_weak", "Boulder, weak signals 36-40 dB-Hz, TCXO -0.6 ppm -- SENSITIVITY PROBE, expected to FAIL",
                 40.0150, -105.2705, 1655.0, 77950.0, clock_offset_s=0.2, clock_ppm=-0.6,
                 cn0_lo_hi=(36.0, 40.0), seed=33, expect_sats=(6, 9),
                 expected_fail="every satellite (36-40 dB-Hz) is below the 41 dB-Hz acquisition threshold of the "
                               "2-snapshot search (docs/reference/ACQUISITION_DESIGN.md, CFAR rule): a sensitivity "
                               "probe -- a FAIL is the expected result, a PASS would mean the search is more "
                               "sensitive than designed"),
)}
DEFAULT_SCENARIO = "a_wtzr_cold"


# ------------------------------------------------------------------------------------ geoid
_GEOID_TABLE: list[list[int]] | None = None


def _geoid_table() -> list[list[int]]:
    """The firmware's 19 x 36 EGM96 table (cm), parsed from firmware/lib/nav/geoid.c."""
    global _GEOID_TABLE
    if _GEOID_TABLE is None:
        text = GEOID_C.read_text(encoding="utf-8")
        rows = re.findall(r"/\*\s*lat\s+-?\d+\s*\*/\s*\{([^}]*)\}", text)
        table = [[int(v) for v in r.replace("\n", " ").split(",") if v.strip()] for r in rows]
        if len(table) != 19 or any(len(r) != 36 for r in table):
            raise ValueError(f"unexpected geoid table shape in {GEOID_C}")
        _GEOID_TABLE = table
    return _GEOID_TABLE


def geoid_fw_m(lat_deg: float, lon_deg: float) -> float:
    """Geoid separation N (m) exactly as the firmware computes it (geoid_egm96_cm, integer math),
    so ``h_msl = h - N`` is the MSL altitude a perfect fix prints in GGA field 9."""
    t = _geoid_table()
    lat_e7 = int(round(lat_deg * 1e7))
    lon = int(round(lon_deg * 1e7))
    lat_e7 = max(-900000000, min(900000000, lat_e7))
    while lon >= 1800000000:
        lon -= 3600000000
    while lon < -1800000000:
        lon += 3600000000
    fi = lat_e7 + 900000000
    fj = lon + 1800000000
    i, j = fi // 100000000, fj // 100000000
    if i >= 18:
        i = 17
    ti = (fi - i * 100000000) // 10000
    tj = (fj - j * 100000000) // 10000
    j2 = (j + 1) % 36
    top = t[i][j] * (10000 - tj) + t[i][j2] * tj
    bot = t[i + 1][j] * (10000 - tj) + t[i + 1][j2] * tj
    val = top * (10000 - ti) + bot * ti
    cm = (val + 50000000) // 100000000 if val >= 0 else -((-val + 50000000) // 100000000)
    return cm / 100.0


# ------------------------------------------------------------------------------------ build
def build(gs: GateScenario, ephs=None, tau_c_s: float | None = None):
    """(Scenario, glsc bytes) of one scenario."""
    from glonass import scenario as S
    from glonass.rinex_nav import read_glonass_nav

    if ephs is None:
        hdr, ephs = read_glonass_nav(str(RINEX))
        tau_c_s = hdr.tau_c_s or 0.0
    n = int(round(gs.duration_s * 19.2e6))
    if n > GLSC_V1_MAX_SAMPLES:
        raise ValueError(f"{gs.name}: {gs.duration_s} s = {n} samples exceeds the GLSC v1 u32 n_samples "
                         f"(max {GLSC_V1_MAX_SAMPLES / 19.2e6:.1f} s at 19.2 MSPS)")
    spec = S.ScenarioSpec(
        receiver=S.ReceiverSpec(gs.lat_deg, gs.lon_deg, gs.height_m, gs.clock_offset_s, gs.clock_ppm, gs.mask_deg),
        t0_s=gs.t0_s, date=_dt.date.fromisoformat(gs.date), duration_s=gs.duration_s, ephemerides=ephs,
        tau_c_s=tau_c_s or 0.0, cn0_model=S.SineCn0Model(*gs.cn0_lo_hi), seed=gs.seed,
        max_channels=gs.max_channels)  # fmt: skip
    scn = S.build_scenario(spec)
    return scn, S.scenario_to_bytes(scn)


def sidecar(gs: GateScenario, scn, glsc: bytes, truth: dict, glsc_name: str, truth_name: str) -> dict:
    from glonass import scenario as S
    from glonass.constants import C

    n_geoid = geoid_fw_m(gs.lat_deg, gs.lon_deg)
    date = _dt.date.fromisoformat(gs.date)
    utc0 = S.utc_of_glonass(gs.t0_s, date)
    sats = []
    dmin, dmax = math.inf, -math.inf
    for s, ts in zip(scn.satellites, truth["satellites"]):
        dop = ts["doppler_hz"]
        dmin, dmax = min(dmin, min(dop)), max(dmax, max(dop))
        sats.append({"slot": s.slot, "k": s.k, "nmea_id": 64 + s.slot, "cn0_dbhz": round(s.cn0_dbhz, 2),
                     "el0_deg": round(s.el0_deg, 2), "az0_deg": round(s.az0_deg, 2),
                     "el_min_deg": round(min(ts["elevation_deg"]), 2),
                     "doppler_min_hz": round(min(dop), 1), "doppler_max_hz": round(max(dop), 1)})
    fit = S.scenario_flash_fit(len(glsc))
    lo_offset_hz = -gs.clock_ppm * 1e-6 * 1602.0e6  # apparent carrier offset of a fast TCXO
    return {
        "format": SIDECAR_FORMAT,
        "name": gs.name,
        "description": gs.description,
        "generated": time.strftime("%Y-%m-%d %H:%M:%S"),
        "source_rinex": str(RINEX.relative_to(ROOT)).replace("\\", "/"),
        "glsc": glsc_name,
        "glsc_bytes": len(glsc),
        "glsc_crc32": f"{zlib.crc32(glsc) & 0xFFFFFFFF:08x}",
        "full_truth": truth_name,
        "flash": fit,
        "truth": {
            "lat_deg": gs.lat_deg, "lon_deg": gs.lon_deg,
            "height_ellipsoid_m": gs.height_m,
            "geoid_sep_fw_m": n_geoid,
            "height_msl_fw_m": round(gs.height_m - n_geoid, 3),
            "ecef_m": truth["receiver"]["ecef_m"],
            "clock_offset_s": gs.clock_offset_s, "clock_ppm": gs.clock_ppm,
            "clock_rate_d": truth["receiver"]["clock_rate_d"],
            "clock_drift_m_per_s": C * truth["receiver"]["clock_rate_d"],
            "apparent_lo_offset_hz": round(lo_offset_hz, 1),
        },  # fmt: skip
        "time": {
            "t0_glonass_s": gs.t0_s, "date_moscow": gs.date,
            "utc_start": utc0.isoformat(timespec="milliseconds"),
            "utc_start_sod": (utc0 - _dt.datetime(utc0.year, utc0.month, utc0.day)).total_seconds(),
            "duration_s": gs.duration_s, "n_samples": scn.n_samples, "fs_hz": scn.spec.fs,
        },  # fmt: skip
        "receiver_model": {"elevation_mask_deg": gs.mask_deg, "max_channels": gs.max_channels, "seed": gs.seed,
                           "cn0_model": f"{gs.cn0_lo_hi[0]:g} + {gs.cn0_lo_hi[1] - gs.cn0_lo_hi[0]:g} sin(el) dB-Hz"},
        "satellites": sats,
        "n_satellites": len(sats),
        "doppler_span_hz": [round(dmin, 1), round(dmax, 1)],
        "acq_search_needed_hz": round(max(abs(dmin), abs(dmax)), 1),
        "acq_search_firmware": firmware_acq_span_hz(),
        "viewer_truth": f"{gs.lat_deg:.7f},{gs.lon_deg:.7f},{gs.height_m - n_geoid:.2f}",
        "criteria": dict(gs.criteria),
        "expected_result": "FAIL" if gs.expected_fail else "PASS",
        **({"expected_fail_reason": gs.expected_fail} if gs.expected_fail else {}),
    }


def acq_span_problem(sc: dict, span: dict | None = None) -> str | None:
    """Why the firmware's cold search cannot find every satellite of the scenario (None = it can)."""
    span = span or firmware_acq_span_hz()
    need = sc.get("acq_search_needed_hz")
    if need is not None and need > span["covered_hz"]:
        return (f"needs a +-{need:.0f} Hz Doppler search, the firmware covers +-{span['covered_hz']:.0f} Hz "
                f"(gnss_cfg.h GNSS_ACQ_FD_MAX_HZ {span['fd_max_hz']} + step/2): a satellite cannot be acquired")
    return None


def make(gs: GateScenario, out: Path, ephs=None, tau_c_s=None, log=print) -> dict:
    t0 = time.monotonic()
    scn, glsc = build(gs, ephs, tau_c_s)
    out.mkdir(parents=True, exist_ok=True)
    glsc_p, truth_p, side_p = out / f"{gs.name}.glsc", out / f"{gs.name}.truth.json", out / f"{gs.name}.json"
    glsc_p.write_bytes(glsc)
    truth = scn.truth_record()
    truth_p.write_text(json.dumps(truth) + "\n", encoding="ascii")
    sc = sidecar(gs, scn, glsc, truth, glsc_p.name, truth_p.name)
    side_p.write_text(json.dumps(sc, indent=1) + "\n", encoding="ascii")
    lo, hi = gs.expect_sats
    problems = []
    if not sc["flash"]["fits"]:
        problems.append(f"does not fit the flash scenario region: {sc['flash']}")
    if not lo <= sc["n_satellites"] <= hi:
        problems.append(f"{sc['n_satellites']} satellites, expected {lo}..{hi}")
    why = acq_span_problem(sc)
    if why:
        problems.append(why)
    sc["problems"] = problems
    log(f"{gs.name}: {len(glsc):,} B ({sc['flash']['fill_pct']:.1f} % of the scenario region, "
        f"{sc['flash']['offset']}..{sc['flash']['end']}), {sc['n_satellites']} sats "
        f"{[s['slot'] for s in sc['satellites']]}, Doppler {sc['doppler_span_hz']} Hz, "
        f"{time.monotonic() - t0:.1f} s" + (f"  PROBLEMS: {problems}" if problems else ""))
    return sc


def load_sidecar(path_or_name: str | Path, scen_dir: Path = DEFAULT_OUT) -> tuple[dict, Path]:
    """(sidecar dict, its directory) for a scenario name (in ``scen_dir``), a .json sidecar or a
    .glsc path (sidecar = same stem + .json)."""
    p = Path(path_or_name)
    if p.suffix == ".glsc":
        p = p.with_suffix(".json")
    elif p.suffix != ".json":
        p = Path(scen_dir) / f"{path_or_name}.json"
    sc = json.loads(p.read_text(encoding="utf-8"))
    if sc.get("format") != SIDECAR_FORMAT:
        raise ValueError(f"{p}: not a {SIDECAR_FORMAT} sidecar")
    return sc, p.parent


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--only", nargs="*", help="scenario names (default: all)")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args(argv)
    if a.list:
        for gs in SCENARIOS.values():
            print(f"{gs.name:14s} {gs.description}")
        return 0
    from glonass.rinex_nav import read_glonass_nav

    hdr, ephs = read_glonass_nav(str(RINEX))
    names = a.only or list(SCENARIOS)
    index, bad = {}, 0
    for nm in names:
        sc = make(SCENARIOS[nm], a.out, ephs, hdr.tau_c_s or 0.0)
        index[nm] = f"{nm}.json"
        bad += bool(sc["problems"])
    idx_p = a.out / "index.json"
    try:
        old = json.loads(idx_p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        old = {}
    old.update(index)
    idx_p.write_text(json.dumps({"default": DEFAULT_SCENARIO, **{k: v for k, v in old.items() if k != "default"}},
                                indent=1) + "\n", encoding="ascii")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
