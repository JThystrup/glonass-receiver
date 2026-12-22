"""Generate tests/data/pvt_vectors.json -- reference vectors for the C PVT port.

Each case holds the complete solver input (ephemerides as used, observations,
receiver time, GLONASS date, PVTConfig) and either the expected solution
(``glonass.pvt.solution_to_json``) or the expected error status. The truth used to
synthesise the observations is included for information. Everything is derived
from the real IGS broadcast fixtures in tests/data/ and a seeded RNG, so the file
is reproducible bit-for-bit:

    python scripts/make_pvt_vectors.py            # writes tests/data/pvt_vectors.json

tests/test_pvt.py re-solves every case and requires the stored outputs back.
"""

from __future__ import annotations

import datetime as dt
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from glonass import pvt  # noqa: E402
from glonass.rinex_nav import read_glonass_nav  # noqa: E402

DATA = ROOT / "tests" / "data"
OUT = DATA / "pvt_vectors.json"

# Reference sites (rounded coordinates near the IGS stations; used as exact truth).
SITES = {
    "ISPA": (-27.1250, -109.3443, 112.0),  # Easter Island, Chile
    "WTZR": (49.1442, 12.8789, 666.0),  # Wettzell, Germany
}


def site_ecef(name: str) -> np.ndarray:
    lat, lon, h = SITES[name]
    return pvt.geodetic_to_ecef(math.radians(lat), math.radians(lon), h)


def _case(name, ephs, epoch, date, cfg, truth, note):
    used = {o.slot for o in epoch.observations}
    eph_used = [
        pvt.select_ephemeris(ephs, s, epoch.receiver_time_s, date) for s in sorted(used)
    ]
    case = {
        "name": name,
        "note": note,
        "receiver_time_s": epoch.receiver_time_s,
        "date": date.isoformat() if date else None,
        "config": pvt.config_to_json(cfg),
        "ephemerides": [pvt.ephemeris_to_json(e) for e in eph_used if e is not None],
        "observations": [pvt.observation_to_json(o) for o in epoch.observations],
        "truth": truth,
    }
    try:
        sol = pvt.solve_pvt(epoch.observations, {e.slot: e for e in eph_used}, epoch.receiver_time_s,
                            date=date, config=cfg)  # fmt: skip
        case["expected"] = pvt.solution_to_json(sol)
    except pvt.PVTError as ex:
        case["expected"] = {"status": ex.code, "status_name": ex.name}
    return case


def build() -> dict:
    _, e4 = read_glonass_nav(DATA / "glonass_brdc_2026263_trim.rnx")
    _, ea = read_glonass_nav(DATA / "glonass_brdc_2026263_1815_all.rnx")
    cases = []

    # 1. Easter Island, 4 satellites, 50 ms before GLONASS midnight, noiseless.
    r = site_ecef("ISPA")
    ep = pvt.synthesize_observations(e4, r, 86399.95, rx_clock_bias_s=1.234e-3,
                                     date=dt.date(2026, 9, 20))  # fmt: skip
    cases.append(_case("ispa_4sat_midnight_noiseless", e4, ep, dt.date(2026, 9, 20), pvt.PVTConfig(),
                       {"ecef_m": list(r), "clock_bias_s": 1.234e-3, "site": "ISPA"},
                       "4 satellites, receiver time 23:59:59.95 MT, tb 23:45; noiseless"))  # fmt: skip

    # 2. Same, 20 ms after midnight: transmit time in the previous GLONASS day.
    ep = pvt.synthesize_observations(e4, r, 0.02, rx_clock_bias_s=-0.5e-3, date=dt.date(2026, 9, 21))
    cases.append(_case("ispa_4sat_after_midnight_noiseless", e4, ep, dt.date(2026, 9, 21), pvt.PVTConfig(),
                       {"ecef_m": list(r), "clock_bias_s": -0.5e-3, "site": "ISPA"},
                       "receiver time 00:00:00.02 MT on the next date; transmit times wrap"))  # fmt: skip

    # 3. Wettzell, all visible satellites, moving receiver, seeded noise, Doppler.
    r = site_ecef("WTZR")
    rng = np.random.default_rng(20260929)
    ep = pvt.synthesize_observations(ea, r, 77100.0, rx_clock_bias_s=3.3e-4, rx_vel_mps=(12.0, -7.5, 1.25),
                                     rx_clock_drift=2.5e-8, pseudorange_noise_m=5.0, doppler_noise_hz=0.5,
                                     rng=rng, date=dt.date(2026, 9, 20))  # fmt: skip
    cases.append(_case("wtzr_allsat_noisy_moving", ea, ep, dt.date(2026, 9, 20), pvt.PVTConfig(),
                       {"ecef_m": list(r), "clock_bias_s": 3.3e-4, "vel_mps": [12.0, -7.5, 1.25],
                        "clock_drift": 2.5e-8, "site": "WTZR"},
                       "5 m pseudorange / 0.5 Hz Doppler noise (seed 20260929); 10 deg mask drops R12"))  # fmt: skip

    # 4. Wettzell, transmit-time observations with IFB, noiseless.
    ifb = [float(v) for v in np.round(np.random.default_rng(7).uniform(-3, 3, pvt.N_CHANNELS), 3)]
    ep = pvt.synthesize_observations(ea, r, 77100.0, rx_clock_bias_s=2.0e-3, ifb_m=ifb, as_transmit_time=True,
                                     date=dt.date(2026, 9, 20))  # fmt: skip
    cases.append(_case("wtzr_transmit_time_ifb", ea, ep, dt.date(2026, 9, 20), pvt.PVTConfig(ifb_m=ifb),
                       {"ecef_m": list(r), "clock_bias_s": 2.0e-3, "site": "WTZR"},
                       "observations as satellite transmit times; per-k IFB applied"))  # fmt: skip

    # 5. Error: only 3 satellites.
    ep3 = pvt.SyntheticEpoch(ep.observations[:3], ep.receiver_time_s, {})
    cases.append(_case("error_three_satellites", ea, ep3, dt.date(2026, 9, 20), pvt.PVTConfig(), {},
                       "expects TOO_FEW_SATELLITES"))  # fmt: skip

    # 6. Error: pseudoranges consistent with 18:25 UTC but receiver time labelled 5 s late.
    ep = pvt.synthesize_observations(ea, r, 77100.0, rx_clock_bias_s=1e-4, date=dt.date(2026, 9, 20))
    ep = pvt.SyntheticEpoch(ep.observations, ep.receiver_time_s + 5.0, {})
    cases.append(_case("error_receiver_time_5s", ea, ep, dt.date(2026, 9, 20), pvt.PVTConfig(), {},
                       "expects RESIDUALS"))  # fmt: skip

    # 7. Error: the ephemerides are from the previous day.
    ep = pvt.synthesize_observations(ea, r, 77100.0, date=dt.date(2026, 9, 20))
    cases.append(_case("error_wrong_date", ea, ep, dt.date(2026, 9, 21), pvt.PVTConfig(), {},
                       "receiver date one day after the ephemerides; expects EPHEMERIS_AGE"))  # fmt: skip

    return {
        "description": "GLONASS PVT reference vectors for the firmware port; see glonass/pvt.py notes",
        "generator": "scripts/make_pvt_vectors.py",
        "units": "m, s, m/s, deg; times are GLONASS seconds of day; dates are Moscow-time dates",
        "status_codes": {str(k): v for k, v in pvt.STATUS_NAMES.items()},
        "cases": cases,
    }


def main() -> None:
    doc = build()
    OUT.write_text(json.dumps(doc, indent=1) + "\n", encoding="ascii", newline="\n")
    print(f"wrote {OUT} ({OUT.stat().st_size} bytes, {len(doc['cases'])} cases)")


if __name__ == "__main__":
    main()
