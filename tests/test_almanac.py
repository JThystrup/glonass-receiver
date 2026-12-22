"""Tests for glonass.almanac against the ICD 5.1 worked example A.3.2.3 (PDF p.64)."""

from __future__ import annotations

import datetime as dt

import numpy as np
import pytest

from glonass import navmsg as nm
from glonass.almanac import almanac_state, almanac_state_inertial, gmst_midnight

# ICD A.3.2.3 input: N^A = 615 (06.09.2001), values in half-cycles / seconds.
EXAMPLE = nm.AlmanacEntry(
    slot=1, channel=0, healthy=True, m_type=1, tau_a_s=0.0,
    lambda_sc=-0.189986229, t_lambda_s=27122.09375, delta_i_sc=0.011929512,
    delta_t_s=-2655.76171875, delta_t_dot=0.000549316, eps=0.001482010,
    omega_sc=0.440277100, na=615,
)  # fmt: skip
T_I = 33300.0
S0 = 6.02401539573
# ICD outcome in OXaYaZa (km, km/s; the ICD prints one velocity unit as "m/s" by mistake)
REF_POS_KM = np.array([10947.021572, 13078.978287, 18922.063362])
REF_VEL_KMPS = np.array([-3.375497, -0.161453, 2.060844])


def test_icd_worked_example():
    p, v, _ = almanac_state_inertial(EXAMPLE, 615, T_I, S0)
    assert np.linalg.norm(p - REF_POS_KM) < 0.5e-3  # < 0.5 m (ICD prints 1 mm digits; we get 0.14 m)
    assert np.abs(v - REF_VEL_KMPS).max() < 1e-6  # ICD prints 1 mm/s digits


def test_example_values_are_lsb_exact_and_roundtrip_through_strings():
    wa, wb = nm.almanac_to_strings(EXAMPLE)
    a = nm.almanac_from_strings(nm.decode_word(nm.with_string_number(wa, 6)),
                                nm.decode_word(nm.with_string_number(wb, 7)), na=615)  # fmt: skip
    for name in ("lambda_sc", "t_lambda_s", "delta_i_sc", "delta_t_s", "delta_t_dot", "eps", "omega_sc"):
        assert getattr(a, name) == pytest.approx(getattr(EXAMPLE, name), abs=1e-9), name
    p, _, _ = almanac_state_inertial(a, 615, T_I, S0)
    assert np.linalg.norm(p - REF_POS_KM) < 1e-3


def test_gmst_matches_icd_s0():
    # ICD S0 is *true* sidereal time; mean vs true differ by the equation of the
    # equinoxes (<= 1.2 s of time = 8.7e-5 rad).
    assert gmst_midnight(dt.date(2001, 9, 6)) == pytest.approx(S0, abs=1e-4)
    assert gmst_midnight(dt.date(2000, 1, 1)) == pytest.approx(1.7446, abs=1e-3)  # 6h39m52s


def test_earth_fixed_state():
    p_i, v_i, s = almanac_state_inertial(EXAMPLE, 615, T_I, S0)
    p, v = almanac_state(EXAMPLE, 615, T_I, s0_rad=S0)
    assert np.linalg.norm(p) == pytest.approx(np.linalg.norm(p_i) * 1e3, rel=1e-12)
    # inertial velocity = ECEF velocity + w x r
    w = np.array([0, 0, 7.292115e-5])
    vi_from_ecef = v + np.cross(w, p)
    assert np.linalg.norm(vi_from_ecef) == pytest.approx(np.linalg.norm(v_i) * 1e3, rel=1e-9)
    p2, _ = almanac_state(EXAMPLE, 615, T_I, date=dt.date(2001, 9, 6))
    assert np.linalg.norm(p2 - p) < 3e3  # GMST vs true sidereal: < 1e-4 rad * 25,500 km


def test_needs_na():
    with pytest.raises(ValueError):
        almanac_state_inertial(EXAMPLE.__class__(**{**EXAMPLE.__dict__, "na": None}), 615, T_I, S0)
