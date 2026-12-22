"""firmware/lib/nav executed as rv32im code inside rv32sim.py (no hardware): correctness of the
cross-compiled build against the host DLL, the measured cycle estimate, and the stack budget.

Run:  .venv/Scripts/python -m pytest -q -o addopts="" tests/test_fw_nav_rv32.py
Everything comes from one call of firmware/host_tests/cycle_estimate.estimate(8) (~25 s: cross
build + ~15 M simulated instructions), see its docstring for the cycle model and calibration.
The numbers asserted here are the ones firmware/lib/nav/README.md quotes.
"""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "host_tests"))
sys.path.insert(0, str(REPO))

import build_nav_dll as b  # noqa: E402

pytestmark = pytest.mark.skipif(not b.RISCV_GCC.exists(), reason="RISC-V cross compiler not installed (RISCV_GCC_DIR)")


@pytest.fixture(scope="module")
def est(mingw_gcc):  # the host DLL it is compared with needs the mingw-w64 gcc (conftest.py)
    import cycle_estimate as ce

    r = ce.estimate(8)
    print("\n" + ce.fmt(r))
    return r


class TestCalibration:
    def test_kernel_reproduces_the_board(self, est):
        """The RK4 kernel timed on hardware (firmware/host_tests/rk4_kernel.c) runs bit-identically in the
        simulator (its checksum word) and the two-parameter fit predicts the two hardware timings it was
        not fitted on within 3%."""
        c = est["calibration"]
        assert c["kernel_chk_ok"], c["kernel_chk"]
        p24, m24 = c["flash24_step_predicted_vs_measured"]
        pc, mc = c["bram_cold_step_predicted_vs_measured"]
        assert abs(p24 / m24 - 1.0) < 0.03
        assert abs(pc / mc - 1.0) < 0.03
        assert 0.5 < c["a_core_scale"] < 1.1 and 0.4 < c["k_imiss_scale"] < 1.0
        # the simulated warm kernel step alone (no misses) already lands within 3% of the board:
        # the pipeline model is not the uncertainty, the direct-mapped cache's conflict misses are
        assert abs(c["sim_warm_step"]["core_cycles"] / est["board"]["rk4_step_bram"] - 1.0) < 0.03


class TestTargetCorrectness:
    def test_cold_fix_identical_to_host(self, est):
        m = est["measurements"]["cold_fix_pvt_solve"]
        assert m["target_minus_host_m"] == 0.0  # newlib vs mingw libm makes no difference here
        assert m["fix_error_m"] < 1e-3 and m["iterations"] == 8

    def test_rk4_step_identical_to_host(self, est):
        assert est["measurements"]["glo_rk4_step_60s_warm"]["max_diff_vs_host"] == 0.0

    def test_nmea_identical_to_host(self, est):
        m = est["measurements"]["nav_report_and_nmea_epoch"]
        assert m["same_as_host"] and 350 < m["bytes"] < 600

    def test_warm_starts(self, est):
        m = est["measurements"]
        # reference behaviour: x0 = last fix still costs 1 coarse + 4 fine iterations
        assert m["warm_x0_coarse_and_fine"]["iterations"] == 5
        # skip_coarse: fine phase straight from the last fix
        assert m["warm_x0_skip_coarse"]["iterations"] <= 3
        assert m["steady_state_pvt_solve_prop"]["iterations"] <= 3
        for k in ("warm_x0_coarse_and_fine", "warm_x0_skip_coarse", "steady_state_pvt_solve_prop"):
            assert m[k]["vs_cold_m"] < 2e-3, k


class TestBudget:
    def test_cold_fix_and_steady_state_from_bram(self, est):
        cold = est["cold_fix_ms"]
        steady = est["steady_state_ms"]
        assert cold["bram"] < est["budget_ms"], cold
        assert steady["bram"] < 150.0, steady
        # even every simulated miss taken at face value keeps the cold fix inside the budget
        assert est["measurements"]["cold_fix_pvt_solve"]["ms_uncorrected_misses"]["bram"] < est["budget_ms"]

    def test_flash_does_not_fit(self, est):
        """Documented verdict: execute-in-place from SPI flash misses the budget even in steady state."""
        assert est["steady_state_ms"]["flash24"] > est["budget_ms"]
        assert est["cold_fix_ms"]["flash24"] > 3 * est["budget_ms"]

    def test_icache_footprint_exceeds_cache(self, est):
        m = est["measurements"]["cold_fix_pvt_solve"]
        assert m["icache_lines"] * 32 > 24_000  # ~33 KB of code through a 4 KiB I-cache: the flash caveat

    def test_stack(self, est):
        """pvt_solve_prop's static frame and the nav path's stack high-water, as the README quotes them: with
        the position engine in the receiver the frame is on the firmware's deepest stack path
        (firmware/gnss/host/gnss_map.py).  The bands pin the values (growth or a broken measurement shows);
        the 8 KiB budget is the requirement."""
        s = est["stack"]
        assert 4200 <= s["static_frames"]["pvt_solve_prop"] <= 4500
        assert 5200 < s["high_water_cold_fix"] < 5800
        assert s["high_water_cold_fix"] < 8192  # budget 8 KiB of stack for the nav path
        assert s["high_water_steady_state"] < 8192 and s["high_water_report"] < 1024
