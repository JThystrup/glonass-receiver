"""The carrier's pin constraints, gateware/boards/carrier.lpf.

The file is GENERATED from hardware/lib/carrier_pin_allocation.json by gateware/tools/gen_carrier_lpf.py; the committed
copy must be byte-identical to a fresh regeneration, so a pin change on the hardware side cannot silently diverge from
the gateware.  The rest pins what the board depends on: the RF module's signals, the I/O standard and pull per rail,
the clock inputs, and the balls that must stay unused.
"""

from __future__ import annotations

import importlib.util
import json
import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
BOARDS = REPO / "gateware" / "boards"
CARRIER_LPF = BOARDS / "carrier.lpf"
GEN = REPO / "gateware" / "tools" / "gen_carrier_lpf.py"

J1_PORTS = {
    "clkout_19m2", "adc_i1", "adc_i0", "adc_q1", "adc_q0",
    "spi_cs_n", "spi_sclk", "spi_sdata", "pll_ld", "antflag",
}

LOCATE_RE = re.compile(r'^LOCATE\s+COMP\s+"([^"]+)"\s+SITE\s+"([^"]+)"\s*;', re.M)
IOBUF_RE = re.compile(r'^IOBUF\s+PORT\s+"([^"]+)"\s+([^;]*);', re.M)
FREQ_RE = re.compile(r'^FREQUENCY\s+PORT\s+"([^"]+)"\s+([0-9.]+)\s*MHz\s*;', re.M)


def _load_gen():
    spec = importlib.util.spec_from_file_location("gen_carrier_lpf", GEN)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _read(path: Path) -> str:
    return path.read_text(encoding="utf-8").replace("\r\n", "\n")


def _parse(text: str):
    locate = dict(LOCATE_RE.findall(text))
    iobuf = {}
    for port, attrs in IOBUF_RE.findall(text):
        iobuf[port] = dict(kv.split("=", 1) for kv in attrs.split())
    freq = {port: float(mhz) for port, mhz in FREQ_RE.findall(text)}
    return locate, iobuf, freq


@pytest.fixture(scope="module")
def gen():
    return _load_gen()


@pytest.fixture(scope="module")
def carrier():
    return _parse(_read(CARRIER_LPF))


def test_carrier_lpf_regenerates_identically(gen, tmp_path):
    out = tmp_path / "carrier.lpf"
    assert gen.main(["-o", str(out)]) == 0
    assert _read(out) == _read(CARRIER_LPF), (
        "gateware/boards/carrier.lpf is stale: rerun python gateware/tools/gen_carrier_lpf.py"
    )
    # and the generator's own --check agrees
    assert gen.main(["--check"]) == 0


def test_carrier_lpf_is_deterministic(gen):
    assert gen.generate() == gen.generate()


def test_carrier_every_j1_signal_present(carrier):
    locate, iobuf, _ = carrier
    missing = J1_PORTS - set(locate)
    assert not missing, f"J1 ports without LOCATE: {sorted(missing)}"
    assert J1_PORTS <= set(iobuf), "every J1 port needs an IOBUF line"


def test_carrier_a7_is_clkout_19m2(carrier):
    """The 19.2 MHz sample clock enters on a TRUE primary-clock pad (A7 = PT29A/PCLKT0_0, bank 0), not on the
    complement half of a pair (PCLKC...)."""
    locate, iobuf, _ = carrier
    assert locate["clkout_19m2"] == "A7"
    assert iobuf["clkout_19m2"]["IO_TYPE"] == "LVCMOS33"


def test_carrier_j1_matches_pin_allocation_json(carrier):
    """Every unitB_rf ball in the authority JSON is exactly where the LPF puts it."""
    locate, _, _ = carrier
    alloc = json.loads((REPO / "hardware" / "lib" / "carrier_pin_allocation.json").read_text(encoding="utf-8"))
    rf = alloc["blocks"]["unitB_rf"]["assignments"]
    assert {net.lower(): ball for net, ball in rf.items()} == {p: locate[p] for p in J1_PORTS}


RF_OUTPUTS = {"spi_cs_n", "spi_sclk", "spi_sdata"}          # FPGA -> MAX2769B: bank 7, +2V5_IO7


def test_carrier_rf_rails_split_by_direction(carrier):
    """A 2.5 V LEFT bank clamps the MAX2769B's 3.0 V outputs (FPGA-TN-02032 4.8 / Table 4.2), so only the three
    FPGA-driven outputs are on bank 7, as LVCMOS25; the seven module-driven inputs are on bank 0 (+3V3_DIG) as
    LVCMOS33."""
    locate, iobuf, _ = carrier
    for port in RF_OUTPUTS:
        assert iobuf[port]["IO_TYPE"] == "LVCMOS25", port
        assert locate[port] in {"F1", "G2", "H3"}, port
    for port in J1_PORTS - RF_OUTPUTS:
        assert iobuf[port]["IO_TYPE"] == "LVCMOS33", port
        assert locate[port] in {"A5", "A6", "A7", "B6", "C6", "D6", "E6"}, port


def test_carrier_rf_pullmodes(carrier):
    """The seven J3 inputs from the RF module carry the weak pull-down, so they do not float when no module is
    fitted; spi_cs_n has a pull-up (HW-8); the two other FPGA -> module outputs have none."""
    _, iobuf, _ = carrier
    assert iobuf["spi_cs_n"]["PULLMODE"] == "UP"
    for port in J1_PORTS - RF_OUTPUTS:
        assert iobuf[port]["PULLMODE"] == "DOWN", port
    for port in RF_OUTPUTS - {"spi_cs_n"}:
        assert iobuf[port]["PULLMODE"] == "NONE", port


def test_carrier_no_other_port_has_a_pull(carrier):
    """The set of carrier ports with a pull is exactly those eight; every other port is NONE."""
    _, iobuf, _ = carrier
    assert {p for p, a in iobuf.items() if a["PULLMODE"] != "NONE"} == (J1_PORTS - RF_OUTPUTS) | {"spi_cs_n"}


def test_carrier_non_rf_ports_are_lvcmos33(carrier):
    _, iobuf, _ = carrier
    for port, attrs in iobuf.items():
        if port not in RF_OUTPUTS:
            assert attrs["IO_TYPE"] == "LVCMOS33", port


def test_carrier_frequency_constraints(carrier):
    _, _, freq = carrier
    assert freq["clkout_19m2"] == pytest.approx(19.2)
    assert freq["ft_clk60"] == pytest.approx(60.0)


def test_carrier_mcu_clock_is_weak_and_slow(carrier):
    """The 19.2 MHz HSE pass-through leaves the FPGA under the RF module (83rd harmonic
    = 1593.6 MHz, in band), so it gets the weakest LVCMOS33 driver and the slow edge; no other
    port carries a drive override."""
    _, iobuf, _ = carrier
    assert iobuf["mcu_clk_19m2"]["DRIVE"] == "4"
    assert iobuf["mcu_clk_19m2"]["SLEWRATE"] == "SLOW"
    assert [p for p, attrs in iobuf.items() if "DRIVE" in attrs] == ["mcu_clk_19m2"]


def test_carrier_bus_ports_and_names(carrier):
    locate, _, _ = carrier
    for i in range(8):
        assert f"ft_d[{i}]" in locate
    for i in range(16):
        assert f"sdram_dq[{i}]" in locate
    for i in range(13):
        assert f"sdram_a[{i}]" in locate
    for name in ("ft_clk60", "ft_rxf_n", "ft_txe_n", "ft_rd_n", "ft_wr_n", "ft_oe_n",
                 "sdram_clk", "sdram_cke", "sdram_cs_n", "sdram_ras_n", "sdram_cas_n", "sdram_we_n",
                 "sdram_ba[0]", "sdram_ba[1]", "sdram_dqml", "sdram_dqmh",
                 "led", "btn_n", "fpga_tp1", "fpga_tp2",  # as the schematic: FPGA_TP1 / FPGA_TP2
                 "mcu_spi_nss", "mcu_spi_sck", "mcu_spi_miso", "mcu_spi_mosi", "mcu_clk_19m2"):
        assert name in locate, name


def test_carrier_g14_is_not_constrained(carrier):
    """Ball G14 (PR14C / VREF1_2, bank 2) is a spare, not FT_RESET_N: the always-on FT2232H must not drive a ball
    of the unpowered bank 2.  No port ft_reset_n."""
    locate, iobuf, _ = carrier
    assert "ft_reset_n" not in locate and "ft_reset_n" not in iobuf
    assert "G14" not in locate.values()
    assert "# spares: J16 (PR23A, bank 2); G14 (PR14C, bank 2)" in _read(CARRIER_LPF)


def test_generator_rejects_bank_mismatch(gen, tmp_path):
    """A ball whose Lattice bank disagrees with the block's declared bank is a rail error."""
    alloc = json.loads(gen.DEFAULT_JSON.read_text(encoding="utf-8"))
    alloc["blocks"]["unitB_rf"]["assignments"]["ANTFLAG"] = "K15"  # bank 2 ball in a block that declares banks 0,7
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps(alloc), encoding="utf-8")
    with pytest.raises(ValueError, match="bank"):
        gen.generate(bad, gen.DEFAULT_CSV)


def test_generator_rejects_duplicate_ball(gen, tmp_path):
    alloc = json.loads(gen.DEFAULT_JSON.read_text(encoding="utf-8"))
    alloc["blocks"]["unitB_rf"]["assignments"]["ANTFLAG"] = alloc["blocks"]["unitB_rf"]["assignments"]["PLL_LD"]
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps(alloc), encoding="utf-8")
    with pytest.raises(ValueError, match="used by both"):
        gen.generate(bad, gen.DEFAULT_CSV)


def test_no_duplicate_sites_or_orphan_iobufs(carrier):
    locate, iobuf, freq = carrier
    sites = list(locate.values())
    assert len(sites) == len(set(sites)), "a ball is LOCATEd twice"
    assert set(iobuf) == set(locate), "every LOCATE needs exactly one IOBUF and vice versa"
    assert set(freq) <= set(locate)
