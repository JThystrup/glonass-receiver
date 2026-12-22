"""Tests for glonass.capture_format: the 2-bit sign/magnitude I/Q container.

Bit-level expectations are written out by hand from the MAX2769B datasheet (19-5875
Rev 2: p.15 "ADC", p.14 Table 2, p.13 AGC) and the INTERFACE/FW-7 contract, not
derived from the module under test.
"""

from __future__ import annotations

import json

import numpy as np
import pytest

from glonass import capture_format as cf
from glonass.acquire import acquire
from glonass.constants import CODE_CHIPS
from glonass.simulate import Satellite, simulate

# Nibble -> (I, Q). bit3 = I1 (I sign, 1 = negative), bit2 = I0 (I magnitude, 1 -> |I| = 3),
# bit1 = Q1, bit0 = Q0. Written out in full so the layout is pinned independently.
NIBBLE_TABLE = {
    0b0000: (+1, +1), 0b0001: (+1, +3), 0b0010: (+1, -1), 0b0011: (+1, -3),
    0b0100: (+3, +1), 0b0101: (+3, +3), 0b0110: (+3, -1), 0b0111: (+3, -3),
    0b1000: (-1, +1), 0b1001: (-1, +3), 0b1010: (-1, -1), 0b1011: (-1, -3),
    0b1100: (-3, +1), 0b1101: (-3, +3), 0b1110: (-3, -1), 0b1111: (-3, -3),
}  # fmt: skip

# Datasheet Table 2 (p.14), "SIGN/MAGNITUDE 2b" column: integer value -> 2-bit code
# written MSB (sign) first, LSB (magnitude) second. The +/-7,+/-5 rows are the outer
# 2-bit level (+/-3 in Figure 2's units); +/-3,+/-1 the inner level (+/-1).
TABLE2_SIGN_MAG_2B = {7: "01", 5: "01", 3: "00", 1: "00", -1: "10", -3: "10", -5: "11", -7: "11"}


def chip_error(a: float, b: float) -> float:
    d = (a - b) % CODE_CHIPS
    return min(d, CODE_CHIPS - d)


# --------------------------------------------------------------------------
# Nibble layout and byte packing
# --------------------------------------------------------------------------
class TestNibbleLayout:
    def test_bit_positions(self):
        assert (cf.BIT_I1, cf.BIT_I0, cf.BIT_Q1, cf.BIT_Q0) == (3, 2, 1, 0)

    @pytest.mark.parametrize("nibble,expected", sorted(NIBBLE_TABLE.items()))
    def test_decode_every_nibble(self, nibble, expected):
        x = cf.decode_levels(np.array([nibble], dtype=np.uint8))
        assert x.dtype == np.complex64
        assert (x[0].real, x[0].imag) == expected

    @pytest.mark.parametrize("nibble,expected", sorted(NIBBLE_TABLE.items()))
    def test_encode_every_nibble(self, nibble, expected):
        i, q = expected
        got = cf.encode_levels(np.array([complex(i, q)], dtype=np.complex64))
        assert got.dtype == np.uint8
        assert int(got[0]) == nibble

    @pytest.mark.parametrize("value,code", sorted(TABLE2_SIGN_MAG_2B.items()))
    def test_matches_datasheet_table2(self, value, code):
        """Sign bit on the MSB pin (I1/Q1) with 1 = negative, magnitude on I0/Q0."""
        sign, mag = int(code[0]), int(code[1])
        expected_level = (-1 if sign else 1) * (3 if mag else 1)
        assert np.sign(expected_level) == np.sign(value)
        # Same code in the I slot and in the Q slot.
        nib_i = (sign << cf.BIT_I1) | (mag << cf.BIT_I0)
        nib_q = (sign << cf.BIT_Q1) | (mag << cf.BIT_Q0)
        assert cf.decode_levels([nib_i])[0].real == expected_level
        assert cf.decode_levels([nib_q])[0].imag == expected_level

    def test_pack_two_samples_per_byte_low_nibble_first(self):
        assert cf.pack_nibbles([0x1, 0x2]) == b"\x21"
        assert cf.pack_nibbles([0xA, 0xB, 0xC, 0xD]) == b"\xba\xdc"

    def test_pack_odd_count_pads_high_nibble_with_zero(self):
        assert cf.pack_nibbles([0xF]) == b"\x0f"
        assert cf.pack_nibbles([0x1, 0x2, 0x3]) == b"\x21\x03"

    def test_unpack_nibbles_order_and_trim(self):
        np.testing.assert_array_equal(cf.unpack_nibbles(b"\x21\x03"), [1, 2, 3, 0])
        np.testing.assert_array_equal(cf.unpack_nibbles(b"\x21\x03", n_samples=3), [1, 2, 3])
        with pytest.raises(ValueError, match="inconsistent"):
            cf.unpack_nibbles(b"\x21\x03", n_samples=2)

    def test_pack_rejects_out_of_range(self):
        with pytest.raises(ValueError):
            cf.pack_nibbles([16])
        with pytest.raises(ValueError):
            cf.pack_nibbles([-1])

    def test_encode_rejects_off_grid(self):
        with pytest.raises(ValueError, match="off the"):
            cf.encode_levels(np.array([0.5 + 1j]))
        with pytest.raises(ValueError, match="off the"):
            cf.encode_levels(np.array([1 + 2j]))


class TestRoundTrip:
    @pytest.mark.parametrize("n", [0, 1, 2, 3, 1000, 19_201])
    def test_unpack_pack_exact(self, n):
        rng = np.random.default_rng(n)
        levels = rng.choice([-3.0, -1.0, 1.0, 3.0], size=(2, n))
        x = (levels[0] + 1j * levels[1]).astype(np.complex64)
        data = cf.pack(x)
        assert len(data) == (n + 1) // 2
        y = cf.unpack(data, n_samples=n)
        assert y.dtype == np.complex64
        np.testing.assert_array_equal(y, x)

    def test_unpack_without_n_samples_returns_padding_nibble(self):
        x = np.array([3 - 1j], dtype=np.complex64)
        y = cf.unpack(cf.pack(x))
        assert y.size == 2
        assert y[0] == x[0]
        assert y[1] == 1 + 1j  # nibble 0 decodes to +1+1j

    def test_bytes_are_the_wire_bytes(self):
        """A dump of N bytes is exactly what unpack consumes -- no header, no endian swap."""
        nib = np.array([0b1000, 0b0001, 0b0110], dtype=np.uint8)
        data = cf.pack_nibbles(nib)
        np.testing.assert_array_equal(cf.unpack_nibbles(data, 3), nib)
        x = cf.unpack(data, 3)
        assert list(x) == [-1 + 1j, 1 + 3j, 3 - 1j]


# --------------------------------------------------------------------------
# ADC model
# --------------------------------------------------------------------------
class TestQuantise:
    def test_agc_density_matches_gainref_170_over_512(self):
        rng = np.random.default_rng(1)
        n = 200_000
        iq = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) / np.sqrt(2)
        data = cf.quantise(iq)
        assert len(data) == n // 2
        di, dq = cf.magnitude_bit_density(cf.unpack_nibbles(data))
        assert di == pytest.approx(170 / 512, abs=1e-3)
        assert dq == pytest.approx(170 / 512, abs=1e-3)
        # Same answer from the decoded levels.
        di2, dq2 = cf.magnitude_bit_density(cf.unpack(data))
        assert (di2, dq2) == (di, dq)

    def test_agc_thresholds_are_independent_per_channel(self):
        """Table 8 AGCMODE 00: independent I and Q. An unbalanced input must still
        land both channels on the 33 % target."""
        rng = np.random.default_rng(2)
        n = 100_000
        iq = 4.0 * rng.standard_normal(n) + 1j * 0.25 * rng.standard_normal(n)
        levels, (t_i, t_q) = cf.quantise_levels(iq)
        assert t_i > 8 * t_q
        di, dq = cf.magnitude_bit_density(levels)
        assert di == pytest.approx(170 / 512, abs=2e-3)
        assert dq == pytest.approx(170 / 512, abs=2e-3)

    def test_fixed_gain_threshold_at_one(self):
        """With an explicit gain the converter sees gain*x and decides at T = 1
        (Figure 2, p.15); exact zero is positive."""
        iq = np.array([0.5 + 0.5j, 1.5 - 1.5j, -0.5 + 2j, -3 + 0j])
        levels, (t_i, t_q) = cf.quantise_levels(iq, gain=1.0)
        assert (t_i, t_q) == (1.0, 1.0)
        assert list(levels) == [1 + 1j, 3 - 3j, -1 + 3j, -3 + 1j]

        levels4, (t_i4, _) = cf.quantise_levels(iq, gain=4.0)
        assert t_i4 == pytest.approx(0.25)
        assert list(levels4) == [3 + 3j, 3 - 3j, -3 + 3j, -3 + 1j]

    def test_sign_is_preserved(self):
        rng = np.random.default_rng(3)
        iq = rng.standard_normal(5000) + 1j * rng.standard_normal(5000)
        x = cf.unpack(cf.quantise(iq), n_samples=iq.size)
        assert np.all(np.sign(x.real) == np.where(iq.real < 0, -1, 1))
        assert np.all(np.sign(x.imag) == np.where(iq.imag < 0, -1, 1))

    def test_quantise_is_deterministic(self):
        rng = np.random.default_rng(4)
        iq = rng.standard_normal(1001) + 1j * rng.standard_normal(1001)
        assert cf.quantise(iq) == cf.quantise(iq.copy())

    def test_rejects_bad_arguments(self):
        with pytest.raises(ValueError):
            cf.quantise(np.zeros((2, 2), dtype=complex))
        with pytest.raises(ValueError):
            cf.quantise(np.ones(4, dtype=complex), gain=0.0)
        with pytest.raises(ValueError):
            cf.agc_threshold(np.zeros(0))


# --------------------------------------------------------------------------
# Test pattern
# --------------------------------------------------------------------------
class TestPattern:
    def test_clean_counter_has_no_discontinuities(self):
        nib = cf.make_pattern(1000, start=5)
        assert nib[0] == 5 and nib[11] == 0  # wraps 15 -> 0 without complaint
        assert cf.pattern_discontinuities(nib).size == 0
        # Survives packing.
        assert cf.pattern_discontinuities(cf.unpack_nibbles(cf.pack_nibbles(nib), 1000)).size == 0

    def test_one_dropped_sample_is_one_discontinuity_at_the_right_place(self):
        nib = np.delete(cf.make_pattern(1000), 400)
        disc = cf.pattern_discontinuities(nib)
        assert disc.tolist() == [399]

    def test_repeated_sample_and_garbage_are_caught(self):
        nib = cf.make_pattern(64)
        nib[10] = nib[9]  # duplicate
        assert cf.pattern_discontinuities(nib).size == 2  # 9->10 and 10->11 both wrong
        assert cf.pattern_discontinuities(np.zeros(100, dtype=np.uint8)).size == 99

    def test_short_inputs(self):
        assert cf.pattern_discontinuities([]).size == 0
        assert cf.pattern_discontinuities([7]).size == 0


# --------------------------------------------------------------------------
# Sidecar
# --------------------------------------------------------------------------
def _meta(**kw) -> cf.CaptureMeta:
    base = dict(n_samples=19_200, capture_len=19_200, board="carrier-rev-d", timestamp="2026-01-01T12:00:00+00:00")
    base.update(kw)
    return cf.CaptureMeta(**base)


class TestSidecar:
    def test_defaults_and_required_fields(self):
        m = _meta()
        assert m.fs == 19.2e6
        assert m.f_center == 1602e6
        assert m.format == "glonass-2bit-sm-v1"
        assert m.n_bytes == 9600
        assert m.duration_s == pytest.approx(1e-3)

    def test_json_is_flat_sorted_and_deterministic(self):
        m = _meta(source="pattern", extra={"drop_count": 0, "port": "COM7"})
        text = cf.dumps_sidecar(m)
        assert text == cf.dumps_sidecar(m)
        d = json.loads(text)
        assert list(d) == sorted(d)
        assert d == {
            "board": "carrier-rev-d",
            "capture_len": 19200,
            "drop_count": 0,
            "f_center": 1602e6,
            "format": "glonass-2bit-sm-v1",
            "fs": 19.2e6,
            "n_samples": 19200,
            "port": "COM7",
            "source": "pattern",
            "timestamp": "2026-01-01T12:00:00+00:00",
        }

    def test_roundtrip_keeps_unknown_keys_in_extra(self):
        m = _meta(extra={"clkout_freq_hz": 19_200_003})
        back = cf.loads_sidecar(cf.dumps_sidecar(m))
        assert back == m
        assert back.extra["clkout_freq_hz"] == 19_200_003

    def test_rejects_wrong_format_and_missing_keys(self):
        with pytest.raises(ValueError, match="unsupported capture format"):
            cf.loads_sidecar(json.dumps({**_meta().to_dict(), "format": "sigmf"}))
        with pytest.raises(ValueError, match="missing required keys"):
            cf.loads_sidecar(json.dumps({"fs": 1.0}))

    def test_write_and_read_capture(self, tmp_path):
        n = 12_345  # odd: exercises the padding nibble
        rng = np.random.default_rng(5)
        x = (rng.choice([-3.0, -1.0, 1.0, 3.0], n) + 1j * rng.choice([-3.0, -1.0, 1.0, 3.0], n)).astype(np.complex64)
        data = cf.pack(x)
        p = tmp_path / "cap.iq"
        iq_path, side = cf.write_capture(p, data, _meta(n_samples=n, capture_len=n))
        assert iq_path == p
        assert side == tmp_path / "cap.iq.json"
        assert side.read_bytes().endswith(b"\n")
        y, meta = cf.read_capture(p)
        np.testing.assert_array_equal(y, x)
        assert meta.n_samples == n
        nib, meta2 = cf.read_capture_nibbles(p)
        assert nib.size == n and meta2 == meta

    def test_write_capture_checks_length(self, tmp_path):
        with pytest.raises(ValueError, match="bytes"):
            cf.write_capture(tmp_path / "x.iq", b"\x00" * 10, _meta(n_samples=100, capture_len=100))

    def test_read_capture_without_sidecar(self, tmp_path):
        p = tmp_path / "raw.iq"
        p.write_bytes(cf.pack_nibbles(cf.make_pattern(10)))
        with pytest.raises(FileNotFoundError):
            cf.read_capture(p)
        nib, meta = cf.read_capture_nibbles(p)
        assert meta is None and nib.size == 10


# --------------------------------------------------------------------------
# Acquisition still works after the 2-bit quantiser
# --------------------------------------------------------------------------
FS = 19.2e6
# k -> (Doppler Hz, code phase chips, C/N0 dB-Hz): a rooftop-like spread, no LO error.
TRUTH = {
    -7: (2450.0, 12.3, 46.0),
    -5: (-3800.0, 301.7, 41.0),
    -1: (900.0, 455.0, 47.5),
    0: (-1500.0, 88.2, 43.0),
    2: (3950.0, 210.9, 39.5),
    4: (-250.0, 377.4, 44.5),
    6: (-4400.0, 133.1, 38.0),
}


@pytest.fixture(scope="module")
def simulated_capture():
    sats = [Satellite(k=k, cn0_dbhz=cn0, doppler_hz=fd, code_phase_chips=ph) for k, (fd, ph, cn0) in TRUTH.items()]
    return simulate(sats, 0.010, FS, seed=2024)


class TestAcquireQuantised:
    def test_seven_satellites_survive_2bit_quantisation(self, simulated_capture):
        data = cf.quantise(simulated_capture)
        assert len(data) == 96_000  # 10 ms x 19200 samples / 2 per byte
        x = cf.unpack(data)
        assert x.dtype == np.complex64 and x.size == 192_000

        results = acquire(x, FS, doppler_range=(-5000.0, 5000.0))
        detected = {r.k: r for r in results if r.detected}

        false_alarms = set(detected) - set(TRUTH)
        assert not false_alarms, f"false alarms on k={sorted(false_alarms)}"
        assert len(detected) >= 5, f"only {sorted(detected)} detected: " + "\n".join(str(r) for r in results)
        for k, r in detected.items():
            fd, ph, _ = TRUTH[k]
            assert r.doppler_hz == pytest.approx(fd, abs=300.0), str(r)
            assert chip_error(r.code_phase_chips, ph) < 0.6, str(r)

    def test_quantisation_loss_is_small_on_the_strongest_satellite(self, simulated_capture):
        """2-bit sign/magnitude at the 33 % point costs well under 1 dB; anything
        approaching 3 dB means the threshold or the bit mapping is wrong."""
        from glonass.acquire import acquire_channel

        k = -1  # 47.5 dB-Hz
        ref = acquire_channel(simulated_capture, FS, k=k)
        quant = acquire_channel(cf.unpack(cf.quantise(simulated_capture)), FS, k=k)
        assert ref.detected and quant.detected
        assert ref.cn0_dbhz - quant.cn0_dbhz < 2.0
        assert quant.doppler_hz == pytest.approx(ref.doppler_hz, abs=1.0)
        assert chip_error(quant.code_phase_chips, ref.code_phase_chips) < 0.3
