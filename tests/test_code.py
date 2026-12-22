"""Tests for the L1OF ranging code generator.

The m-sequence properties below are mathematically definitive: a length-511
sequence with perfect two-valued periodic autocorrelation and 256/255 balance
*is* an m-sequence from a primitive degree-9 polynomial. No external reference
vector is needed to be confident the generator is right.
"""

import numpy as np
import pytest

from glonass.code import (
    CODE_BIPOLAR,
    CODE_BITS,
    generate_code,
    lfsr_states,
    periodic_autocorrelation,
    sample_code,
)
from glonass.constants import CODE_CHIPS, CODE_RATE_HZ


def test_length():
    assert len(CODE_BITS) == CODE_CHIPS == 511


def test_balance():
    """An m-sequence of degree n has 2^(n-1) ones and 2^(n-1) - 1 zeros."""
    assert int(CODE_BITS.sum()) == 256
    assert int((1 - CODE_BITS).sum()) == 255


def test_periodic_autocorrelation_is_two_valued():
    """Exactly 511 at zero lag and exactly -1 everywhere else."""
    ac = periodic_autocorrelation()
    assert ac[0] == pytest.approx(511.0)
    np.testing.assert_allclose(ac[1:], -1.0, atol=1e-9)


def test_lfsr_reaches_all_nonzero_states():
    """Maximal period: 511 distinct states, never the forbidden all-zero state."""
    states = lfsr_states()
    assert len(np.unique(states)) == CODE_CHIPS
    assert 0 not in states


def test_shift_and_add_property():
    """m-sequence XOR any cyclic shift of itself is another cyclic shift."""
    rows = np.array([np.roll(CODE_BITS, s) for s in range(CODE_CHIPS)])
    for shift in (1, 7, 100, 510):
        combined = CODE_BITS ^ np.roll(CODE_BITS, shift)
        assert np.any(np.all(rows == combined, axis=1)), f"shift {shift}"


def test_icd_initial_condition():
    """All-ones init with the stage-7 output tap must emit seven 1s first.

    The feedback bit computed from the all-ones state is 1 XOR 1 = 0, and it
    needs seven shifts to reach the output tap, so the code opens with exactly
    seven ones and then a zero. This is what pins down the tap/init convention.
    """
    assert "".join(map(str, CODE_BITS[:8])) == "11111110"


def test_first_chips_regression():
    """Pin the sequence so a refactor that changes it fails loudly."""
    assert "".join(map(str, CODE_BITS[:30])) == "111111100000111101111100010111"


def test_bipolar_mapping():
    assert set(np.unique(CODE_BIPOLAR)) == {-1.0, 1.0}
    assert CODE_BIPOLAR[0] == -1.0  # bit 1 -> -1
    np.testing.assert_array_equal(generate_code(bipolar=False), CODE_BITS)


def test_code_constants_are_immutable():
    """These are constants of the system; guard against accidental in-place edits."""
    with pytest.raises(ValueError):
        CODE_BIPOLAR[0] = 0.0


class TestSampleCode:
    def test_one_period_at_integer_oversampling(self):
        """4 samples/chip over one code period reproduces each chip 4 times."""
        fs = 4 * CODE_RATE_HZ
        s = sample_code(4 * CODE_CHIPS, fs)
        np.testing.assert_array_equal(s, np.repeat(CODE_BIPOLAR, 4))

    def test_wraps_after_one_period(self):
        fs = 2 * CODE_RATE_HZ
        s = sample_code(4 * CODE_CHIPS, fs)
        half = 2 * CODE_CHIPS
        np.testing.assert_array_equal(s[:half], s[half:])

    def test_integer_phase_is_a_cyclic_shift(self):
        fs = 2 * CODE_RATE_HZ
        n = 2 * CODE_CHIPS
        base = sample_code(n, fs)
        shifted = sample_code(n, fs, phase_chips=37)
        np.testing.assert_array_equal(shifted, np.roll(base, -2 * 37))

    def test_negative_phase_floors_correctly(self):
        """Truncation instead of floor silently breaks negative code phase."""
        fs = 2 * CODE_RATE_HZ
        n = 2 * CODE_CHIPS
        np.testing.assert_array_equal(
            sample_code(n, fs, phase_chips=-1.0),
            sample_code(n, fs, phase_chips=CODE_CHIPS - 1.0),
        )

    def test_start_sample_matches_contiguous_generation(self):
        """Block-wise generation must equal one long run."""
        fs = 5e6
        whole = sample_code(3000, fs, phase_chips=12.5)
        a = sample_code(1000, fs, phase_chips=12.5, start_sample=0)
        b = sample_code(2000, fs, phase_chips=12.5, start_sample=1000)
        np.testing.assert_array_equal(whole, np.concatenate([a, b]))
