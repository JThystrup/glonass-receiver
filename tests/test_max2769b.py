"""Tests for the MAX2769B register construction.

These exist because three of the project's dead-board failures are register defaults rather
than wiring errors. A schematic review cannot catch them and ERC cannot catch them, so they
are pinned here instead.

Every expected value is traceable to the MAX2769B datasheet, document 19-5875 Rev 2; the
page/table is named in each test. The field-packing tests reproduce the datasheet's own
Table 6 power-on words from the Table 7/8/10 field positions and defaults. That is the check
that the bit layout is right: if a position were wrong, the reconstructed default would not
match the published word.
"""

import pytest

from glonass import max2769b as m


class TestFieldPacking:
    """Reproduce the Table 6 (p.19) POR words from our field positions and the field-row
    defaults in Tables 7, 8, 10, 11 and 12."""

    def test_conf1_default_reconstructs(self):
        """Table 7 (p.19) rows, packed, must give the Table 6 word A2919A3."""
        word = (
            (1 << m.CONF1_CHIPEN)
            | (0 << m.CONF1_IDLE)
            | (m.CONF1_RESERVED_25_22_POR << m.CONF1_RESERVED_25_22)
            | (m.CONF1_RESERVED_21_20_POR << m.CONF1_RESERVED_21_20)
            | (m.CONF1_RESERVED_19_18_POR << m.CONF1_RESERVED_19_18)
            | (m.CONF1_RESERVED_17_16_POR << m.CONF1_RESERVED_17_16)
            | (m.MIXPOLE_13MHZ << m.CONF1_MIXPOLE)
            | (m.LNAMODE_GATED_BY_ANTFLAG << m.CONF1_LNAMODE)
            | (1 << m.CONF1_MIXEN)
            | (1 << m.CONF1_ANTEN)
            | (m.FCEN_POR << m.CONF1_FCEN)
            | (m.FBW_2M5 << m.CONF1_FBW)
            | (m.F3OR5_5TH_ORDER << m.CONF1_F3OR5)
            | (m.FCENX_COMPLEX_BANDPASS << m.CONF1_FCENX)
            | (1 << m.CONF1_FGAIN)
        )
        assert word == m.DEFAULT_CONF1 == 0xA2919A3

    def test_conf2_default_reconstructs_except_reserved_d2(self):
        """Table 8 (p.20) rows, packed, give 0x0550288; Table 6 says 0x055028C.

        The single differing bit is D2, whose Table 8 row reads "RESERVED 2 0" while the
        Table 6 word has it set (as do all eight preconfigured-state CONF2 words). This test
        pins that discrepancy so it is visible rather than silently absorbed: every documented
        field reconstructs, and the module carries the Table 6 word.
        """
        from_rows = (
            (0 << m.CONF2_IQEN)
            | (170 << m.CONF2_GAINREF)
            | (0b00 << m.CONF2_RESERVED_14_13)
            | (m.AGCMODE_INDEPENDENT_IQ << m.CONF2_AGCMODE)
            | (m.FORMAT_SIGN_MAGNITUDE << m.CONF2_FORMAT)
            | (m.BITS_2 << m.CONF2_BITS)
            | (m.DRVCFG_CMOS << m.CONF2_DRVCFG)
            | (1 << m.CONF2_RESERVED_3)
            | (0 << m.CONF2_RESERVED_2)
            | (0b00 << m.CONF2_DIEID)
        )
        assert from_rows == 0x0550288
        assert m.DEFAULT_CONF2 == 0x055028C
        assert from_rows ^ m.DEFAULT_CONF2 == 1 << m.CONF2_RESERVED_2

    def test_pllconf_default_reconstructs(self):
        """Table 10 (pp.21-22) rows, packed, must give the Table 6 word 9EC0008."""
        word = (
            (1 << m.PLLCONF_RESERVED_27)
            | (0b00 << m.PLLCONF_RESERVED_26_25)
            | (1 << m.PLLCONF_REFOUTEN)
            | (1 << m.PLLCONF_RESERVED_23)
            | (m.REFDIV_XTAL << m.PLLCONF_REFDIV)
            | (m.IXTAL_BUFFER_NORMAL << m.PLLCONF_IXTAL)
            | (m.PLLCONF_RESERVED_18_14_POR << m.PLLCONF_RESERVED_18_14)
            | (0b0000 << m.PLLCONF_LDMUX)
            | (0 << m.PLLCONF_ICP)
            | (0 << m.PLLCONF_PFDEN)
            | (0 << m.PLLCONF_RESERVED_7)
            | (0b000 << m.PLLCONF_RESERVED_6_4)
            | (1 << m.PLLCONF_INT_PLL)
            | (0 << m.PLLCONF_PWRSAV)
            | (0b00 << m.PLLCONF_RESERVED_1_0)
        )
        assert word == m.DEFAULT_PLLCONF == 0x9EC0008

    def test_div_default_reconstructs(self):
        """Table 11 (p.22): NDIV=1536, RDIV=16 must give the published 0x0C00080."""
        word = (1536 << m.DIV_NDIV) | (16 << m.DIV_RDIV)
        assert word == m.DEFAULT_DIV == 0x0C00080

    def test_fdiv_default_reconstructs(self):
        """Table 12 (p.22): FDIV=0x80000 with reserved 01110000 must give 0x8000070."""
        word = (0x80000 << m.FDIV_FDIV) | m.FDIV_RESERVED
        assert word == m.DEFAULT_FDIV == 0x8000070

    def test_register_addresses_match_table5(self):
        """Table 5 (p.18), column ADDRESS (A3:A0)."""
        assert (m.ADDR_CONF1, m.ADDR_CONF2, m.ADDR_CONF3) == (0b0000, 0b0001, 0b0010)
        assert (m.ADDR_PLLCONF, m.ADDR_DIV, m.ADDR_FDIV) == (0b0011, 0b0100, 0b0101)
        assert (m.ADDR_STRM, m.ADDR_CLK) == (0b0110, 0b0111)
        assert (m.ADDR_TEST1, m.ADDR_TEST2) == (0b1000, 0b1001)


class TestDividerWords:
    def test_design_operating_point(self):
        """1602 MHz from 19.2 MHz: N = 83 + 7/16."""
        div, fdiv = m.divider_words()
        assert div == 0x0A6008
        assert fdiv == 0x7000070

    def test_ratio_is_an_exact_binary_fraction(self):
        """1602/19.2 = 83.4375, and 0.4375 = 7/16 exactly -- no rounding error."""
        ratio = m.F_LO_HZ / m.F_REF_HZ
        assert ratio == pytest.approx(83.4375, abs=1e-12)
        frac_word = (0x7000070 >> m.FDIV_FDIV) & 0xFFFFF
        assert frac_word == 7 * (1 << m.FRAC_BITS) // 16 == 458752

    def test_integer_divider_within_fractional_mode_ceiling(self):
        div, _ = m.divider_words()
        n_int = (div >> m.DIV_NDIV) & 0x7FFF
        assert 36 <= n_int <= 251

    def test_rejects_comparison_frequency_out_of_range(self):
        with pytest.raises(ValueError, match="comparison frequency"):
            m.divider_words(f_ref_hz=40e6, rdiv=1000)

    def test_rejects_integer_divider_above_fractional_ceiling(self):
        """A 6 MHz reference would need N = 267, past the 251 fractional-mode limit."""
        with pytest.raises(ValueError, match="outside 36..251"):
            m.divider_words(f_ref_hz=6e6)


class TestIntPllTrap:
    """FW-1. The chip powers up in integer-N mode and ignores FDIV.

    Table 10, p.22: "INT_PLL 3 1 PLL mode control. Set 1 to enable the integer-N PLL or 0 to
    enable the fractional-N PLL."
    """

    def test_datasheet_default_has_int_pll_set(self):
        assert m.DEFAULT_PLLCONF & (1 << m.PLLCONF_INT_PLL)

    def test_our_configuration_clears_it(self):
        assert not m.pllconf() & (1 << m.PLLCONF_INT_PLL)

    def test_leaving_it_set_puts_the_lo_8_4_mhz_low(self):
        """The actual consequence, as a number rather than a warning."""
        wrong = m.lo_frequency_if_int_pll_left_set()
        assert wrong == pytest.approx(1593.6e6)
        assert m.F_LO_HZ - wrong == pytest.approx(8.4e6)

    def test_the_failure_is_partial_and_therefore_worse_than_dead(self):
        """The band shifts entirely off DC; one channel survives, four alias.

        With the B-variant filter -- FBW = 01, 9.66 MHz two-sided, so a +/-4.83 MHz corner
        (Table 7, p.19) -- the wrong LO puts every channel at +4.46 ... +11.78 MHz. Only
        k = -7 (+4.4625 MHz) still lands inside the passband. The other 13 fall past the
        corner, and the top four (k = +3 ... +6, above the 9.6 MHz Nyquist frequency) fold
        back into the sampled band. So the receiver is not dead: it acquires one real channel
        and, through the skirt of a 3rd-order filter, manufactures phantom channels at the
        wrong k -- which presents as a software bug rather than a configuration error.

        (The earlier 9-inside / 5-beyond / 4-aliasing figures were computed against the non-B
        part's 18 MHz filter, FBW = 11 -- Reserved in the B's Table 7, characterised only in
        its AC table as a 9 MHz lowpass corner, and never the default here.)
        """
        from glonass.constants import CHANNELS, channel_frequency

        lo_wrong = m.lo_frequency_if_int_pll_left_set()
        filter_corner = 9.66e6 / 2  # FBW_9M66 is two-sided
        nyquist = 19.2e6 / 2  # complex sampling at the reference rate

        offsets = [channel_frequency(k) - lo_wrong for k in CHANNELS]

        # Nothing straddles DC any more; the whole band is on one side.
        assert min(offsets) > 0
        assert min(offsets) == pytest.approx(4.4625e6)
        assert max(offsets) == pytest.approx(11.775e6)

        beyond_filter = sum(abs(o) > filter_corner for o in offsets)
        aliasing = sum(abs(o) > nyquist for o in offsets)
        assert beyond_filter == 13
        assert aliasing == 4

        survivors = [k for k, o in zip(CHANNELS, offsets) if abs(o) <= filter_corner]
        assert survivors == [-7]
        aliased = [k for k, o in zip(CHANNELS, offsets) if abs(o) > nyquist]
        assert aliased == [3, 4, 5, 6]

        # Correctly configured, every channel is inside both.
        good = [channel_frequency(k) - m.F_LO_HZ for k in CHANNELS]
        assert all(abs(o) < filter_corner for o in good)
        assert all(abs(o) < nyquist for o in good)


class TestLnaModeTrap:
    """FW-2. The default gates LNA selection on ANTFLAG, and our LNA1 is unconnected.

    Table 7, p.19: "LNAMODE 14:13 00 ... 00: LNA selection gated by the antenna bias circuit,
    01: LNA2 is active; 10: LNA1 is active; 11: both LNA1 and LNA2 are off."
    """

    def test_default_encoding_is_antflag_gated(self):
        assert m.LNAMODE_GATED_BY_ANTFLAG == 0b00

    def test_chip_default_config1_would_select_gated_mode(self):
        """Bits 14:13 of the chip's own Configuration 1 default are 00."""
        assert (m.DEFAULT_CONF1 >> m.CONF1_LNAMODE) & 0b11 == m.LNAMODE_GATED_BY_ANTFLAG

    def test_our_configuration_forces_lna2(self):
        field = (m.config1() >> m.CONF1_LNAMODE) & 0b11
        assert field == m.LNAMODE_LNA2_ACTIVE == 0b01


class TestConfig1DesignChoices:
    """The three inter-frequency-bias levers, plus what zero-IF requires (FW-4)."""

    def test_fbw_encoding_matches_table7(self):
        """Table 7, p.19: "D4:D3 = 00: 2.5MHz; 10: 4.2MHz; 01: 9.66MHz; 11: Reserved."

        Note the non-monotonic order: 01 is the widest usable setting.
        """
        assert m.FBW_2M5 == 0b00
        assert m.FBW_4M2 == 0b10
        assert m.FBW_9M66 == 0b01
        assert m.FBW_RESERVED_11 == 0b11

    def test_filter_bandwidth_is_9m66(self):
        """The widest filter the B offers, and it covers the 8.9 MHz two-sided band."""
        assert (m.config1() >> m.CONF1_FBW) & 0b11 == m.FBW_9M66 == 0b01

    def test_9m66_covers_the_whole_band_including_main_lobes(self):
        """Band edges (k = -7 ... +6 plus the +/-511 kHz main lobe) sit inside +/-4.83 MHz."""
        from glonass.constants import band_edges

        lo, hi = band_edges(include_main_lobe=True)
        corner = 9.66e6 / 2
        assert abs(lo - m.F_LO_HZ) < corner
        assert abs(hi - m.F_LO_HZ) < corner
        assert abs(lo - m.F_LO_HZ) == pytest.approx(4.4485e6)

    def test_reserved_fbw_code_is_never_emitted(self):
        """0b11 is Reserved on the B: config1() refuses it and the design never writes it."""
        with pytest.raises(ValueError, match="Reserved"):
            m.config1(fbw=m.FBW_RESERVED_11)
        for addr, word in m.design_configuration().as_writes():
            if addr == m.ADDR_CONF1:
                assert (word >> m.CONF1_FBW) & 0b11 != 0b11

    def test_the_18mhz_option_from_the_non_b_part_is_gone(self):
        """The old FBW_18M = 0b11 would have written the Reserved code."""
        with pytest.raises(AttributeError, match="Reserved"):
            m.FBW_18M  # noqa: B018
        with pytest.raises(AttributeError, match="9.66"):
            m.FBW_8M  # noqa: B018

    def test_reserved_fbw_is_reachable_only_by_explicit_opt_in(self):
        """AC table p.3: 'Lowpass 3dB Bandwidth FBW = 11 9 MHz'. Table 7: Reserved. The
        code is refused by default and emitted only with allow_reserved_fbw=True; the
        design configuration must never use it."""
        with pytest.raises(ValueError, match="allow_reserved_fbw"):
            m.config1(fbw=m.FBW_RESERVED_11)
        word = m.config1(fbw=m.FBW_RESERVED_11, allow_reserved_fbw=True)
        assert (word >> m.CONF1_FBW) & 0b11 == 0b11
        assert word ^ m.config1() == 0b10 << m.CONF1_FBW  # only the FBW field differs from the design word
        assert (m.design_configuration().conf1 >> m.CONF1_FBW) & 0b11 == m.FBW_9M66

    def test_lowpass_not_complex_bandpass(self):
        """Chip default is complex bandpass (Table 7: "FCENX 1 1"); zero-IF needs lowpass."""
        assert (m.DEFAULT_CONF1 >> m.CONF1_FCENX) & 1 == m.FCENX_COMPLEX_BANDPASS
        assert (m.config1() >> m.CONF1_FCENX) & 1 == m.FCENX_LOWPASS

    def test_third_order_filter_for_group_delay(self):
        assert (m.config1() >> m.CONF1_F3OR5) & 1 == m.F3OR5_3RD_ORDER == 1

    def test_mixer_pole_moved_to_36mhz(self):
        assert (m.config1() >> m.CONF1_MIXPOLE) & 1 == m.MIXPOLE_36MHZ == 1

    def test_antenna_bias_enabled(self):
        assert (m.config1() >> m.CONF1_ANTEN) & 1 == 1

    def test_chip_enabled_not_idle(self):
        assert (m.config1() >> m.CONF1_CHIPEN) & 1 == 1
        assert (m.config1() >> m.CONF1_IDLE) & 1 == 0
        assert (m.config1() >> m.CONF1_MIXEN) & 1 == 1

    def test_reserved_conf1_fields_left_at_por(self):
        """D25:D16 are four RESERVED fields on the B; we write them exactly as the POR word."""
        mask = 0x3FF << 16
        assert m.config1() & mask == m.DEFAULT_CONF1 & mask

    def test_all_words_fit_in_28_bits(self):
        for _addr, word in m.design_configuration().as_writes():
            assert 0 <= word < (1 << 28)


class TestIqenTrap:
    """FW-6. CONF2 D27 IQEN powers up 0 = I channel only; the Q outputs are dead.

    Table 8, p.20: "IQEN 27 0 I and Q channels enable. Set 1 to enable both I and Q channels
    and 0 to enable I channel only."
    """

    def test_datasheet_default_has_iqen_clear(self):
        assert m.CONF2_IQEN == 27
        assert not m.DEFAULT_CONF2 & (1 << m.CONF2_IQEN)

    def test_our_conf2_sets_it(self):
        assert m.conf2() & (1 << m.CONF2_IQEN)
        assert m.design_configuration().conf2 & (1 << m.CONF2_IQEN)

    def test_conf2_word_is_por_with_only_iqen_changed(self):
        assert m.DEFAULT_CONF2 == 0x055028C
        assert m.conf2() == 0x855028C
        assert m.conf2() ^ m.DEFAULT_CONF2 == 1 << m.CONF2_IQEN
        assert m.conf2(iqen=False) == m.DEFAULT_CONF2

    def test_conf2_keeps_2bit_sign_magnitude_cmos(self):
        """What J1 and the host decode (FW-7) assume: 2 bits, sign/magnitude, CMOS drivers.

        Table 8, p.20: FORMAT 10:9 = 01 sign and magnitude; BITS 8:6 = 010 two bits;
        DRVCFG 5:4 = 00 CMOS logic.
        """
        word = m.conf2()
        assert (word >> m.CONF2_FORMAT) & 0b11 == m.FORMAT_SIGN_MAGNITUDE == 0b01
        assert (word >> m.CONF2_BITS) & 0b111 == m.BITS_2 == 0b010
        assert (word >> m.CONF2_DRVCFG) & 0b11 == m.DRVCFG_CMOS == 0b00
        assert (word >> m.CONF2_AGCMODE) & 0b11 == m.AGCMODE_INDEPENDENT_IQ

    def test_gainref_is_170_for_33_percent_magnitude_density(self):
        assert (m.conf2() >> m.CONF2_GAINREF) & 0xFFF == m.GAINREF == 170
        assert (m.DEFAULT_CONF2 >> m.CONF2_GAINREF) & 0xFFF == 170

    def test_conf2_is_actually_written(self):
        """The earlier revision never wrote CONF2 at all, so IQEN could not come right."""
        addrs = [a for a, _ in m.design_configuration().as_writes()]
        assert m.ADDR_CONF2 in addrs

    def test_conf2_fields_are_range_checked(self):
        with pytest.raises(ValueError):
            m.conf2(gainref=1 << 12)
        with pytest.raises(ValueError):
            m.conf2(bits=0b1000)


class TestReferenceBuffer:
    """FW-3. A TCXO drives the buffer path, and PLLCONF's reserved bits stay at POR."""

    def test_ixtal_selects_buffer_normal_current(self):
        """Table 10, p.21: "IXTAL 20:19 01 ... 01: buffer normal current"."""
        assert (m.pllconf() >> m.PLLCONF_IXTAL) & 0b11 == m.IXTAL_BUFFER_NORMAL == 0b01

    def test_reserved_d18_d14_left_at_por(self):
        """Table 10, p.21, verbatim row: "RESERVED 18:14 10000 --".

        The earlier revision zeroed these as XTALCAP, a field that exists only on the non-B
        MAX2769. On the B they are reserved and must hold their POR value.
        """
        ours = (m.pllconf() >> m.PLLCONF_RESERVED_18_14) & 0b11111
        por = (m.DEFAULT_PLLCONF >> m.PLLCONF_RESERVED_18_14) & 0b11111
        assert ours == por == m.PLLCONF_RESERVED_18_14_POR == 0b10000

    def test_xtalcap_name_is_gone(self):
        with pytest.raises(AttributeError, match="RESERVED"):
            m.PLLCONF_XTALCAP  # noqa: B018

    def test_pllconf_differs_from_por_only_in_int_pll(self):
        """Everything else in PLLCONF -- including every RESERVED bit -- is the POR value."""
        assert m.pllconf() == 0x9EC0000
        assert m.pllconf() ^ m.DEFAULT_PLLCONF == 1 << m.PLLCONF_INT_PLL

    def test_clkout_is_enabled_at_the_reference_frequency(self):
        """J1's CLKOUT_19M2 relies on REFOUTEN = 1 and REFDIV = 11 (CLKOUT = XTAL).

        Table 10, p.21: "REFOUTEN 24 1 Clock buffer enable" and "REFDIV 22:21 11 ...
        11: clock frequency = XTAL."
        """
        word = m.pllconf()
        assert (word >> m.PLLCONF_REFOUTEN) & 1 == 1
        assert (word >> m.PLLCONF_REFDIV) & 0b11 == m.REFDIV_XTAL == 0b11

    def test_charge_pump_at_half_milliamp(self):
        """Table 10, p.22: "ICP 9 0 ... Set 1 for 1mA and 0 for 0.5mA"."""
        assert (m.pllconf() >> m.PLLCONF_ICP) & 1 == 0
        assert (m.pllconf(icp_1ma=True) >> m.PLLCONF_ICP) & 1 == 1


class TestWriteOrder:
    def test_exact_write_order(self):
        """CONF1, CONF2, PLLCONF, DIV, FDIV, CONF3, STRM, CLK -- the first five are also the
        register-map order 0x08..0x0C (FW-10)."""
        addrs = [a for a, _ in m.design_configuration().as_writes()]
        assert addrs == [m.ADDR_CONF1, m.ADDR_CONF2, m.ADDR_PLLCONF, m.ADDR_DIV, m.ADDR_FDIV,
                         m.ADDR_CONF3, m.ADDR_STRM, m.ADDR_CLK]

    def test_pllconf_is_written_before_the_divider_words(self):
        """INT_PLL must be cleared before FDIV means anything."""
        addrs = [a for a, _ in m.design_configuration().as_writes()]
        assert addrs.index(m.ADDR_PLLCONF) < addrs.index(m.ADDR_DIV)
        assert addrs.index(m.ADDR_PLLCONF) < addrs.index(m.ADDR_FDIV)

    def test_every_register_written_once(self):
        addrs = [a for a, _ in m.design_configuration().as_writes()]
        assert len(addrs) == len(set(addrs))

    def test_golden_words(self):
        """The exact words the gateware ROM must carry. Change these only with a datasheet cite."""
        assert dict(m.design_configuration().as_writes()) == {
            m.ADDR_CONF1: 0xA29B80D,
            m.ADDR_CONF2: 0x855028C,
            m.ADDR_PLLCONF: 0x9EC0000,
            m.ADDR_DIV: 0x00A6008,
            m.ADDR_FDIV: 0x7000070,
            m.ADDR_CONF3: 0xEAFF1DC,  # power-on word + PGAQEN (D12)
            m.ADDR_STRM: 0x8000000,
            m.ADDR_CLK: 0x10061B2,
        }


class TestFullRegisterSet:
    """FW-10: every functional register is written at start-up, the two test
    registers never.  At power-up the part sees one uncontrolled CS edge (HW-8) and the 3-wire
    interface is write-only, so a register that is not rewritten cannot be trusted."""

    def test_power_on_words_table6(self):
        """Table 6 (p.19), column "POWER-ON RESET, PGM = 0 (hex)"."""
        assert m.DEFAULT_CONF3 == 0xEAFE1DC
        assert m.DEFAULT_STRM == 0x8000000
        assert m.DEFAULT_CLK == 0x10061B2
        assert m.DEFAULT_TEST1 == 0x1E0F401
        assert m.DEFAULT_TEST2 == 0x28C0402

    def test_all_functional_registers_written(self):
        addrs = {a for a, _ in m.design_configuration().as_writes()}
        assert addrs == {0, 1, 2, 3, 4, 5, 6, 7}

    def test_test_registers_never_written(self):
        """Table 5 (p.18): TEST1 (1000) and TEST2 (1001) are "Reserved for test mode"."""
        addrs = [a for a, _ in m.design_configuration().as_writes()]
        assert m.ADDR_TEST1 not in addrs and m.ADDR_TEST2 not in addrs

    def test_added_words_are_power_on_values(self):
        """STRM and CLK at power-on; CONF3 at power-on except PGAQEN (D12), see the next test."""
        words = dict(m.design_configuration().as_writes())
        assert words[m.ADDR_CONF3] == m.DEFAULT_CONF3 | (1 << m.CONF3_PGAQEN)
        assert words[m.ADDR_STRM] == m.DEFAULT_STRM
        assert words[m.ADDR_CLK] == m.DEFAULT_CLK

    def test_q_channel_pga_enabled_with_iqen(self):
        """ADI MAX2769B note: CONF3 bits 13 / 12 enable the I / Q PGAs (marked reserved in Table 9).
        POR has PGAQEN = 0, which leaves Q1/Q0 static although IQEN = 1 (seen on hardware)."""
        cfg = m.design_configuration()
        assert (cfg.conf2 >> m.CONF2_IQEN) & 1 == 1
        assert (cfg.conf3 >> m.CONF3_PGAIEN) & 1 == 1
        assert (cfg.conf3 >> m.CONF3_PGAQEN) & 1 == 1
        assert (m.DEFAULT_CONF3 >> m.CONF3_PGAQEN) & 1 == 0
        assert m.conf3(q_channel=False) == m.DEFAULT_CONF3

    def test_conf3_reconstructs_from_table9_rows(self):
        """Table 9 (p.20-21) rows, D27 first: GAININ 111010, 1, HILOADEN 0, 1111, FHIPEN 1, 1, 1, 0,
        STRMEN 0, STRMSTART 0, STRMSTOP 0, 111, STRMBITS 01, STAMPEN 1, TIMESYNCEN 1, DATSYNCEN 0,
        STRMRST 0."""
        bits = "111010" "1" "0" "1111" "1" "1" "1" "0" "0" "0" "0" "111" "01" "1" "1" "0" "0"
        assert len(bits) == 28
        assert int(bits, 2) == m.DEFAULT_CONF3

    def test_conf3_keeps_streaming_off(self):
        """Table 9 (p.20): "STRMEN 11 0" -- the DSP serial-streaming interface stays out of the path."""
        assert (m.design_configuration().conf3 >> 11) & 1 == 0

    def test_clk_matches_table14_fields(self):
        """Table 14 (p.23): L_CNT 27:16 = 256d, M_CNT 15:4 = 1563d, FCLKIN 3 = 0, ADCCLK 2 = 0,
        RESERVED 1 = 1, MODE 0 = 0."""
        clk = m.design_configuration().clk
        assert (clk >> 16) & 0xFFF == 256
        assert (clk >> 4) & 0xFFF == 1563
        assert (clk >> 3) & 1 == 0 and (clk >> 2) & 1 == 0
        assert (clk >> 1) & 1 == 1 and clk & 1 == 0


class TestSerialFrame:
    """The 3-wire wire format the RTL shifts out.

    p.17: "A 32-bit word, with the MSB (D27) being sent first, is clocked into a serial shift
    register when the chip-select signal is asserted low." Figure 5 (p.18) shows the SDATA
    order DATA MSB ... DATA LSB, ADDR MSB ... ADDR LSB.
    """

    def test_frame_is_28_data_bits_then_4_address_bits(self):
        assert m.SERIAL_DATA_BITS == 28
        assert m.SERIAL_ADDR_BITS == 4
        assert m.SERIAL_FRAME_BITS == 32
        assert m.serial_frame(0b1001, 0x8000001) == 0x80000019
        assert m.serial_frame(m.ADDR_FDIV, 0x7000070) == 0x70000705

    def test_bit_list_is_msb_first_d27_to_d0_then_a3_to_a0(self):
        bits = m.frame_bits(0b1001, 0x8000001)
        assert len(bits) == 32
        assert bits[0] == 1  # D27, sent first
        assert bits[1:27] == [0] * 26  # D26..D1
        assert bits[27] == 1  # D0
        assert bits[28:] == [1, 0, 0, 1]  # A3 A2 A1 A0, A0 sent last

    def test_design_fdiv_frame_bit_by_bit(self):
        """FDIV = 0x7000070 to address 0101, written out longhand from Figure 5."""
        expected = (
            [0, 1, 1, 1]  # D27..D24
            + [0, 0, 0, 0]  # D23..D20
            + [0, 0, 0, 0]  # D19..D16
            + [0, 0, 0, 0]  # D15..D12
            + [0, 0, 0, 0]  # D11..D8
            + [0, 1, 1, 1]  # D7..D4  (reserved 0x70)
            + [0, 0, 0, 0]  # D3..D0
            + [0, 1, 0, 1]  # A3..A0 = FDIV
        )
        assert m.frame_bits(m.ADDR_FDIV, 0x7000070) == expected

    def test_bits_round_trip_to_word_and_address(self):
        for addr, word in m.design_configuration().as_writes():
            bits = m.frame_bits(addr, word)
            value = 0
            for b in bits:
                value = (value << 1) | b
            assert value >> 4 == word
            assert value & 0xF == addr

    def test_frames_match_writes(self):
        cfg = m.design_configuration()
        assert cfg.as_frames() == [m.serial_frame(a, w) for a, w in cfg.as_writes()]
        assert all(0 <= f < (1 << 32) for f in cfg.as_frames())

    def test_rejects_out_of_range(self):
        with pytest.raises(ValueError, match="address"):
            m.serial_frame(16, 0)
        with pytest.raises(ValueError, match="word"):
            m.serial_frame(0, 1 << 28)

    def test_latch_edge_and_chip_select_polarity(self):
        """Pin 9 (p.11): "Data is clocked in on the rising edge of the SCLK."
        Pin 10 (p.12): "Set CS low to allow serial data to shift in. Set CS high when the
        loading action is completed."
        """
        assert m.SERIAL_LATCH_EDGE == "rising"
        assert m.SERIAL_CS_ACTIVE_LOW is True

    def test_timing_table4(self):
        """Table 4 (p.18): tCSS 10, tDS 10, tDH 10, tCH 25, tCL 25, tCSH 10 ns; tCSW 1 clock."""
        assert m.SERIAL_T_CSS_NS == 10
        assert m.SERIAL_T_DS_NS == 10
        assert m.SERIAL_T_DH_NS == 10
        assert m.SERIAL_T_CH_NS == 25
        assert m.SERIAL_T_CL_NS == 25
        assert m.SERIAL_T_CSH_NS == 10
        assert m.SERIAL_T_CSW_CLOCKS == 1
        assert m.SERIAL_SCLK_MAX_HZ == pytest.approx(20e6)
        # The design's 1 MHz SCLK has a 500 ns half-period against a 25 ns requirement.
        assert 1e6 < m.SERIAL_SCLK_MAX_HZ


class TestRemovedNonBNames:
    """Names inherited from the non-B datasheet fail loudly rather than silently mis-pack."""

    @pytest.mark.parametrize(
        "name",
        ["FBW_18M", "FBW_8M", "PLLCONF_XTALCAP", "PLLCONF_CPTEST",
         "CONF1_ILNA1", "CONF1_ILNA2", "CONF1_ILO", "CONF1_IMIX"],
    )
    def test_removed_name_raises_with_datasheet_reference(self, name):
        with pytest.raises(AttributeError, match="19-5875"):
            getattr(m, name)

    def test_unknown_name_is_a_plain_attribute_error(self):
        with pytest.raises(AttributeError, match="has no attribute"):
            m.DOES_NOT_EXIST  # noqa: B018
