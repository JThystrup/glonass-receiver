"""Faster, bit-exact drop-in for :class:`glonass.frontend_sim.FrontendSim`.

:mod:`glonass.frontend_sim` is the golden model of the FPGA virtual front end and is
written for clarity: its noise LFSR advances 64 bits per sample through 353-bit numpy
XORs (one call per block), which costs ~13 s per second of 19.2 MSPS signal on a PC --
too slow for the multi-satellite, tens-of-seconds scenarios of the end-to-end proof
(:mod:`glonass.scenario`, ``tests/test_scenario_e2e.py``).

This module produces **identical nibbles** (asserted in ``tests/``) about 8x
faster. Nothing about the model changes; only the evaluation order of the same linear
recurrence:

* Frobenius leap. Over GF(2) the trinomial recurrence ``s[t+L] = s[t+k] ^ s[t]``
  implies ``s[t + J L] = s[t + J k] ^ s[t]`` for every power of two ``J`` (square the
  polynomial: ``(x^L + x^k + 1)^2 = x^2L + x^2k + 1`` in characteristic 2, and so on).
  With ``J = 256`` a block of ``J (L - k)`` >= 85 k new bits depends only on bits
  before the block, so one numpy XOR fills it. The first ``J L`` bits of a run come
  from the base recurrence exactly as :class:`~glonass.frontend_sim.NoiseGen` does.
* The four 16-bit uniforms per sample are assembled with ``np.packbits`` (LSB first)
  and a ``uint16`` view instead of an ``int64`` matrix product.

The channel data path (:meth:`FrontendSim._segment`) is left untouched: it is already
vectorised and costs ~1 s per channel-second.
"""

from __future__ import annotations

import numpy as np

from . import frontend_sim as fsim

LEAP_LOG2 = 8
LEAP_J = 1 << LEAP_LOG2  # 256


class FastNoiseGen(fsim.NoiseGen):
    """Same state, same output as :class:`glonass.frontend_sim.NoiseGen`.

    Output bit ``x`` (``x = 0`` is ``s[L]``, the first bit of the first new sample) is
    stored LSB-first in a packed byte array. Both leap lags ``J L`` and ``J (L - k)``
    are multiples of 8 bits (``J = 256``), so for ``x >= J L`` the leaped recurrence
    ``out[x] = out[x - J(L-k)] ^ out[x - J L]`` is a byte-aligned XOR of earlier bytes
    of the same packed array; the first ``J L`` output bits (0.2 % of a 1 M-sample
    call) come from the unpacked base recurrence. The packed bytes *are* the uniforms
    (``uniform i`` of sample ``n`` = output bits ``64 n + 16 i .. + 15``, LSB first).
    """

    def _packed(self, count: int) -> np.ndarray:
        """The next ``64 * count`` output bits, packed LSB-first; advances the state.
        Requires ``64 * count >= L``."""
        L, k = self.L, self.k
        n_bits = fsim.LFSR_LEAP * count
        blk = L - k
        head = min(n_bits, LEAP_J * L)  # multiple of 8: 64 | n_bits and 256 | J L
        arr = np.empty(L + head, dtype=np.uint8)
        arr[:L] = self.state
        t = 0
        while t < head:
            e = min(blk, head - t)
            np.bitwise_xor(arr[t + k : t + k + e], arr[t : t + e], out=arr[t + L : t + L + e])
            t += e
        packed = np.empty(n_bits // 8, dtype=np.uint8)
        packed[: head // 8] = np.packbits(arr[L:].reshape(-1, 8), axis=1, bitorder="little").reshape(-1)
        jl, jblk = LEAP_J * L // 8, LEAP_J * blk // 8  # byte lags
        q = head // 8
        nq = packed.size
        while q < nq:
            e = min(jblk, nq - q)
            np.bitwise_xor(packed[q - jblk : q - jblk + e], packed[q - jl : q - jl + e], out=packed[q : q + e])
            q += e
        # new state = the last L output bits = s[64 count .. 64 count + L - 1]
        x0 = n_bits - L
        tail = np.unpackbits(packed[x0 // 8 :], bitorder="little")
        self.state = tail[x0 % 8 : x0 % 8 + L].copy()
        return packed

    def uniforms(self, count: int) -> np.ndarray:
        if fsim.LFSR_LEAP * count < self.L:  # < 9 samples: state straddles the head
            return super().uniforms(count)
        return self._packed(count).view("<u2").astype(np.int64).reshape(count, fsim.NOISE_K)

    def noise(self, count: int) -> np.ndarray:
        if fsim.LFSR_LEAP * count < self.L:
            return super().noise(count)
        u16 = self._packed(count).view("<u2").reshape(count, fsim.NOISE_K)
        return u16.sum(axis=1, dtype=np.int64) - fsim.NOISE_OFFSET


class FastFrontendSim(fsim.FrontendSim):
    """:class:`~glonass.frontend_sim.FrontendSim` with :class:`FastNoiseGen` noise and
    a leaner (identical) channel segment: the per-tick words F/CR are evaluated once per
    tick and expanded, arithmetic is done in place, and the amplitude is folded into a
    per-segment copy of the trig table. The ``debug=True`` path uses the original."""

    def soft_reset(self) -> None:
        super().soft_reset()
        self.noise_i = FastNoiseGen(*fsim.LFSR_I, self.seed_i)
        self.noise_q = FastNoiseGen(*fsim.LFSR_Q, self.seed_q)

    def _segment(self, c, s0, s1, sI, sQ, off, want_output, dbg):
        if dbg is not None:
            return super()._segment(c, s0, s1, sI, sQ, off, want_output, dbg)
        st = self.ch[c]
        L = s1 - s0
        TICK = fsim.TICK
        base = (s0 - c) // TICK
        T = (s1 - 1 - c) // TICK - base  # tick count of the last sample
        j = np.arange(T + 1, dtype=np.int64)
        f_j = st.F + st.RF * j
        f_j = ((f_j + (1 << (fsim.F_BITS - 1))) & fsim._MASK(fsim.F_BITS)) - (1 << (fsim.F_BITS - 1))
        cr_j = st.CR + st.CRR * j
        if cr_j.min() < 0 or cr_j.max() >= (1 << (fsim.CR_BITS - 1)):
            raise ValueError("code rate left [0, 0.5) chip/sample (64-bit CR wrap not modelled)")
        if T == 0:
            runs = np.array([L], dtype=np.int64)
        else:
            t1 = (base + 1) * TICK + c  # first tick instant after s0
            runs = np.full(T + 1, TICK, dtype=np.int64)
            runs[0] = t1 - s0
            runs[-1] = s1 - (t1 + TICK * (T - 1))
        fi = np.repeat(f_j >> fsim.F_FRAC, runs)
        cri = np.repeat(cr_j >> fsim.CR_FRAC, runs)
        cp = np.cumsum(fi)
        cu = np.cumsum(cri)
        p_m = np.empty(L, dtype=np.int64)
        p_m[0] = st.P
        np.add(cp[:-1], st.P, out=p_m[1:])
        p_m &= fsim._MASK(fsim.P_BITS)
        u = np.empty(L, dtype=np.int64)
        u[0] = st.Cf
        np.add(cu[:-1], st.Cf, out=u[1:])
        ci_tot = u >> fsim.CF_BITS
        ci_tot += st.Ci
        e_tot, ci_m = np.divmod(ci_tot, fsim.CODE_CHIPS)
        e_tot += st.E
        nsym = e_tot // 10
        u_end = st.Cf + int(cu[-1])
        ci_tot_end = st.Ci + (u_end >> fsim.CF_BITS)
        e_tot_end = st.E + ci_tot_end // fsim.CODE_CHIPS
        nb_end = e_tot_end // 10
        vals = [st.sym]
        for jj in range(1, nb_end + 1):
            idx = int(np.searchsorted(nsym, jj))
            vals.append(self._pop_symbol(c, s0 + idx, vals[-1]))
        if want_output and st.en and st.A:
            sym_m = np.asarray(vals, dtype=np.int64)[nsym]
            bpsk = fsim.CODE_ROM[ci_m]
            bpsk ^= sym_m
            bpsk <<= fsim.TRIG_ADDR_BITS - 1
            addr = p_m >> (fsim.P_BITS - fsim.TRIG_ADDR_BITS)
            addr &= fsim.TRIG_SIZE - 1
            addr ^= bpsk
            sI[off : off + L] += (st.A * fsim.COS_LUT)[addr]
            sQ[off : off + L] += (st.A * fsim.SIN_LUT)[addr]
        st.P = int((st.P + int(cp[-1])) & fsim._MASK(fsim.P_BITS))
        st.Cf = u_end & fsim._MASK(fsim.CF_BITS)
        st.Ci = ci_tot_end % fsim.CODE_CHIPS
        st.E = e_tot_end % 10
        st.sym = vals[-1]
        st.F = int(f_j[-1])
        st.CR = int(cr_j[-1])


__all__ = ["FastNoiseGen", "FastFrontendSim", "LEAP_J"]
