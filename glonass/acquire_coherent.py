"""Coherent acquisition for short captures (up to 10 ms), with one symbol transition.

:mod:`glonass.acquire` integrates 1 ms coherently and sums dwells in power. On an
8 ms capture that is 8 noncoherent looks, which throws away roughly 3 dB against
integrating all 8 ms coherently. Coherent integration is limited by the 100 Hz
meander: a sign flip can occur at any 10 ms symbol edge, so a window of up to
10 ms holds at most one. This module integrates the whole window coherently and
searches that one transition explicitly.

Algorithm, per FDMA channel ``k`` (vectorised; see ``_channel_search``)
-----------------------------------------------------------------------
1. Mix the channel to DC and decimate to a whole number of samples per 1 ms
   (2.4 MHz for a 19.2 MHz capture), exactly as :mod:`glonass.acquire` does.
2. Coarse Doppler bins (default 250 Hz, intra-millisecond loss <= 0.23 dB): wipe
   with the coarse carrier on *global* time, then one zero-padded 2N-point FFT
   correlation per 1 ms block ``m``. Its two halves give, for every code lag
   ``tau`` (the sample where the code epoch falls in the block), the partial
   correlations ``B_m(tau)`` over samples ``[0, tau)`` and ``A_m(tau)`` over
   ``[tau, N)``. Their sum is the usual circular correlation.
3. Symbol edges coincide with code epochs, so in time order the capture is the
   sequence of epoch-aligned pieces ``B_0 | A_0+B_1 | ... | A_{M-2}+B_{M-1} | A_{M-1}``
   and a transition can only fall between two pieces. For each fine Doppler
   offset ``d`` (default ``0.4 / T``, 50 Hz for 8 ms) each block is rotated by
   ``exp(-j 2 pi d t_m)`` and the pieces are prefix-summed. With ``Q_t`` the sum
   of the first ``t`` pieces and ``Q`` the total, the statistic is
   ``max(|Q|^2, max_t |2 Q_t - Q|^2)``: "no flip" or "flip after piece t". This is
   exact in where the flip can fall, costs one cumulative sum, and needs no
   assumption about how the receiver's millisecond grid lines up with the code.
4. Optional: split the window into groups of ``coherent_ms`` blocks, run step 3
   per group and add the group powers (e.g. 2 x 4 ms).

Detection statistic and threshold
---------------------------------
The statistic of a cell is normalised by the noise power of a no-flip coherent
sum, estimated per Doppler row as ``median_tau |Q|^2 / ln 2`` (exponential under
noise only). The row estimate is floored at the channel-wide estimate, so a CW
spur that lifts a whole row (it is flat in code phase after despreading) cannot
produce a false peak, while an ordinary row keeps the channel-wide reference.
Under noise alone a cell then follows a Gamma(G) law (G = number of groups) up to
the transition search; the search over Doppler x code phase x transition behaves
like ``N_eff`` independent cells with ``N_eff = c * n_doppler * 511`` and the
constant ``c`` measured by Monte Carlo on 2-bit quantised noise for each mode
(``scripts/acq_sensitivity.py calibrate``; the numbers are in
``_NEFF_PER_CELL``). :func:`threshold` turns that into a threshold for a stated
false-alarm probability over the whole search (all channels, both conventions).

I/Q convention
--------------
Conjugating the capture maps channel ``k`` to ``-k`` and Doppler ``f`` to ``-f``.
``conventions=("direct", "mirror")`` searches both; a result labelled ``mirror``
gives ``k`` and Doppler in the conjugated (spectrum-flipped) frame.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy import fft as sfft
from scipy.ndimage import median_filter
from scipy.signal import resample_poly
from scipy.special import gammaincc

from .acquire import GUARD_CHIPS, choose_decimation
from .code import sample_code
from .constants import CHANNELS, CODE_CHIPS, CODE_RATE_HZ, L1_BASE_HZ, channel_frequency

LN2 = float(np.log(2.0))
DEFAULT_DOPPLER_HZ = 10_000.0
DEFAULT_COARSE_STEP_HZ = 250.0
DEFAULT_PFA = 0.01
MAX_COHERENT_MS = 10  # the meander symbol: at most one transition fits
FFT_WORKERS = -1  # scipy.fft threads; set to 1 inside a process pool

# Effective independent cells per (Doppler bin x 511 chips), by mode, from the
# Monte Carlo in scripts/acq_sensitivity.py (2-bit quantised noise, fs 19.2 MHz, 8 ms,
# +/-10 kHz, default Doppler grid, 80 captures x 14 channels = 1120 channel searches;
# fitted at the median of the per-channel maximum, and the fitted law predicts the 90th
# percentile to within 1.3 % in every mode). Keys: (group length in ms, flip search).
#   (8, True)  median max 15.85 -> 25.7      (8, False) 13.85 -> 3.48
#   (4, True)  median max 19.08 -> 53.6      (1, False) 26.90 -> 3.00
# The flip search is what makes the flip modes large: the best of 9 correlated flip
# hypotheses per cell has ~8x the tail of one exponential (checked per cell).
# Unlisted modes (other window lengths) fall back to the conservative values below.
_NEFF_PER_CELL: dict[tuple[int, bool], float] = {
    (8, True): 26.0,
    (8, False): 3.5,
    (4, True): 54.0,
    (1, False): 3.0,
}
_NEFF_FALLBACK = {True: 60.0, False: 4.0}


@dataclass
class CoherentResult:
    """Best cell of one channel / convention."""

    k: int
    convention: str  # "direct" or "mirror"
    z: float  # peak statistic, in units of the no-flip coherent noise power
    threshold: float
    detected: bool
    doppler_hz: float
    code_phase_chips: float
    cn0_dbhz: float
    carrier_hz: float
    transition_ms: float | None = None  # where the sign flip was placed, ms from capture start
    second_z: float = 0.0  # best cell outside +/-2 chips of the peak code phase
    groups: int = 1
    group_ms: float = 0.0
    n_doppler: int = 0
    extra: dict = field(default_factory=dict)

    @property
    def margin_db(self) -> float:
        """Peak over threshold, dB (positive = detected)."""
        return float(10.0 * np.log10(max(self.z, 1e-12) / self.threshold))

    @property
    def ratio(self) -> float:
        """Peak over the best cell outside the guard band (cf. glonass.acquire metric)."""
        return float(self.z / self.second_z) if self.second_z > 0 else float("inf")

    def __str__(self) -> str:
        flag = "ACQ " if self.detected else "  . "
        tr = "  none " if self.transition_ms is None else f"{self.transition_ms:6.2f}"
        return (
            f"{flag}{self.convention:6s} k={self.k:+d}  Z={self.z:6.1f} thr={self.threshold:5.1f} "
            f"({self.margin_db:+5.1f} dB)  fd={self.doppler_hz:+8.1f} Hz  "
            f"phase={self.code_phase_chips:7.2f} chip  flip@{tr} ms  "
            f"C/N0~{self.cn0_dbhz:5.1f} dB-Hz  ratio={self.ratio:4.2f}"
        )


# --------------------------------------------------------------------------
# Threshold
# --------------------------------------------------------------------------
def gamma_tail(z, groups: int):
    """P(X > z) for X ~ Gamma(groups, 1): a sum of ``groups`` unit exponentials."""
    return gammaincc(groups, np.asarray(z, dtype=np.float64))


def neff_per_cell(group_ms: int, transition: bool) -> float:
    key = (int(group_ms), bool(transition))
    return _NEFF_PER_CELL.get(key, _NEFF_FALLBACK[bool(transition)])


def effective_cells(n_doppler: int, group_ms: int, transition: bool) -> float:
    """Independent-cell equivalent of one channel search."""
    return neff_per_cell(group_ms, transition) * n_doppler * CODE_CHIPS


def threshold(
    pfa: float,
    n_doppler: int,
    groups: int = 1,
    group_ms: int = 8,
    transition: bool = True,
    n_searches: int = 14,
) -> float:
    """Threshold on ``z`` giving false-alarm probability ``pfa`` over ``n_searches``
    channel searches (channels x conventions) of ``n_doppler`` Doppler bins each."""
    if not 0.0 < pfa < 1.0:
        raise ValueError("pfa must be in (0, 1)")
    n_eff = effective_cells(n_doppler, group_ms, transition) * n_searches
    # 1 - (1 - p_cell)^n_eff = pfa  ->  p_cell = -expm1(log1p(-pfa) / n_eff)
    p_cell = -np.expm1(np.log1p(-pfa) / n_eff)
    lo, hi = 0.0, 200.0 + 10.0 * groups
    for _ in range(200):  # bisection on the monotone Gamma tail
        mid = 0.5 * (lo + hi)
        if gamma_tail(mid, groups) > p_cell:
            lo = mid
        else:
            hi = mid
    return float(0.5 * (lo + hi))


def pfa_of(z: float, n_doppler: int, groups: int = 1, group_ms: int = 8,
           transition: bool = True, n_searches: int = 1) -> float:
    """Probability that noise alone exceeds ``z`` somewhere in ``n_searches`` searches."""
    n_eff = effective_cells(n_doppler, group_ms, transition) * n_searches
    return float(-np.expm1(n_eff * np.log1p(-gamma_tail(z, groups))))


# --------------------------------------------------------------------------
# Narrowband line excision
# --------------------------------------------------------------------------
def excise_lines(iq: np.ndarray, threshold_db: float = 15.0, width: int = 257,
                 guard_bins: int = 2) -> tuple[np.ndarray, dict]:
    """Zero narrow spectral lines (CW spurs) in one FFT over the whole capture.

    A bin is a line when its power exceeds the running median of the spectrum
    (``width`` bins) by ``threshold_db``; it and ``guard_bins`` either side are
    zeroed. A GLONASS signal never trips this: its power is spread over ~1000 code
    lines, each >10 dB under the noise in one bin even at 45 dB-Hz over 8 ms.
    Returns ``(cleaned complex64, info)`` with the excised frequencies (Hz, relative
    to the capture centre, in the capture's own frame) and the removed power share.
    """
    x = np.asarray(iq, dtype=np.complex64)
    n = x.size
    X = sfft.fft(x, workers=FFT_WORKERS)
    p = (X.real.astype(np.float64) ** 2 + X.imag.astype(np.float64) ** 2)
    loc = median_filter(p, size=width, mode="wrap")
    loc = np.maximum(loc, np.finfo(np.float64).tiny)
    hit = p > loc * 10.0 ** (threshold_db / 10.0)
    hit[0] = False  # DC is handled by mean removal, not excision
    idx = np.flatnonzero(hit)
    mask = np.zeros(n, dtype=bool)
    for g in range(-guard_bins, guard_bins + 1):
        mask[(idx + g) % n] = True
    removed = float(p[mask].sum() / max(p.sum(), np.finfo(float).tiny))
    X[mask] = 0
    y = sfft.ifft(X, workers=FFT_WORKERS).astype(np.complex64)
    freqs = np.fft.fftfreq(n, 1.0)[idx]  # cycles/sample; scaled by the caller's fs
    order = np.argsort(p[idx])[::-1]
    info = {
        "n_lines_bins": int(idx.size),
        "n_zeroed_bins": int(mask.sum()),
        "removed_power_fraction": removed,
        "line_freqs_norm": freqs[order],
        "line_excess_db": 10.0 * np.log10(p[idx][order] / loc[idx][order]),
    }
    return y, info


# --------------------------------------------------------------------------
# Core search
# --------------------------------------------------------------------------
def _fine_offsets(coarse_step: float, fine_step: float) -> np.ndarray:
    n_fine = max(1, int(np.ceil(coarse_step / fine_step - 1e-9)))
    step = coarse_step / n_fine
    return (np.arange(n_fine) - (n_fine - 1) / 2.0) * step


@dataclass
class _Plan:
    fs: float
    decim: int
    fs_dec: float
    spms: int
    n_blocks: int
    group_ms: int
    groups: int
    transition: bool
    coarse: np.ndarray
    fine: np.ndarray
    replica_fft_conj: np.ndarray  # (2N,) complex64

    @property
    def dopplers(self) -> np.ndarray:
        """Full Doppler grid, row order of the statistic arrays: coarse-major."""
        return (self.coarse[:, None] + self.fine[None, :]).ravel()

    @property
    def n_doppler(self) -> int:
        return self.coarse.size * self.fine.size


def make_plan(
    fs: float,
    n_samples: int,
    doppler_range: tuple[float, float] = (-DEFAULT_DOPPLER_HZ, DEFAULT_DOPPLER_HZ),
    n_ms: int | None = None,
    coherent_ms: int | None = None,
    transition: bool | None = None,
    coarse_step: float = DEFAULT_COARSE_STEP_HZ,
    fine_step: float | None = None,
    decim: int | None = None,
) -> _Plan:
    if decim is None:
        decim = choose_decimation(fs)
    fs_dec = fs / decim
    spms = int(round(fs_dec * 1e-3))
    avail = int(n_samples // round(fs * 1e-3))
    if n_ms is None:
        n_ms = min(avail, MAX_COHERENT_MS) if coherent_ms is None else avail
    if n_ms < 1 or n_ms > avail:
        raise ValueError(f"n_ms={n_ms} but the capture holds {avail} whole ms")
    group_ms = n_ms if coherent_ms is None else int(coherent_ms)
    if group_ms < 1 or n_ms % group_ms:
        raise ValueError(f"coherent_ms={group_ms} must divide n_ms={n_ms}")
    if group_ms > MAX_COHERENT_MS:
        raise ValueError(f"coherent_ms={group_ms} > {MAX_COHERENT_MS}: more than one symbol edge can fall inside")
    if transition is None:
        transition = group_ms > 1
    t_group = group_ms * 1e-3
    if fine_step is None:
        fine_step = min(coarse_step, 0.4 / t_group)
    fine = _fine_offsets(coarse_step, fine_step)
    coarse = np.arange(doppler_range[0], doppler_range[1] + coarse_step / 2, coarse_step)
    code = sample_code(spms, fs_dec).astype(np.complex64)
    rep = np.conj(sfft.fft(code, n=2 * spms)).astype(np.complex64)
    return _Plan(fs=fs, decim=decim, fs_dec=fs_dec, spms=spms, n_blocks=n_ms,
                 group_ms=group_ms, groups=n_ms // group_ms, transition=bool(transition),
                 coarse=coarse, fine=fine, replica_fft_conj=rep)


def _baseband_blocks(iq: np.ndarray, plan: _Plan, f_off: float) -> np.ndarray:
    """Mix ``f_off`` to DC, decimate, return ``(n_blocks, spms)`` complex64."""
    n_in = int(round(plan.n_blocks * 1e-3 * plan.fs))
    x = np.asarray(iq[:n_in], dtype=np.complex128)
    t = np.arange(x.size, dtype=np.float64) / plan.fs
    x = x * np.exp(-2j * np.pi * f_off * t)
    if plan.decim > 1:
        x = resample_poly(x, 1, plan.decim)
    return x[: plan.n_blocks * plan.spms].reshape(plan.n_blocks, plan.spms).astype(np.complex64)


def _channel_search(blocks: np.ndarray, plan: _Plan, chunk: int = 24):
    """Statistic grid for one channel.

    Returns ``(stat, rowmed, tpos)``: ``stat`` (n_doppler, N) the summed group power
    (best flip hypothesis per group), ``rowmed`` (n_doppler,) the median over code
    phase and group of the no-flip coherent power of one group (the noise reference:
    exponential under noise, so mean = median / ln 2), and ``tpos`` (n_doppler, N)
    int8 flip index of the first group that used one (-1 = none).
    """
    M, N = blocks.shape
    L, G = plan.group_ms, plan.groups
    n_c, n_f = plan.coarse.size, plan.fine.size
    t_glob = (np.arange(M * N, dtype=np.float64) / plan.fs_dec).reshape(M, N)
    t_mid = (np.arange(M, dtype=np.float64) + 0.5) * 1e-3
    fine_rot = np.exp(-2j * np.pi * plan.fine[:, None] * t_mid[None, :]).astype(np.complex64)  # (n_f, M)

    stat = np.empty((n_c, n_f, N), dtype=np.float32)
    rowmed = np.empty((n_c, n_f), dtype=np.float64)
    tpos = np.full((n_c, n_f, N), -1, dtype=np.int8)

    for c0 in range(0, n_c, chunk):
        fc = plan.coarse[c0:c0 + chunk]
        wipe = np.exp(-2j * np.pi * fc[:, None, None] * t_glob[None]).astype(np.complex64)
        r = sfft.ifft(sfft.fft(blocks[None] * wipe, n=2 * N, axis=-1, workers=FFT_WORKERS)
                      * plan.replica_fft_conj, axis=-1, workers=FFT_WORKERS)
        A = r[..., :N]  # (nc, M, N): samples [tau, N) of block m
        B = r[..., N:]  # samples [0, tau)
        nc = fc.size
        for j in range(n_f):
            rot = fine_rot[j][None, :, None]
            Ag = (A * rot).reshape(nc, G, L, N)
            Bg = (B * rot).reshape(nc, G, L, N)
            pieces = np.zeros((nc, G, L + 1, N), dtype=np.complex64)
            pieces[:, :, :L] += Bg
            pieces[:, :, 1:] += Ag
            Q = np.cumsum(pieces, axis=2)
            tot = Q[:, :, L]
            p_none = tot.real ** 2 + tot.imag ** 2  # (nc, G, N)
            if plan.transition:
                d = 2.0 * Q[:, :, :L] - tot[:, :, None]  # flip after piece t, t = 0..L-1
                p_flip = d.real ** 2 + d.imag ** 2  # (nc, G, L, N)
                best_t = np.argmax(p_flip, axis=2)
                p_best_flip = np.take_along_axis(p_flip, best_t[:, :, None], axis=2)[:, :, 0]
                use = p_best_flip > p_none
                p_grp = np.where(use, p_best_flip, p_none)
                # flip index of the first group that used one, as global piece position
                any_use = use.any(axis=1)
                g_first = np.argmax(use, axis=1)
                t_first = np.take_along_axis(best_t, g_first[:, None, :], axis=1)[:, 0]
                tp = np.where(any_use, g_first * L + t_first, -1)
                tpos[c0:c0 + nc, j] = tp.astype(np.int8)
            else:
                p_grp = p_none
            stat[c0:c0 + nc, j] = p_grp.sum(axis=1)
            rowmed[c0:c0 + nc, j] = np.median(p_none.reshape(nc, G * N), axis=1)
    return (stat.reshape(n_c * n_f, N), rowmed.reshape(n_c * n_f), tpos.reshape(n_c * n_f, N))


def _noise_reference(rowmed: np.ndarray) -> np.ndarray:
    """Per-row noise power of a no-flip coherent sum, floored at the channel estimate."""
    row = np.asarray(rowmed, dtype=np.float64) / LN2
    chan = float(np.median(row))
    return np.maximum(row, chan)


def acquire_channel_coherent(
    iq: np.ndarray,
    fs: float,
    k: int,
    f_center: float = L1_BASE_HZ,
    plan: _Plan | None = None,
    convention: str = "direct",
    pfa: float = DEFAULT_PFA,
    n_searches: int = 14,
    return_grid: bool = False,
    **plan_kw,
):
    """Search one channel. ``iq`` must already be conjugated for ``convention="mirror"``
    (:func:`acquire_coherent` does that once for all channels)."""
    if plan is None:
        plan = make_plan(fs, iq.size, **plan_kw)
    blocks = _baseband_blocks(iq, plan, channel_frequency(k) - f_center)
    stat, rowmed, tpos = _channel_search(blocks, plan)
    sigma2 = _noise_reference(rowmed)
    z = stat / sigma2[:, None]
    di, mi = np.unravel_index(int(np.argmax(z)), z.shape)
    zpk = float(z[di, mi])

    N = plan.spms
    samples_per_chip = plan.fs_dec / CODE_RATE_HZ
    guard = int(np.ceil(GUARD_CHIPS * samples_per_chip))
    off = (np.arange(N) - mi + N // 2) % N - N // 2
    second = float(z[:, np.abs(off) > guard].max())

    thr = threshold(pfa, plan.n_doppler, plan.groups, plan.group_ms, plan.transition, n_searches)
    t_coh = plan.group_ms * 1e-3
    # Z ~ G + G * C/N0 * T for an aligned cell (flip handled): crude C/N0 readout.
    snr = max(zpk / plan.groups - 1.0, 1e-6)
    cn0 = 10.0 * np.log10(snr / t_coh)

    tp = int(tpos[di, mi])
    transition_ms = None
    if tp >= 0:
        # flip after piece t of group g: at the code epoch inside block (g*L + t)
        transition_ms = (tp + mi / N) * 1.0

    phase_chips = (CODE_CHIPS - mi / samples_per_chip) % CODE_CHIPS
    res = CoherentResult(
        k=k, convention=convention, z=zpk, threshold=thr, detected=zpk >= thr,
        doppler_hz=float(plan.dopplers[di]), code_phase_chips=float(phase_chips),
        cn0_dbhz=float(cn0), carrier_hz=channel_frequency(k), transition_ms=transition_ms,
        second_z=second, groups=plan.groups, group_ms=float(plan.group_ms),
        n_doppler=plan.n_doppler,
        extra={"sigma2": float(np.median(sigma2)), "row_sigma_max_over_median":
               float(sigma2.max() / np.median(sigma2))},
    )
    if return_grid:
        return res, z
    return res


def distinct_searches(channels, conventions) -> int:
    """Number of distinct channel searches: mirror k is the same search as direct -k."""
    keys = set()
    for conv in conventions:
        for k in channels:
            keys.add(k if conv == "direct" else -k)
    return len(keys)


def search_channels(x, fs, f_center, channels, conventions, plan, pfa=DEFAULT_PFA, want_grid=False):
    """Run every (convention, k). A mirror search at k is the direct search at -k with
    the Doppler axis reversed (conjugation commutes with the real decimation filter and
    the real code), so it is derived instead of recomputed whenever the direct search at
    -k is part of the request and the Doppler grid is symmetric.

    Returns ``(results, grids, n_searches)``; ``grids[(conv, k)]`` is the Z grid when
    ``want_grid``."""
    n_searches = distinct_searches(channels, conventions)
    symmetric = np.allclose(plan.dopplers, -plan.dopplers[::-1])
    done, grids, out = {}, {}, []
    xm = None
    for conv in conventions:
        for k in channels:
            if conv == "mirror" and symmetric and ("direct", -k) in done:
                rd, zd = done[("direct", -k)]
                r = CoherentResult(**{**rd.__dict__, "k": k, "convention": "mirror",
                                      "doppler_hz": -rd.doppler_hz, "carrier_hz": channel_frequency(k),
                                      "extra": dict(rd.extra)})
                z = zd[::-1] if zd is not None else None
            else:
                if conv == "mirror" and xm is None:
                    xm = np.conj(x)
                xc = xm if conv == "mirror" else x
                r, z = acquire_channel_coherent(xc, fs, k, f_center=f_center, plan=plan, convention=conv,
                                                pfa=pfa, n_searches=n_searches, return_grid=True)
            done[(conv, k)] = (r, z)
            out.append(r)
            if want_grid:
                grids[(conv, k)] = z
    return out, grids, n_searches


def acquire_coherent(
    iq: np.ndarray,
    fs: float,
    f_center: float = L1_BASE_HZ,
    channels: tuple[int, ...] = CHANNELS,
    conventions: tuple[str, ...] = ("direct",),
    doppler_range: tuple[float, float] = (-DEFAULT_DOPPLER_HZ, DEFAULT_DOPPLER_HZ),
    n_ms: int | None = None,
    coherent_ms: int | None = None,
    transition: bool | None = None,
    pfa: float = DEFAULT_PFA,
    excise: bool = False,
    excise_db: float = 15.0,
    coarse_step: float = DEFAULT_COARSE_STEP_HZ,
    fine_step: float | None = None,
    info: dict | None = None,
) -> list[CoherentResult]:
    """Search ``channels`` in each of ``conventions``. Sorted by margin, best first.

    The threshold covers the whole search at false-alarm probability ``pfa``:
    :func:`distinct_searches` channel searches (a mirror search at k is the direct
    search at -k, so both conventions over k = -7..+6 are 15 searches, not 28). ``excise`` runs
    :func:`excise_lines` first (recommended on live captures with CW spurs).
    ``info``, if given, receives the plan and excision details.
    """
    for c in conventions:
        if c not in ("direct", "mirror"):
            raise ValueError(f"unknown convention {c!r}")
    x = np.asarray(iq)
    x = (x - x.mean()).astype(np.complex64)
    exc = None
    if excise:
        x, exc = excise_lines(x, threshold_db=excise_db)
        exc["line_freqs_hz"] = exc.pop("line_freqs_norm") * fs
    plan = make_plan(fs, x.size, doppler_range=doppler_range, n_ms=n_ms, coherent_ms=coherent_ms,
                     transition=transition, coarse_step=coarse_step, fine_step=fine_step)
    out, _, n_searches = search_channels(x, fs, f_center, channels, conventions, plan, pfa)
    if info is not None:
        info["plan"] = plan
        info["excision"] = exc
        info["n_searches"] = n_searches
        info["pfa"] = pfa
    return sorted(out, key=lambda r: r.margin_db, reverse=True)


def acquire_file(path, conventions=("direct", "mirror"), doppler_hz: float = DEFAULT_DOPPLER_HZ,
                 fs: float | None = None, f_center: float | None = None, **kw):
    """Read a ``.iq`` capture (+ sidecar) and run :func:`acquire_coherent`.

    Returns ``(results, meta, info)``; ``info`` holds the plan, the excision summary
    and the magnitude-bit densities."""
    from . import capture_format as cf

    iq, meta = cf.read_capture(path)
    fs = fs or meta.fs
    f_center = f_center or meta.f_center
    info: dict = {"magnitude_density": cf.magnitude_bit_density(iq), "fs": fs, "f_center": f_center}
    res = acquire_coherent(iq, fs, f_center=f_center, conventions=tuple(conventions),
                           doppler_range=(-doppler_hz, doppler_hz), info=info, **kw)
    return res, meta, info


def format_report(results: list[CoherentResult], info: dict, top: int = 6) -> str:
    """Plain-text summary: plan, excision, the best ``top`` results, detections, and
    which convention the detections follow."""
    plan = info["plan"]
    lines = [
        f"  window {plan.n_blocks} ms = {plan.groups} x {plan.group_ms} ms coherent, flip search "
        f"{'on' if plan.transition else 'off'}, {plan.n_doppler} Doppler bins "
        f"({plan.coarse[0]:+.0f}..{plan.coarse[-1]:+.0f} Hz, fine step "
        f"{(plan.fine[1] - plan.fine[0]) if plan.fine.size > 1 else plan.coarse[1] - plan.coarse[0]:.1f} Hz), "
        f"{info['n_searches']} channel searches, threshold Z >= {results[0].threshold:.1f} "
        f"(P_FA {info.get('pfa', DEFAULT_PFA):g} over the whole search)"
    ]
    md = info.get("magnitude_density")
    if md is not None:
        lines.append(f"  magnitude-bit density I {md[0]:.3f} Q {md[1]:.3f}")
    exc = info.get("excision")
    if exc is not None:
        f = exc["line_freqs_hz"][:6]
        e = exc["line_excess_db"][:6]
        tops = ", ".join(f"{a / 1e6:+.4f} MHz ({b:.0f} dB)" for a, b in zip(f, e))
        lines.append(f"  excised {exc['n_lines_bins']} line bins ({exc['n_zeroed_bins']} zeroed), "
                     f"{100 * exc['removed_power_fraction']:.1f} % of the power; strongest: {tops}")
    for r in results[:top]:
        lines.append("    " + str(r))
    det = [r for r in results if r.detected]
    if det:
        # A detection at direct (k, f) and one at mirror (-k, -f) are the same signal
        # (conjugation maps one onto the other); list each physical signal once.
        signals: dict = {}
        for r in det:
            kd, fd = (r.k, r.doppler_hz) if r.convention == "direct" else (-r.k, -r.doppler_hz)
            key = next((q for q in signals if q[0] == kd and abs(q[1] - fd) <= 100.0), (kd, fd))
            signals.setdefault(key, []).append(r)
        for (kd, fd), rs in signals.items():
            best = max(rs, key=lambda r: r.margin_db)
            readings = []
            if -7 <= kd <= 6:
                readings.append(f"direct k={kd:+d} fd={fd:+.0f} Hz")
            if -7 <= -kd <= 6:
                readings.append(f"mirror k={-kd:+d} fd={-fd:+.0f} Hz")
            lines.append(f"  detected: {' = '.join(readings)}  (Z {best.z:.1f}, {best.margin_db:+.1f} dB, "
                         f"phase {best.code_phase_chips:.2f} chip)")
        lines.append("  (the direct and mirror readings of one signal cannot be told apart from the capture "
                     "alone; predicted k / Doppler decide: scripts/acquire_assisted.py)")
    else:
        lines.append("  detected: none")
    return "\n".join(lines)


__all__ = [
    "acquire_file",
    "search_channels",
    "distinct_searches",
    "format_report",
    "CoherentResult",
    "acquire_coherent",
    "acquire_channel_coherent",
    "excise_lines",
    "make_plan",
    "threshold",
    "pfa_of",
    "gamma_tail",
    "effective_cells",
]
