# firmware/lib/meas: measurement formation (satellite time at the fix epoch)

The receiver-side specification in `glonass/scenario.py` (steps 2-4) says how a tracked
channel's 1 ms epoch records become the satellite clock time `t_sv(N)` at the common
measurement sample `N`, which `pvt_solve` turns into a pseudorange. `glonass/observables.py`
is the Python reference; this directory is the C99 port for the VexRiscv.

| File | Contents |
|---|---|
| `meas_fit.h` | derivation of the integer form, the API, the units |
| `meas_fit.c` | `meas_fit_reset` / `meas_fit_push` (per record, int64 only) / `meas_fit_solve` (per fix, doubles), `meas_anchor_from_tk`, `meas_anchor_from_coarse` |

**Per record (hot):** `meas_fit_push(fit, j, EPOCH_SAMPLE, CODE_FRAC)` with `j` the channel's
running dump index. It accumulates the straight-line fit of `q_j = t_sv[j] - n_j / fs` in
2^-16 chip units (4.5 mm), so that a 1000-dump block never leaves int64. 404 B of rv32im -Os
code, about 100 instructions, no libgcc calls.

**Per fix (slow):** `meas_fit_solve(fit, N, j_a, T_a, fs, &out)` evaluates the fit at `N` and
adds the anchor: `T_a` is the satellite time of the code epoch of dump `j_a` (the first data
symbol of a decoded string: `tk + 2 (m - 1)` through `meas_anchor_from_tk`, or the coarse-clock
resolution `meas_anchor_from_coarse` when no string 1 has been seen). `out.t_sv_s` goes into
`pvt_obs_t.transmit_time_s`; `out.rms_m` is the fit residual (0.9-2.6 m at 40-46 dB-Hz with a
1 Hz DLL).

**Verification:** `tests/test_e2e_c_chain.py` -- the resolvers against
`observables.resolve_anchor`, the fit against `numpy.polyfit` on synthetic records (2 cm), and
the whole chain (acquisition, tracking, nav decode, this fit, PVT, NMEA) against the Python
reference chain on a real-ephemeris scenario: per-satellite transmit times within 0.05 m,
position within 0.1 m. How the firmware uses it: [receiver flow](../../../docs/firmware/receiver-flow.md).
