# Test fixtures

Small text fixtures only (never raw IQ).

## glonass_brdc_2026263_trim.rnx

GLONASS broadcast ephemerides, RINEX 3.04, used by `tests/test_rinex_nav.py`,
`tests/test_ephemeris.py` and `tests/test_navmsg.py`.

| | |
|---|---|
| Source | IGS merged multi-GNSS broadcast navigation file `BRDC00IGS_R_20262630000_01D_MN.rnx.gz` (2026-09-20, DOY 263) |
| URL | https://igs.bkg.bund.de/root_ftp/IGS/BRDC/2026/263/BRDC00IGS_R_20262630000_01D_MN.rnx.gz (anonymous HTTPS, BKG IGS data centre) |
| Retrieved | 2026-09-29 |
| Source MD5 | `1cb9a6347d6897b7df430b4eb574484b` (.gz), `27ebf7aab3b041da147f275e1ff4ad57` (uncompressed) |
| Content | Slots R01 (k=+1), R02 (k=-4), R14 (k=-7), R17 (k=+4); epochs 2026-09-20 18:15 .. 23:45 UTC, 12 records each (48 total) |
| Why this window | It spans the GLONASS-day boundary (00:00 Moscow time = 21:00 UTC), so tb wraps from 84600 s to 900 s inside the fixture |
| Fixture MD5 | `1767e6cbfaf4071b30eda14eb3214922` (LF line endings) |

Records are copied verbatim; the header was reduced to the version line, provenance
comments, the `GLUT` time-system correction and `LEAP SECONDS`. Regenerate with

    python scripts/make_rinex_nav_fixture.py BRDC00IGS_R_20262630000_01D_MN.rnx tests/data/glonass_brdc_2026263_trim.rnx

IGS data are openly available for any use; cite "IGS broadcast ephemeris, BKG data centre".

### Propagation statistics (glonass.ephemeris.sat_state, RK4, 60 s step)

Each record is propagated with ICD 5.1 A.3.1.2 and compared with the next broadcast
record of the same satellite (30 min later):

| data set | pairs | +30 min position error, median / p95 / max | 15-min midpoint (fwd vs bwd), median / p95 / max |
|---|---|---|---|
| this fixture | 44 | 1.80 / 3.04 / 4.14 m | 0.94 / 1.55 / 2.64 m |
| whole source file (all healthy GLONASS, 24 h) | 1088 | 2.01 / 3.56 / 8.03 m | 0.86 / 1.59 / 7.30 m |

Velocity at +30 min: median 2 mm/s, max 5 mm/s. Clock (-tau_n + gamma_n dt) vs next record: max 11 ns.
Regression tolerances in the tests: +30 min max 10 m / median 4 m; midpoint max 5 m / median 2 m.

## glonass_brdc_2026263_1815_all.rnx

All-slot GLONASS snapshot from the same IGS source file, used by `tests/test_pvt.py`
(the 4-satellite fixture above has no least-squares redundancy).

| | |
|---|---|
| Source | `BRDC00IGS_R_20262630000_01D_MN.rnx` (same file and MD5s as above) |
| Content | every `R` record with epoch 2026-09-20 18:15 or 18:45 UTC: 25 slots x 2 = 50 records (R26, R27 unhealthy) |
| Why | at 18:25 UTC, 10 healthy satellites are above the horizon at Wettzell (49.1442 N, 12.8789 E) |
| Fixture MD5 | `92580193434a03eca40073b5c15cf90d` (LF line endings) |

Regenerate with

    python scripts/make_pvt_nav_fixture.py BRDC00IGS_R_20262630000_01D_MN.rnx tests/data/glonass_brdc_2026263_1815_all.rnx

## pvt_vectors.json

Reference vectors for the C port of `glonass/pvt.py`: complete solver inputs (the
ephemerides actually used, observations, receiver time, date, `PVTConfig`) and the
expected outputs or error status, 7 cases (Easter Island 4-satellite fixes either
side of GLONASS midnight; Wettzell all-satellite fixes with seeded noise, Doppler and
a moving receiver; transmit-time observations with an IFB vector; three error cases).
Built only from the two RINEX fixtures and seeded RNGs, so it regenerates
bit-for-bit (MD5 `c87bc8d3afb0ef4c3f3e49bf4725ee8f`):

    python scripts/make_pvt_vectors.py

`tests/test_pvt.py::test_reference_vectors_reproduce` re-solves every case.

## uart_handoff.nmea

20 s of the receiver's NMEA stream around the acquisition-to-tracking hand-off, used by
`tests/test_uart_baud.py` to replay the busiest burst of debug sentences through a model of the
firmware's UART transmit ring at 115,200 baud.

| | |
|---|---|
| Source | a run of the receiver firmware on an earlier development board, playing the simulated scenario `a6_wtzr_gate` of `scripts/make_scenarios.py`: the position in it is the simulated one, Wettzell |
| Content | 292 sentences, 13.8 kB on the wire, with the host's times 21:46:09 to 21:46:28 UTC: the hand-off at 21:46:16.9 (6 `$PGLNS,H`, 21 `$PGLNS,D`: 2.2 kB in about 120 ms), then 4 s of D sentences and the first fix epochs |
| Fixture MD5 | `801450f2e7aa132d95ff56d6fc4da8b1` (LF line endings) |

Each line is `<host UTC ISO time><TAB><sentence>`, as recorded; the first line is a comment.
