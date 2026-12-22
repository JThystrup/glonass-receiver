# Harness scenarios and the end-to-end proof in software

How a simulated sky is built from real satellite orbits, and how the whole receiver is proven on it in software, from
generated samples to a position fix.

Everything here runs without hardware. It is the specification for
the end-to-end gate on the FPGA (virtual front end replaying a scenario, the receiver
firmware producing a fix). That gate is **Not yet tested**: the first carrier board has run on real
satellites only, never with a scenario in its flash.

## What was built

| Piece | Where | Role |
|---|---|---|
| Scenario builder | `glonass/scenario.py` | Real IGS ephemeris -> truth functions, generator register schedule, ICD nav symbols, binary `GLSC` file, JSON truth. Module docstring holds the **receiver-side time-recovery / pseudorange specification** for the C port. |
| Receiver observables | `glonass/observables.py` | Reference implementation of that specification: Hamming-verified strings -> anchor -> satellite time at every 1 ms dump -> `Observation`s for `glonass.pvt`. |
| Fast generator | `glonass/frontend_fast.py` | Bit-exact subclass of `frontend_sim.FrontendSim` (asserted): packed-byte noise LFSR and a leaner channel segment. ~4.5x faster; same nibbles. |
| Proof | `tests/test_scenario_e2e.py` | Acquisition -> tracking (integer correlator model) -> nav decode -> observables -> PVT against the scenario truth. |
| Reference files | `<build-root>/host_tests/scenarios/` | `wtzr_cold_start.glsc` (+ `.truth.json`, first 0.1 s of nibbles as `.iq`), `wtzr_default6.glsc` (+ truth). Regenerate with `python -m glonass.scenario tests/data/glonass_brdc_2026263_1815_all.rnx OUT.glsc [--t0 --duration --max-channels --seed --nibbles]`. |

## The scenario

Wettzell (49.1442 N, 12.8789 E, 666 m), 2026-09-20, receiver sample 0 at 21:09:50 MT
(GLONASS s-of-day 76190, cold-start case) or 21:10:00.8 (default case). Broadcast
ephemerides with tb = 21:15 MT from `tests/data/glonass_brdc_2026263_1815_all.rnx`
(IGS BRDC, provenance in `tests/data/README.md`). Nine healthy satellites above 10 deg:

| ch | slot | k | el | az | C/N0 |
|---|---|---|---|---|---|
| 0 | R10 | -7 | 63.4 | 49 | 45.9 |
| 1 | R11 | 0 | 46.0 | 299 | 44.2 |
| 2 | R20 | +2 | 40.7 | 111 | 43.5 |
| 3 | R01 | +1 | 35.6 | 282 | 42.8 |
| 4 | R19 | +3 | 30.6 | 42 | 42.1 |
| 5 | R08 | +6 | 20.4 | 226 | 40.5 |
| 6 | R09 | -2 | 20.1 | 88 | 40.4 |
| 7 | R02 | -4 | 18.7 | 336 | 40.2 |
| 8 | R21 | +4 | 17.0 | 154 | 39.9 |

C/N0 model `37 + 10 sin(el)` dB-Hz. Receiver TCXO +0.42 ppm (one clock for LO and
sampler: -673 Hz apparent Doppler at 1602 MHz plus the matching code-rate error),
coarse clock (RTC) +0.37 s. Modelled: light time with Earth rotation, Saastamoinen
troposphere, satellite clock (tau_n, gamma_n), string-quantised ephemeris (the truth is
propagated from the ephemeris exactly as the receiver decodes it). Not modelled:
ionosphere (no L1OF broadcast model; PVT does not correct it), multipath, front-end
filtering. Register schedule at 10 Hz with the scheduler's error feedback: generated
code/carrier phase within 5e-6 chip / 8e-6 cycle of the truth over the run.

## Receiver chain under test

1. 20 ms snapshot at t = 20 ms -> `glonass.acquire.acquire` over all 14 FDMA channels,
   +-6 kHz, 1 ms coherent x 20 non-coherent. Gate: the detected set of k equals the
   simulated set (no misses, no false alarms). Measured C/N0 within 3 dB of truth.
2. Hand-off: code phase propagated with the acquired Doppler to the first sample after
   the snapshot (the hardware cannot rewind), `ChannelTracker(mode="int")` = the
   bit-exact correlator model, default `TrackConfig` (PLL 15/25 Hz, FLL 10 Hz, DLL
   1/5 Hz, E-L 0.5 chip). Streamed: the generator produces 0.5 s blocks, the trackers
   consume them, a rolling buffer keeps ~65 k samples behind the slowest channel.
3. `glonass.track.NavDecoder`: symbol sync, time marks, Manchester bits ->
   `glonass.navmsg.decode_tx_bits` (Hamming) -> `glonass.navmsg.NavDecoder` (strings
   1-5 -> ephemeris, slot, date).
4. `glonass.observables`: anchor on the latest valid string, satellite time at every
   dump (`T_a + (j - j_a) ms + phi_j / 511000`), straight-line fit over the last 1 s,
   `Observation(transmit_time_s=...)`, receiver time = the coarse clock at the epoch.
5. `glonass.pvt.solve_pvt` (elevation weighting, 10 deg mask, troposphere on).

## Results (this PC, Python 3.13)

Default tier (`test_e2e_default`, 6 satellites, 6.0 s, stored ephemerides, coarse
clock resolves the 30 s string ambiguity):

* acquisition: 6/6, no false detections; C/N0 estimates 37.9..43.5 dB-Hz (truth
  40.5..45.9, the 2-bit + LUT loss is ~0.7 + 0.3 dB)
* every channel locked, 3 time marks, strings m = 2 and 3 complete and Hamming-clean
* per-satellite transmit-time error at the epoch: |err| <= 2.6 m (1 s fit), 3.9 m
  single dump; fit RMS 0.7..1.8 m
* fix at t = 6.0 s: ENU error (+0.49, -2.47, +4.86) m, horizontal 2.5 m, vertical
  4.9 m, PDOP 3.08; clock bias error +12 ns; velocity 0.09 m/s; clock drift
  4.196e-7 vs truth 4.200e-7
* runtime 41 s (generation 27 s, tracking 14 s, acquisition 0.6 s)

Cold-start tier (`test_e2e_cold_start`, `@pytest.mark.slow`, 9 satellites simulated,
6 tracked (strongest), 32 s; the frame starts 10 s into the run):

* acquisition: 9/9 (C/N0 37.7..43.3 dB-Hz estimated), no false detections
* strings 1-5 of every tracked satellite Hamming-clean and in hand at 18.07 s
  (TTFF-equivalent); decoded ephemerides bit-identical to the transmitted ones, slot
  from string 4, date 2026-09-20 from N_T/N_4, absolute time anchors from tk
* per-satellite transmit-time error: |err| <= 3.1 m (1 s fit), fit RMS 0.9..2.5 m
* fix at t = 32.0 s: ENU error (+0.53, +4.47, +1.59) m, horizontal 4.5 m, vertical
  1.6 m, PDOP 3.01; clock bias error +2.6 ns; velocity 0.05 m/s; clock drift 4.197e-7
  vs truth 4.200e-7
* runtime 298 s (generation 214 s for 9 channels, tracking 82 s for 6)

Asserted: acquisition set, ephemeris identity, slot/date, absolute anchors, TTFF
< 22 s, horizontal < 10 m, vertical < 15 m, clock < 1 us, velocity < 1 m/s, clock
drift within 5e-9 of truth.

## Notes for the hardware gate and the C port

* The firmware replays a `GLSC` file: records into the 16-deep record FIFO in
  `apply_at` order before sample `apply_at - 16`, symbols 16 at a time into the
  two-word symbol FIFO >= 64 samples ahead of each boundary (`frontend_sim` header).
  The Python generator with the same file must produce the same nibbles as the RTL;
  `wtzr_cold_start.iq` holds the first 0.1 s for a direct compare.
* The pass criterion for hardware is the same as here: horizontal < 10 m, vertical
  < 15 m, receiver clock within 1 us of the truth JSON, using the receiver's own NMEA
  output (MSL height needs the geoid separation added).
* Per-ms tracking path budget: the measurement formation is a running linear fit of
  `q_j = t_sv[j] - n_j / fs` -- two accumulators per channel; nothing in it needs
  doubles until the 1 Hz epoch.

## The same scenario through the firmware's C modules

`tests/test_e2e_c_chain.py` (driver `firmware/host_tests/e2e_chain.py`) runs a 12 s
cold-start variant of this scenario (t0 = 76198.2, 6 satellites, seed in the test) through the
C code that runs on the VexRiscv, host-compiled and called through ctypes: `firmware/lib/acq`
(4 capture-buffer snapshots = 12 blocks), `firmware/lib/track` on the integer correlator model,
`firmware/lib/nav` (strings 1-5 -> ephemeris, PVT, NMEA) and `firmware/lib/meas`
(the step 3-4 fit of this specification, integer per record, doubles per fix). It is graded
against the truth here and against the Python chain of this document: identical decoded
ephemerides, transmit times within 0.05 m, positions within 0.1 m. Results and the hardware
integration steps that follow are in the firmware pages ([firmware/README.md](../firmware/README.md)).
