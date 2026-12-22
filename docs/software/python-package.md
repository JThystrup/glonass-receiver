# The Python package

`glonass/` is a complete GLONASS receiver written in Python. It is slow, but it is easy to read and it is the definition of correct behaviour: the FPGA logic and the C firmware are tested against it.

## What it is for

A receiver has many parts that must agree exactly: the code generator, the correlator, the tracking loops, the message decoder, the position solver. The project writes each one three times:

1. in Python, for clarity, with floating point where that is natural;
2. in Verilog, for the correlators and the signal generator that run in the FPGA;
3. in C, for the firmware: on the soft CPU in the FPGA and, for the position solver and its filter, on the carrier's STM32.

The Python version comes first and is the reference. When the Verilog or the C disagrees with it, the Verilog or the C is wrong. The tests compare them sample for sample (RTL) or word for word (integer C). Where the C uses floating point it is compared within a stated tolerance.

The package also does real work for the host tools: it decodes the serial protocol, builds the test scenarios, reads broadcast ephemerides, and re-solves positions from a receiver log.

> **Note:** The package never opens a serial port. The modules that describe boards and links (`boards`, `max2769b`, `host_proto`, `mcu_link`, `status_led`) hold constants and codecs, and the code that talks to the receiver lives in [the scripts](tools.md). One module does reach hardware: `jtag` drives a SEGGER J-Link through SEGGER's own library, with `ecp5_jtag` on top, for `carrier_load.py --backend segger`.

## Install

You need Python 3.11 or newer, and no hardware: everything on this page runs on a PC. From the repository root:

```bash
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[dev]"
```

On Linux or a Raspberry Pi use `.venv/bin/python`. The [software overview](README.md) explains what the install pulls in.

Without the editable install you can still run code from the repository root with `PYTHONPATH=.`. The tests and nearly all scripts add the repository root to the path themselves.

## The modules in brief

| Job | Modules |
|---|---|
| The signal and its message | `constants`, `code`, `navmsg`, `ephemeris`, `almanac`, `rinex_nav` |
| Making test signals | `simulate`, `sim_capture`, `capture_format`, `frontend_sim`, `frontend_fast`, `scenario` |
| The receiver chain | `acquire`, `acquire_coherent`, `acquire_fw_model`, `correlator_model`, `track`, `observables`, `pvt`, `nav_kf` |
| Boards, builds and links | `boards`, `soc_build`, `devpaths`, `max2769b`, `host_proto`, `mcu_link`, `flash_update`, `status_led`, `jtag`, `ecp5_jtag` |

[glonass/README.md](../../glonass/README.md) lists every module by file name, with what it is the reference for.

## Example 1: find satellites in a simulated signal

You'll need nothing but the install. This builds 10 ms of signal containing three satellites, then searches all 14 frequency channels. GLONASS satellites share one code and differ by carrier frequency, so the search is over channels `k` (see the [glossary](../glossary.md)), not over satellite numbers.

Save this as `acquire_example.py` in the repository root:

```python
from glonass.simulate import Satellite, simulate
from glonass.acquire import acquire

FS = 10e6                                    # complex samples per second
sky = [
    Satellite(k=-4, cn0_dbhz=45.0, doppler_hz=1200.0, code_phase_chips=100.0),
    Satellite(k=0,  cn0_dbhz=42.0, doppler_hz=-2300.0, code_phase_chips=300.5),
    Satellite(k=5,  cn0_dbhz=40.0, doppler_hz=3100.0, code_phase_chips=55.25),
]
iq = simulate(sky, duration_s=0.010, fs=FS, seed=1)      # 10 ms of signal plus noise
print(f"{iq.size} samples, {iq.dtype}")

for r in acquire(iq, FS)[:5]:                            # all 14 channels, strongest first
    print(r)
```

Run it:

```bash
.venv/Scripts/python acquire_example.py
```

You should see:

```
100000 samples, complex128
ACQ k=-4  f=1599.7500 MHz  metric= 7.94  fd= +1000.0 Hz  phase=  99.90 chip  C/N0= 43.7 dB-Hz
ACQ k=+0  f=1602.0000 MHz  metric= 4.58  fd= -2500.0 Hz  phase= 300.47 chip  C/N0= 41.2 dB-Hz
ACQ k=+5  f=1604.8125 MHz  metric= 3.26  fd= +3000.0 Hz  phase=  55.19 chip  C/N0= 39.2 dB-Hz
  . k=-7  f=1598.0625 MHz  metric= 1.20  fd= -4500.0 Hz  phase= 104.75 chip  C/N0= 33.2 dB-Hz
  . k=-1  f=1601.4375 MHz  metric= 1.11  fd= -4000.0 Hz  phase=  81.76 chip  C/N0= 33.5 dB-Hz
```

It finishes in a few seconds on a PC.

### What's happening

* The three satellites are found, and nothing else is. A line that starts with `ACQ` is a detection, a line that starts with `.` is not.
* `metric` is the height of the strongest peak divided by the second strongest. The default threshold is 2.5, so the three detections pass (3.26 to 7.94) and the noise channels shown (1.11 and 1.20) do not.
* `fd` is the Doppler shift of the carrier. The search steps in 500 Hz, so `+1000.0` stands for a true `+1200` and `-2500.0` for `-2300`.
* `phase` is where the 511-chip code starts, in chips. It matches the 100.0, 300.5 and 55.25 you put in to within a fraction of a chip.
* `C/N0` is the estimated signal strength in dB-Hz. It reads within 1.3 dB of the 45, 42 and 40 dB-Hz you simulated.

## Example 2: solve a position from real broadcast orbits

This is the other end of the chain. It takes real GLONASS ephemerides from a public file (shipped in `tests/data/`), computes what a receiver at Wettzell, Germany, would measure, adds 3 m of noise to each range, and solves for the position and the receiver clock error.

Save this as `pvt_example.py` in the repository root:

```python
import datetime as dt
import math

import numpy as np

from glonass.pvt import geodetic_to_ecef, solve_pvt, synthesize_observations
from glonass.rinex_nav import read_glonass_nav

_, ephemerides = read_glonass_nav("tests/data/glonass_brdc_2026263_1815_all.rnx")
truth = geodetic_to_ecef(math.radians(49.1442), math.radians(12.8789), 666.0)   # Wettzell
t_rx = 77100.0                                   # 21:25 Moscow time, in seconds of the GLONASS day
date = dt.date(2026, 9, 20)

epoch = synthesize_observations(ephemerides, truth, t_rx, rx_clock_bias_s=1.0e-3, date=date,
                                pseudorange_noise_m=3.0, rng=np.random.default_rng(1))
sol = solve_pvt(epoch.observations, ephemerides, epoch.receiver_time_s, date=date)

print(f"{len(epoch.observations)} satellites in view, {sol.n_used} used, {sol.iterations} iterations")
print(f"position error {np.linalg.norm(sol.ecef_m - truth):.2f} m, HDOP {sol.hdop:.2f}, VDOP {sol.vdop:.2f}")
print(f"receiver clock bias {sol.clock_bias_s * 1e3:.3f} ms (true 1.000 ms)")
for slot, why in sol.excluded.items():
    print(f"excluded R{slot:02d}: {why}")
```

Run it:

```bash
.venv/Scripts/python pvt_example.py
```

You should see:

```
10 satellites in view, 9 used, 8 iterations
position error 2.81 m, HDOP 0.84, VDOP 1.63
receiver clock bias 1.000 ms (true 1.000 ms)
excluded R12: below elevation mask
```

### What's happening

* The synthesiser works out, for each satellite, how long the signal takes to arrive. It includes the Earth's rotation during the flight, the satellite clock and the troposphere. Satellite R12 is 3.8 degrees above the horizon, so the solver's default 10 degree elevation mask leaves it out.
* The solver finds the position and the clock error that fit nine ranges at once, by weighted least squares. It converges in 8 iterations.
* The 2.81 m position error comes from the 3 m of noise per range, scaled by the geometry (HDOP 0.84 is good). With no noise the same call recovers the position to under a millimetre.
* The clock error is recovered because it is a fourth unknown next to x, y and z. Every satellite sees the same error.

This is the behaviour the C solver in `firmware/lib/nav/pvt.c` has to reproduce, and `tests/test_fw_pvt.py` checks that it does.

## What is checked against what

| Python reference | Compared with | Test |
|---|---|---|
| `code.py` | the code generator in Verilog | `tests/test_glonass_code_vector.py`, testbench `tb_glonass_code` |
| `correlator_model.py` | `gateware/rtl/corr_top.v`, bit-exact | `tests/test_corr_rtl.py`, the `corr_bitexact` step of `run_all.sh` |
| `frontend_sim.py` | `gateware/rtl/sim_frontend.v`, bit-exact | `tests/test_frontend_sim.py`, the `vfe_bitexact` step of `run_all.sh` |
| `acquire_fw_model.py` | `firmware/lib/acq`, word for word | `tests/test_fw_acq.py` |
| `track.py` | `firmware/lib/track` | `tests/test_fw_track.py` |
| `navmsg.py` | `firmware/lib/nav/navmsg.c` | `tests/test_fw_nav.py` |
| `ephemeris.py`, `pvt.py` | `firmware/lib/nav/ephemeris.c`, `pvt.c` | `tests/test_fw_pvt.py`, `tests/test_fw_time_solve.py` |
| `nav_kf.py` | `firmware/lib/nav/nav_kf.c`, epoch by epoch | `tests/test_fw_nav_kf.py` |
| `observables.py` | `firmware/lib/meas` | `tests/test_e2e_c_chain.py` |
| `max2769b.py` | `gateware/rtl/max2769b_regs.vh` | `tests/test_max2769b_rom.py` |
| `host_proto.py` | `firmware/gnss/proto.h`: every constant of the serial protocol | `tests/test_host_proto.py` |
| `mcu_link.py` | the carrier's SPI link, in Verilog and in the STM32 firmware | `tests/test_mculink_gateware.py`, `tests/test_stm32_link.py` |
| `flash_update.py` | `firmware/gnss/update.c` (the firmware's host build and the RISC-V image on the SoC model) | `tests/test_carrier_update.py` |

The [testing overview](../testing/README.md) explains the layers.

## If it doesn't work

| You see | Cause | Fix |
|---|---|---|
| `ModuleNotFoundError: No module named 'glonass'` | The package is not installed and the script is not in the repository root | Run `pip install -e ".[dev]"`, or run from the repository root with `PYTHONPATH=.` |
| `ModuleNotFoundError: No module named 'scipy'` | The install was skipped or failed | Install with the command above; `acquire` needs scipy |
| `FileNotFoundError: tests/data/...` in example 2 | The script runs from another directory | Run it from the repository root |

## Next

* [Host tools](tools.md): the scripts that use this package with real hardware
* [How the project is tested](../testing/README.md)
* [How it works](../how-it-works.md): the signal path the modules model

Full detail: [CORRELATOR_SPEC.md](../reference/CORRELATOR_SPEC.md) (the correlator model), [ACQUISITION_DESIGN.md](../reference/ACQUISITION_DESIGN.md) (the firmware acquisition), [SCENARIO_E2E.md](../reference/SCENARIO_E2E.md) (scenarios and the end-to-end proof).

Source of truth: `glonass/*.py` (module docstrings and signatures), `glonass/acquire.py` (threshold 2.5), `glonass/pvt.py` (elevation mask, `synthesize_observations`, `solve_pvt`), `tests/` for the comparison table. Both examples were run on the repository's own files and the output above is what they printed.
