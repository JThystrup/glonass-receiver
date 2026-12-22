# gateware/tools

Generators for the gateware. They make files the Verilog or the build needs from the Python models and the hardware design, so the
numbers exist in one place only. Each one that writes a committed file has `--check`, which a test runs.

Run them from the repository root with the repo venv (`.venv/Scripts/python`; `.venv/bin/python` on Linux).

| Script | Writes | Source of the values | Check |
|---|---|---|---|
| `gen_max2769b_rom.py` | `gateware/rtl/max2769b_regs.vh`: the RF chip's eight register words and frames | `glonass/max2769b.py` | `--check`; `tests/test_max2769b_rom.py` |
| `gen_carrier_lpf.py` | `gateware/boards/carrier.lpf`: the carrier's pin constraints | `hardware/lib/carrier_pin_allocation.json` and Lattice's pinout table | `--check`; `tests/test_carrier_lpf.py` |
| `gen_code_vector.py` | `gateware/sim/glonass_code_vector.hex`: the 511-chip ranging code | `glonass/code.py` | `--check`; `tests/test_glonass_code_vector.py` |
| `gen_correlator_vectors.py` | samples, a command script and expected records for the correlator, into `--out` (default under the build root) | `glonass/correlator_model.py` | used by `tests/test_correlator_model.py` |

```bash
.venv/Scripts/python gateware/tools/gen_max2769b_rom.py            # rewrite the file
.venv/Scripts/python gateware/tools/gen_max2769b_rom.py --check    # exit 1 if it is stale
```

Real output of the three `--check` runs (`<repo>` stands for the checkout's path):

```text
<repo>\gateware\rtl\max2769b_regs.vh: up to date
OK      <repo>\gateware\sim\glonass_code_vector.hex (511 chips)
OK: <repo>\gateware\boards\carrier.lpf is up to date
```

## Notes

* **Generated files are never edited by hand.** The next regeneration throws the edit away, and the test fails until the file matches again.
* `gen_max2769b_rom.py` and `gen_carrier_lpf.py` write deterministic output: sorted, no timestamps, LF line endings on every platform, so the byte comparison is
  meaningful on Windows too.
* Two more generated files come from `glonass/frontend_sim.py` (`sim_frontend_tables.vh`, `sim_frontend_trig.vh`) and one from
  `gateware/sim/corr/gen_corr_code_rom.py` (`corr_code_rom.vh`); see [gateware/rtl/README.md](../rtl/README.md).

## See also

* [Simulate the gateware](../../docs/fpga/simulation.md)
* [gateware/boards/README.md](../boards/README.md), [gateware/sim/README.md](../sim/README.md)
