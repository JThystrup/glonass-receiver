"""Bit-exact test vectors for the correlator RTL (docs/reference/CORRELATOR_SPEC.md section 9).

Writes three files into ``--out`` (default ``<build-root>/gateware/correlator_vectors``, outside
the repository -- the sample file is a few MB and fully regenerable):

``samples.hex``
    One FW-7 nibble per line (``$readmemh``-ready), global sample index = line number.
``script.txt``
    What the testbench must do, one command per line::

        LOAD  <ch> <carr_phase> <carr_fcw> <code_chip> <code_frac> <code_fcw> <half_spacing> <dump_epochs> <start_sample>
        WRITE <ch> <after_record_seq> <reg> <value>

    All numbers hex. ``LOAD`` lines are applied before sample 0. A ``WRITE`` is
    applied as soon as record ``after_record_seq`` of that channel has been emitted
    (the firmware reaction to that dump), and so commits at the channel's next dump.
    ``reg`` is one of CARR_FCW, CODE_FCW, DUMP_EPOCHS, HALF_SPACING.
``expected.txt``
    :func:`glonass.correlator_model.records_to_text` output -- the testbench writes
    the same format and the check is ``diff expected.txt got.txt``.

Usage::

    python gateware/tools/gen_correlator_vectors.py [--out DIR] [--seconds 0.03] [--seed 1]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from glonass import correlator_model as cm  # noqa: E402
from glonass import devpaths  # noqa: E402
from glonass.constants import CODE_RATE_HZ, channel_frequency  # noqa: E402
from glonass.sim_capture import SimSatellite, synth_capture  # noqa: E402

FS = cm.FS_HZ
REGS = ("CARR_FCW", "CODE_FCW", "DUMP_EPOCHS", "HALF_SPACING")


def scenario(seconds: float, seed: int):
    """Capture + channel loads + shadow-write script exercising every corner:
    band edges, all LUT bins, E/L across the 510 -> 0 wrap, multi-epoch dumps,
    the code-FCW clamp, a wide and a narrow correlator, and a late start."""
    sats = [
        SimSatellite(k=-7, cn0_dbhz=55.0, doppler_hz=1234.5, tx_time_s=0.40 + 0.00031),
        SimSatellite(k=5, cn0_dbhz=55.0, doppler_hz=-2750.0, tx_time_s=1.10 + 0.00077),
    ]
    cap = synth_capture(sats, seconds, FS, seed=seed)
    s0, s1 = cap.satellites

    def phys(sat, dphase=0.0, **kw):
        rate = CODE_RATE_HZ * sat.rate_scale
        return cm.ChannelConfig.from_physical(
            channel_frequency(sat.k) - 1602e6 + sat.doppler_hz, rate,
            float(sat.code_phase_chips(kw.get("start_sample", 0) / FS)) + dphase, **kw)

    loads = [
        phys(s0),  # 0: on-signal, 1 ms dumps
        phys(s1, dphase=0.2, el_spacing_chips=0.1),  # 1: narrow correlator, offset
        phys(s0, dphase=-0.4, el_spacing_chips=1.5, dump_epochs=3),  # 2: wide, 3 ms
        cm.ChannelConfig(carr_fcw=cm.carrier_fcw(-3.9375e6 - 5000.0), code_fcw=cm.CODE_FCW_MIN,
                         code_chip=510, code_frac=0xFFFF0000, carr_phase=0x0FFFFFFF,
                         half_spacing=cm.half_spacing_word(0.5), dump_epochs=1),  # 3: slowest code
        phys(s1, start_sample=12345, dump_epochs=2),  # 4: late start
    ]
    writes = [
        (0, 2, "CARR_FCW", cm.carrier_fcw(channel_frequency(s0.k) - 1602e6 + s0.doppler_hz + 37.0)),
        (0, 2, "CODE_FCW", cm.code_fcw(CODE_RATE_HZ * s0.rate_scale + 3.0)),
        (1, 1, "CODE_FCW", 1000),  # below minimum -> clamped at commit
        (1, 4, "CODE_FCW", cm.code_fcw(CODE_RATE_HZ * s1.rate_scale)),
        (2, 0, "DUMP_EPOCHS", 1),
        (2, 3, "HALF_SPACING", cm.half_spacing_word(0.5)),
        (3, 0, "DUMP_EPOCHS", 99),  # clamped to 10
        (4, 1, "CARR_FCW", cm.carrier_fcw(3.375e6 + 4999.0)),
    ]
    return cap.nibbles, loads, writes


def run_script(nibbles, loads, writes) -> list[list[cm.EpochRecord]]:
    """Run the model one period at a time so each WRITE lands right after its record."""
    nib = np.asarray(nibbles, dtype=np.uint8)
    out: list[list[cm.EpochRecord]] = []
    for ch_i, cfg in enumerate(loads):
        ch = cm.Channel(cfg)
        pos = cfg.start_sample
        recs: list[cm.EpochRecord] = []
        mine = [w for w in writes if w[0] == ch_i]
        while True:
            need = ch.samples_to_dump()
            if pos + need > nib.size:
                i, q = cm.nibbles_to_iq(nib[pos:])
                ch.process(i, q, pos)  # partial period: no record
                break
            i, q = cm.nibbles_to_iq(nib[pos:pos + need])
            (r,) = ch.process(i, q, pos)
            pos += need
            recs.append(r)
            for _, after, reg, val in mine:
                if after == r.seq:
                    getattr(ch, "write_" + reg.lower())(val)
        out.append(recs)
    return out


def script_text(loads, writes) -> str:
    lines = []
    for i, c in enumerate(loads):
        lines.append(
            f"LOAD {i:x} {c.carr_phase:08x} {c.carr_fcw:08x} {c.code_chip:03x} {c.code_frac:08x} "
            f"{c.code_fcw:08x} {c.half_spacing:08x} {c.dump_epochs:x} {c.start_sample:08x}")
    for ch, after, reg, val in writes:
        assert reg in REGS
        lines.append(f"WRITE {ch:x} {after:04x} {reg} {val & 0xFFFFFFFF:08x}")
    return "\n".join(lines) + "\n"


def generate(out: Path, seconds: float = 0.03, seed: int = 1) -> dict[str, Path]:
    nib, loads, writes = scenario(seconds, seed)
    recs = run_script(nib, loads, writes)
    out.mkdir(parents=True, exist_ok=True)
    paths = {"samples": out / "samples.hex", "script": out / "script.txt",
             "expected": out / "expected.txt"}
    paths["samples"].write_text("\n".join(f"{v:x}" for v in nib) + "\n", encoding="ascii")
    paths["script"].write_text(script_text(loads, writes), encoding="ascii")
    paths["expected"].write_text(cm.records_to_text(recs), encoding="ascii")
    return paths


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=devpaths.build("gateware", "correlator_vectors"))
    ap.add_argument("--seconds", type=float, default=0.03)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)
    paths = generate(a.out, a.seconds, a.seed)
    for k, p in paths.items():
        print(f"{k:9s} {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
