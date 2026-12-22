"""Bit-exact test vectors for corr_top.v / corr_engine.v (gateware/rtl).

Drives glonass/correlator_model.py (the golden model) over a synthetic 2-bit capture and
writes into ``--out``:

``samples.hex``   one FW-7 nibble per line (streamed by the testbench with $fscanf)
``script.txt``    what the testbench does, one command per line, all numbers hex::

    LOAD    <ch> <carr_phase> <carr_fcw> <code_chip> <code_frac> <code_fcw> <half_spacing> <dump_epochs> <start_sample>
    WRITE   <ch> <after_seq> <reg> <value>          reg: CARR_FCW CODE_FCW DUMP_EPOCHS HALF_SPACING
    RELOAD  <ch> <after_seq> <carr_phase> ... <start_sample>   (a LOAD issued after record after_seq)
    DISABLE <ch> <after_seq>
    SNAP    <G>                                      request a snapshot before feeding sample G

  LOAD lines are applied before sample 0. WRITE / RELOAD / DISABLE are the firmware's
  reaction to record ``after_seq`` of that channel: issued once, as soon as that record
  has been read from the mailbox (a WRITE is SH word + COMMIT_REQ, so it commits at the
  next dump; a RELOAD restarts seq at 0, so each line fires only the first time). SNAP is
  a write to the SNAP register while the next sample to be accepted is G.
``expected.txt``  records_to_text() of every record (``ch w0..w15``), sorted
``snap_expected.txt``  one line per (snapshot, channel): ``G ch j0 j1 j2 j3`` (corr_top
                  snapshot words; j0 valid bit 31, epoch_cnt[15:12], chip[8:0]; j3 = seq)
``meta.txt``      ``n_samples n_channels``

Usage::

    python gateware/sim/corr/gen_corr_vectors.py --out DIR [--seconds 2.0] [--seed 1] [--max-ch 10]

Scenario (default 9 channels spread over all three engines, incl. slots of engine 2):
band edges and negative carrier FCW, all 16 LUT bins, E/L across the 510 -> 0 wrap,
d = 0.1 / 0.5 / 1.5 chip, 1 / 2 / 3 / 10-epoch dumps, the code-FCW clamp at LOAD and at
commit, the dump_epochs clamp, the fastest legal code (epoch = 512 samples, stresses the
record FIFO/drain), a late start_sample, mid-run frequency-word commits, a mid-run
RELOAD, a DISABLE, and two measurement snapshots.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from glonass import correlator_model as cm  # noqa: E402
from glonass.constants import CODE_RATE_HZ, channel_frequency  # noqa: E402
from glonass.sim_capture import SimSatellite, synth_capture  # noqa: E402

FS = cm.FS_HZ
REGS = ("CARR_FCW", "CODE_FCW", "DUMP_EPOCHS", "HALF_SPACING")
SNAP_MARGIN = 6000  # samples: no RELOAD/DISABLE reaction may fall this close to a snapshot


def scenario(seconds: float, seed: int):
    n_total = int(round(seconds * FS))
    sats = [
        SimSatellite(k=-7, cn0_dbhz=55.0, doppler_hz=1234.5, tx_time_s=0.40 + 0.00031),
        SimSatellite(k=5, cn0_dbhz=55.0, doppler_hz=-2750.0, tx_time_s=1.10 + 0.00077),
        SimSatellite(k=0, cn0_dbhz=48.0, doppler_hz=410.0, tx_time_s=0.73 + 0.00012),
    ]
    cap = synth_capture(sats, seconds, FS, seed=seed)
    s0, s1, s2 = cap.satellites

    def phys(sat, dphase=0.0, **kw):
        rate = CODE_RATE_HZ * sat.rate_scale
        return cm.ChannelConfig.from_physical(
            channel_frequency(sat.k) - 1602e6 + sat.doppler_hz, rate,
            float(sat.code_phase_chips(kw.get("start_sample", 0) / FS)) + dphase, **kw)

    loads = {
        0: phys(s0),                                                    # on-signal, 1 ms dumps
        1: phys(s1, dphase=0.2, el_spacing_chips=0.1),                  # narrow correlator, offset
        2: phys(s0, dphase=-0.4, el_spacing_chips=1.5, dump_epochs=3),  # wide, 3 ms
        3: cm.ChannelConfig(carr_fcw=cm.carrier_fcw(-3.9375e6 - 5000.0), code_fcw=1234,  # clamped at LOAD
                            code_chip=510, code_frac=0xFFFF0000, carr_phase=0x0FFFFFFF,
                            half_spacing=cm.half_spacing_word(0.5), dump_epochs=1),
        4: phys(s1, start_sample=12345, dump_epochs=2),                 # late start, 2 ms
        5: phys(s2, dump_epochs=10),                                    # 10 ms coherent
        6: cm.ChannelConfig(carr_fcw=cm.carrier_fcw(3.375e6 + 4999.0), code_fcw=0xFFFFFFFF,  # fastest code
                            code_chip=17, code_frac=0x12345678, carr_phase=0xDEADBEEF,
                            half_spacing=0x20000000, dump_epochs=1),
        10: phys(s2, dphase=0.5, start_sample=777),                     # engine 2, slot 0
        14: cm.ChannelConfig(carr_fcw=cm.carrier_fcw(-1.0e6), code_fcw=cm.code_fcw(CODE_RATE_HZ * 1.5),
                             code_chip=300, code_frac=0x80000000, carr_phase=0x40000000,
                             half_spacing=cm.half_spacing_word(0.9), dump_epochs=4),  # engine 2, slot 4
    }
    n_ms = seconds * 1000.0
    writes = [
        (0, 2, "CARR_FCW", cm.carrier_fcw(channel_frequency(s0.k) - 1602e6 + s0.doppler_hz + 37.0)),
        (0, 2, "CODE_FCW", cm.code_fcw(CODE_RATE_HZ * s0.rate_scale + 3.0)),
        (1, 1, "CODE_FCW", 1000),  # below minimum -> clamped at commit
        (1, 4, "CODE_FCW", cm.code_fcw(CODE_RATE_HZ * s1.rate_scale)),
        (2, 0, "DUMP_EPOCHS", 1),
        (2, 3, "HALF_SPACING", cm.half_spacing_word(0.5)),
        (3, 0, "DUMP_EPOCHS", 99),  # clamped to 10
        (4, 1, "CARR_FCW", cm.carrier_fcw(3.375e6 + 4999.0)),
        (5, 1, "DUMP_EPOCHS", 0),   # clamped to 1
        (5, 3, "DUMP_EPOCHS", 10),
        (6, 5, "CODE_FCW", 0xFFFFFFF0),
        (6, 5, "HALF_SPACING", 0xFFFFFFFF),
        (14, 2, "CARR_FCW", cm.carrier_fcw(-1.0e6 + 250.0)),
        (14, 2, "CODE_FCW", cm.code_fcw(CODE_RATE_HZ * 1.5 + 100.0)),
        (14, 2, "DUMP_EPOCHS", 2),
        (14, 2, "HALF_SPACING", cm.half_spacing_word(0.3)),
    ]
    # periodic re-steers on the on-signal channels (like a tracking loop would do)
    for j in range(1, int(n_ms) // 4):
        seq = 4 * j
        writes.append((0, seq, "CARR_FCW", cm.carrier_fcw(channel_frequency(s0.k) - 1602e6 + s0.doppler_hz
                                                          + 37.0 * (-1) ** j)))
        writes.append((10, seq, "CODE_FCW", cm.code_fcw(CODE_RATE_HZ * s2.rate_scale + 0.5 * (j % 3))))
    # RELOAD channel 3 after its 5th record (start 2000 samples after that record's epoch)
    reloads = [(3, 5, 2000, phys(s0, dphase=0.1, el_spacing_chips=0.5, dump_epochs=1))]
    disables = [(6, int(min(0.6 * n_ms, 40)))]  # channel 6 dumps every 512 samples; stop it early
    snaps = [int(0.35 * n_total), int(0.8 * n_total)]
    return cap.nibbles, loads, writes, reloads, disables, snaps


def run_script(nibbles, loads, writes, reloads, disables, snaps):
    """Run the model one period at a time so each firmware reaction lands right after its
    record, and capture the NCO state at each snapshot index G + 1."""
    nib = np.asarray(nibbles, dtype=np.uint8)
    n = nib.size
    out: dict[int, list[cm.EpochRecord]] = {}
    snap_out: dict[int, dict[int, tuple]] = {g: {} for g in snaps}
    for ch_i, cfg in loads.items():
        ch = cm.Channel(cfg)
        start = cfg.start_sample
        pos = start
        recs: list[cm.EpochRecord] = []
        # every scripted reaction fires once (a RELOAD restarts seq at 0, so "after seq n"
        # would otherwise match again); the testbench does the same
        my_w = [list(w) for w in writes if w[0] == ch_i]
        my_r = [list(r) for r in reloads if r[0] == ch_i]
        my_d = [list(d) for d in disables if d[0] == ch_i]
        todo_snaps = sorted(snaps)
        while todo_snaps or (ch.enabled and pos < n):
            if not ch.enabled:
                for g in todo_snaps:
                    snap_out[g][ch_i] = (0, 0, 0, 0, 0)
                break
            need = ch.samples_to_dump()
            end = pos + need
            g_snap = todo_snaps[0] if todo_snaps else None
            if g_snap is not None and g_snap + 1 <= pos:
                # snapshot index already passed (channel loaded/started later): state at G+1
                snap_out[g_snap][ch_i] = (0, 0, 0, 0, 0) if start > g_snap else \
                    (1, ch.code_chip, ch.U // cm.CODE_PERIOD_UNITS, ch.code_frac, ch.carr_phase, ch.seq)
                todo_snaps.pop(0)
                continue
            if g_snap is not None and g_snap + 1 < end:
                end = g_snap + 1
            if end > n:
                i, q = cm.nibbles_to_iq(nib[pos:n])
                ch.process(i, q, pos)  # partial period, no record
                pos = n
                for g in todo_snaps:
                    snap_out[g][ch_i] = (0, 0, 0, 0, 0)  # unreachable by construction
                break
            i, q = cm.nibbles_to_iq(nib[pos:end])
            r = ch.process(i, q, pos)
            pos = end
            if r:
                (r,) = r
                recs.append(r)
                for w in my_w:
                    if w[1] == r.seq:
                        getattr(ch, "write_" + w[2].lower())(w[3])
                        w[1] = -1
                for rl in my_r:
                    if rl[1] == r.seq:
                        for g in snaps:
                            assert abs(r.epoch_sample - g) > SNAP_MARGIN, "reload too close to a snapshot"
                        newcfg = rl[3]
                        assert newcfg.start_sample > r.epoch_sample + 500, "reload start must be in the future"
                        ch.load(newcfg)
                        start = newcfg.start_sample
                        pos = max(pos, start)
                        rl[1] = -1
                for d in my_d:
                    if d[1] == r.seq:
                        for g in snaps:
                            assert abs(r.epoch_sample - g) > SNAP_MARGIN, "disable too close to a snapshot"
                        ch.disable()
                        d[1] = -1
            if g_snap is not None and pos == g_snap + 1:
                started = start <= g_snap
                snap_out[g_snap][ch_i] = (1, ch.code_chip, ch.U // cm.CODE_PERIOD_UNITS,
                                          ch.code_frac, ch.carr_phase, ch.seq) if started else (0, 0, 0, 0, 0)
                todo_snaps.pop(0)
        out[ch_i] = recs
    return out, snap_out


def load_line(kind: str, ch: int, c: cm.ChannelConfig, after: int | None = None) -> str:
    mid = "" if after is None else f" {after:04x}"
    return (f"{kind} {ch:x}{mid} {c.carr_phase:08x} {c.carr_fcw:08x} {c.code_chip:03x} {c.code_frac:08x} "
            f"{c.code_fcw & 0xFFFFFFFF:08x} {c.half_spacing:08x} {c.dump_epochs:x} {c.start_sample:08x}")


# --max-ch 10 (a 2-engine correlator, the SoC builds): the two engine-2 channels move to free
# engine-1 slots; the channels are independent, so every record is unchanged but its number
CH_REMAP_10 = {10: 7, 14: 8}


def remap_channels(max_ch: int, loads, writes, reloads, disables):
    if max_ch >= 15:
        return loads, writes, reloads, disables
    m = {c: CH_REMAP_10.get(c, c) for c in loads}
    assert len(set(m.values())) == len(m) and max(m.values()) < max_ch, (m, max_ch)
    loads = {m[c]: cfg for c, cfg in loads.items()}
    writes = [(m[c], *rest) for c, *rest in writes]
    reloads = [(m[c], *rest) for c, *rest in reloads]
    disables = [(m[c], *rest) for c, *rest in disables]
    return loads, writes, reloads, disables


def generate(out: Path, seconds: float = 2.0, seed: int = 1, max_ch: int = 15) -> dict[str, Path]:
    nib, loads, writes, reloads, disables, snaps = scenario(seconds, seed)
    loads, writes, reloads, disables = remap_channels(max_ch, loads, writes, reloads, disables)
    # first pass: absolute start_sample for RELOADs needs the trigger record's epoch_sample
    recs0, _ = run_script(nib, loads, writes, [], disables, snaps)
    reloads_abs = []
    for ch_i, after, off, newcfg in reloads:
        trig = [r for r in recs0[ch_i] if r.seq == after]
        if trig:
            newcfg = cm.ChannelConfig(**{**newcfg.__dict__, "start_sample": trig[0].epoch_sample + off})
            reloads_abs.append((ch_i, after, off, newcfg))
    recs, snap_out = run_script(nib, loads, writes, reloads_abs, disables, snaps)

    out.mkdir(parents=True, exist_ok=True)
    paths = {k: out / f for k, f in (("samples", "samples.hex"), ("script", "script.txt"),
                                     ("expected", "expected.txt"), ("snap", "snap_expected.txt"),
                                     ("meta", "meta.txt"))}
    with paths["samples"].open("w", encoding="ascii", newline="\n") as f:
        chunk = 1 << 20
        for a in range(0, nib.size, chunk):
            f.write("\n".join(f"{v:x}" for v in nib[a:a + chunk].tolist()) + "\n")
    lines = [load_line("LOAD", ch, c) for ch, c in loads.items()]
    for ch, after, reg, val in writes:
        assert reg in REGS
        lines.append(f"WRITE {ch:x} {after:04x} {reg} {val & 0xFFFFFFFF:08x}")
    for ch, after, _off, c in reloads_abs:
        lines.append(load_line("RELOAD", ch, c, after))
    for ch, after in disables:
        lines.append(f"DISABLE {ch:x} {after:04x}")
    for g in snaps:
        lines.append(f"SNAP {g:08x}")
    paths["script"].write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")
    exp = []
    for ch, rs in sorted(recs.items()):
        for r in rs:
            exp.append(f"{ch:02d} " + " ".join(f"{w:08x}" for w in r.to_words()))
    paths["expected"].write_text("\n".join(sorted(exp)) + ("\n" if exp else ""), encoding="ascii", newline="\n")
    sl = []
    for g in snaps:
        for ch in sorted(loads):
            v = snap_out[g].get(ch, (0, 0, 0, 0, 0))
            if v[0]:
                _, chip, epc, frac, ph, seq = v
                j0 = (1 << 31) | ((epc & 0xF) << 12) | (chip & 0x1FF)
                sl.append(f"{g:08x} {ch:02d} {j0:08x} {frac:08x} {ph:08x} {seq & 0xFFFF:08x}")
            else:
                sl.append(f"{g:08x} {ch:02d} 00000000 -------- -------- --------")
    paths["snap"].write_text("\n".join(sl) + "\n", encoding="ascii", newline="\n")
    paths["meta"].write_text(f"{nib.size} {len(loads)}\n", encoding="ascii", newline="\n")
    return paths


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--max-ch", type=int, default=15,
                    help="correlator channels (15 = 3 engines; 10 = 2 engines: channels 10/14 -> 7/8)")
    a = ap.parse_args(argv)
    for k, p in generate(a.out, a.seconds, a.seed, a.max_ch).items():
        print(f"{k:9s} {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
