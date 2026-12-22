#!/usr/bin/env python
"""Grade the receiver's acquisition -> tracking hand-off against the scenario truth.

    python scripts/handoff_truth.py <uart log> [--scenario a6_wtzr_gate] [--json out.json] [--records]

The harness firmware (GNSS_DEBUG_NMEA, firmware/gnss/nmea_out.h) prints, from its main loop:

  $PGLNS,A,<ms>,<k>,<det>,<doppler_fine_hz>,<code_phase_q16 hex>,<ref_sample hex>,<ptm_q8>,<cn0 x10>
  $PGLNS,H,<ms>,<ch>,<k>,<start_sample hex>,<now hex>,<code_chip>,<code_frac hex>,<carr_fcw hex>,<ref hex>
  $PGLNS,D,<ch>,<seq>,<epoch_sample hex>,<code_frac hex>,<pi>,<pq>,<|E|>,<|L|>,<carr_fcw hex>,<state>

This tool rebuilds the scenario exactly (scripts/make_scenarios.build: same RINEX, spec and seed; the
GLSC bytes must match the file's CRC) and evaluates, in the firmware's conventions, each satellite's
received code phase (chips mod 511 at a hub sample index n: ChannelTruth.code_chips(n / fs), what the
acquisition's absolute-grid phase and the correlator's code_chip/code_frac count) and carrier Doppler
(d carrier_cycles / dt - k * 562.5 kHz, in Hz of the nominal 19.2 MHz sample clock, as the carrier FCW
counts it).  Reported:

  A  per detection: code-phase error (chips) and Doppler error (Hz) at ref_sample;
  H  per (re)start: Doppler error of the loaded carrier FCW; the code-phase error of the LOAD words
     at start_sample (what the firmware meant) and at `now` (the counter read right after the LOAD
     strobe: when now > start_sample the correlator starts at the first sample it sees, ~now, with the
     phases meant for start_sample); the hand-off age (start - ref) and the part of the code error the
     acquisition Doppler error alone causes over that age;
  D  (--records) per sampled record: replica code-phase error at EPOCH_SAMPLE, Doppler error, prompt.

Code-phase errors are wrapped to [-255.5, 255.5) chips.  The DLL pull-in holds about +-1 chip (the
early-late spacing), the FLL about +-250 Hz.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

FS = 19.2e6
CHIPS = 511
F_STEP = 562.5e3

_RE = re.compile(r"\$PGLNS,([AHD]),([^*]*)\*([0-9A-Fa-f]{2})")


def wrap_chips(x: float) -> float:
    return (x + CHIPS / 2) % CHIPS - CHIPS / 2


def s32(v: int) -> int:
    return v - (1 << 32) if v & 0x80000000 else v


def parse_log(path: Path) -> list[tuple[float, str, list[str]]]:
    """(host time or line number, type, fields) of every checksum-valid A/H/D sentence."""
    out = []
    for i, raw in enumerate(Path(path).read_text(encoding="ascii", errors="replace").splitlines()):
        m = _RE.search(raw)
        if not m:
            continue
        body = raw[m.start() + 1:m.end() - 3]
        cs = 0
        for ch in body:
            cs ^= ord(ch)
        if cs != int(m.group(3), 16):
            continue
        head = raw[:m.start()].strip()
        try:
            t = float(head) if head else float(i)
        except ValueError:
            t = float(i)
        out.append((t, m.group(1), m.group(2).split(",")))
    return out


class Truth:
    """Per-k truth functions of a scenario, in the firmware's conventions."""

    def __init__(self, name: str | None, glsc_path: Path | None = None, scn=None, glsc: bytes | None = None):
        """`name`: a scenario of scripts/make_scenarios.py, rebuilt here; or pass `scn` (+ its `glsc`
        bytes) for a scenario already built (tests)."""
        if scn is None:
            import make_scenarios as MS

            scn, glsc = MS.build(MS.SCENARIOS[name])
        self.scn = scn
        glsc = glsc or b""
        self.crc = f"{zlib.crc32(glsc) & 0xFFFFFFFF:08x}"
        self.crc_ok = None
        if glsc_path is not None and Path(glsc_path).exists():
            self.crc_ok = zlib.crc32(Path(glsc_path).read_bytes()) & 0xFFFFFFFF == int(self.crc, 16)
        self.by_k = {}
        for s in self.scn.satellites:
            self.by_k[s.k] = (s, self.scn.truths[s.ch])

    def has(self, k: int) -> bool:
        return k in self.by_k

    def code_phase(self, k: int, n: float) -> float:
        _s, tr = self.by_k[k]
        return tr.code_chips(n / FS) % CHIPS

    def doppler(self, k: int, n: float) -> float:
        _s, tr = self.by_k[k]
        t, h = n / FS, 1e-3
        return (tr.carrier_cycles(t + h) - tr.carrier_cycles(t - h)) / (2 * h) - k * F_STEP

    def code_rate(self, k: int, n: float) -> float:
        _s, tr = self.by_k[k]
        t, h = n / FS, 1e-3
        return (tr.code_chips(t + h) - tr.code_chips(t - h)) / (2 * h)

    def cn0(self, k: int) -> float:
        return float(self.by_k[k][0].cn0_dbhz)

    def slot(self, k: int) -> int:
        return int(self.by_k[k][0].slot)


def unwrap32(v: int, near: int) -> int:
    """64-bit sample index from its low 32 bits, nearest to `near`."""
    base = near & ~0xFFFFFFFF
    cands = [base - (1 << 32) + v, base + v, base + (1 << 32) + v]
    return min(cands, key=lambda c: abs(c - near))


def carr_fcw_doppler(fcw: int, k: int) -> float:
    return s32(fcw) * FS / 2**32 - k * F_STEP


def analyse(events, truth: Truth, records: bool = False, log=print) -> dict:
    res = {"acq": [], "handoff": [], "records": [], "scenario_crc": truth.crc, "scenario_crc_ok": truth.crc_ok}
    acq_by_ref: dict[tuple[int, int], dict] = {}
    last_n = 0
    for t, typ, f in events:
        try:
            if typ == "A":
                ms, k, det, dop, cp, ref = int(f[0]), int(f[1]), int(f[2]), int(f[3]), int(f[4], 16), int(f[5], 16)
                ptm, cn0 = int(f[6]), int(f[7])
                ref64 = unwrap32(ref, last_n)
                last_n = ref64
                row = {"t": t, "ms": ms, "k": k, "det": det, "doppler_hz": dop, "code_phase": cp / 65536.0,
                       "ref_sample": ref64, "ptm_q8": ptm, "cn0_x10": cn0}
                if truth.has(k):
                    row["true_code_phase"] = truth.code_phase(k, ref64)
                    row["true_doppler_hz"] = truth.doppler(k, ref64)
                    row["code_err_chips"] = wrap_chips(row["code_phase"] - row["true_code_phase"])
                    row["doppler_err_hz"] = dop - row["true_doppler_hz"]
                    row["true_cn0"] = truth.cn0(k)
                res["acq"].append(row)
                acq_by_ref[(k, ref & 0xFFFFFFFF)] = row
            elif typ == "H":
                ms, ch, k = int(f[0]), int(f[1]), int(f[2])
                start, now, chip, frac, cfcw, ref = (int(f[3], 16), int(f[4], 16), int(f[5]), int(f[6], 16),
                                                      int(f[7], 16), int(f[8], 16))
                start64 = unwrap32(start, last_n)
                now64 = unwrap32(now, start64)
                ref64 = unwrap32(ref, start64)
                last_n = max(last_n, now64)
                phase = chip + frac / 2**32
                row = {"t": t, "ms": ms, "ch": ch, "k": k, "start_sample": start64, "now_after_load": now64,
                       "late_samples": now64 - start64, "late_ms": (now64 - start64) / 19200.0,
                       "ref_sample": ref64, "age_s": (start64 - ref64) / FS, "code_phase_loaded": phase,
                       "doppler_loaded_hz": carr_fcw_doppler(cfcw, k)}
                if truth.has(k):
                    row["doppler_err_hz"] = row["doppler_loaded_hz"] - truth.doppler(k, start64)
                    row["code_err_at_start_chips"] = wrap_chips(phase - truth.code_phase(k, start64))
                    eff = max(now64, start64)
                    row["code_err_at_actual_start_chips"] = wrap_chips(phase - truth.code_phase(k, eff))
                    a = acq_by_ref.get((k, ref))
                    if a is not None and "doppler_err_hz" in a:
                        # code drift from the acquisition Doppler error alone over the hand-off age
                        f_k = 1602e6 + k * F_STEP
                        row["acq_doppler_err_hz"] = a["doppler_err_hz"]
                        row["acq_code_err_chips"] = a["code_err_chips"]
                        row["drift_from_doppler_err_chips"] = a["doppler_err_hz"] * CHIPS * 1000 / f_k * row["age_s"]
                res["handoff"].append(row)
            elif typ == "D" and records:
                ch, seq, ep, frac, pi, pq, e, l, cfcw, st = (int(f[0]), int(f[1]), int(f[2], 16), int(f[3], 16),
                                                            int(f[4]), int(f[5]), int(f[6]), int(f[7]),
                                                            int(f[8], 16), f[9])
                ep64 = unwrap32(ep, last_n)
                k = None
                for h in reversed(res["handoff"]):
                    if h["ch"] == ch:
                        k = h["k"]
                        break
                row = {"t": t, "ch": ch, "k": k, "seq": seq, "epoch_sample": ep64, "code_phase": frac / 2**32,
                       "pi": pi, "pq": pq, "e": e, "l": l, "state": st}
                if k is not None and truth.has(k):
                    row["code_err_chips"] = wrap_chips(frac / 2**32 - truth.code_phase(k, ep64))
                    row["doppler_err_hz"] = carr_fcw_doppler(cfcw, k) - truth.doppler(k, ep64)
                res["records"].append(row)
        except (ValueError, IndexError):
            continue
    return res


def report(res: dict, log=print) -> None:
    log(f"scenario rebuild crc32 {res['scenario_crc']} "
        f"({'matches the GLSC file' if res['scenario_crc_ok'] else 'NOT CHECKED' if res['scenario_crc_ok'] is None else 'DOES NOT MATCH the GLSC file'})")
    log("\nacquisition (per searched k; errors vs truth at ref_sample):")
    log("     ms    k det  dop_hz  err_hz  code_ch  err_ch   ptm   cn0  true_cn0")
    for a in res["acq"]:
        if "code_err_chips" in a:
            log(f"  {a['ms']:6d} {a['k']:+3d} {a['det']:3d} {a['doppler_hz']:7d} {a['doppler_err_hz']:+7.0f} "
                f"{a['code_phase']:8.3f} {a['code_err_chips']:+7.3f} {a['ptm_q8'] / 256:5.2f} {a['cn0_x10'] / 10:5.1f} "
                f"{a['true_cn0']:5.1f}")
        else:
            log(f"  {a['ms']:6d} {a['k']:+3d} {a['det']:3d} {a['doppler_hz']:7d}    (no satellite on this k)  "
                f"ptm {a['ptm_q8'] / 256:5.2f}")
    log("\nhand-offs (LOAD words vs truth):")
    log("     ms ch   k  age_s late_ms dop_err_hz code_err@start code_err@actual acq_dop_err drift(dop_err)")
    for h in res["handoff"]:
        if "code_err_at_start_chips" not in h:
            log(f"  {h['ms']:6d} {h['ch']:2d} {h['k']:+3d}  (no satellite on this k)")
            continue
        extra = ""
        if "drift_from_doppler_err_chips" in h:
            extra = f" {h['acq_doppler_err_hz']:+10.0f} {h['drift_from_doppler_err_chips']:+10.2f}"
        log(f"  {h['ms']:6d} {h['ch']:2d} {h['k']:+3d} {h['age_s']:6.2f} {h['late_ms']:+7.2f} {h['doppler_err_hz']:+10.0f} "
            f"{h['code_err_at_start_chips']:+14.3f} {h['code_err_at_actual_start_chips']:+15.3f}{extra}")
    if res["records"]:
        log("\nsampled records (replica vs truth):")
        log("   ch   k   seq state code_err_ch dop_err_hz      pi      pq")
        for r in res["records"]:
            if "code_err_chips" in r:
                log(f"  {r['ch']:3d} {r['k']:+3d} {r['seq']:5d}     {r['state']} {r['code_err_chips']:+11.3f} "
                    f"{r['doppler_err_hz']:+10.1f} {r['pi']:7d} {r['pq']:7d}")


def main(argv=None) -> int:
    from glonass import devpaths

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", type=Path)
    ap.add_argument("--scenario", default="a6_wtzr_gate")
    ap.add_argument("--glsc", type=Path, default=None, help="GLSC file to check the rebuild against "
                    "(default <build-root>/scenarios/<scenario>.glsc)")
    ap.add_argument("--records", action="store_true", help="also grade the $PGLNS,D record samples")
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    glsc = a.glsc or devpaths.build("scenarios") / f"{a.scenario}.glsc"
    truth = Truth(a.scenario, glsc)
    res = analyse(parse_log(a.log), truth, records=a.records)
    report(res)
    if a.json:
        a.json.write_text(json.dumps(res, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
