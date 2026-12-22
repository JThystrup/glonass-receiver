"""Generate bit-exact test vectors for tb_sim_frontend.v from glonass.frontend_sim.

Scenario (deterministic, seed-controlled): 12 channels, noise on with non-default
seeds and threshold, >= 200 000 samples.
  * ch 0-5  : realistic GLONASS channels (k = -7..-2, Doppler, code Doppler, RF/CRR
              non-zero on some), amplitudes from 45 dB-Hz up to near full scale so the
              signal path decides many output bits.
  * ch 6-11 : "fast code" channels (0.20..0.45 chip/sample) so every channel crosses
              many code epochs and 10-epoch symbol boundaries inside the run -- this
              is what exercises the symbol FIFOs, prefetch and the epoch counters.
  * initial records: aligned (FREQ/CRATE load with PHASE/CODE) and unaligned
    (FREQ/CRATE load at a later tick);
  * ~45 mid-stream records with random masks: FREQ with RF != 0, CRATE with CRR != 0,
    PHASE jumps, CODE reloads (Ci/Cf/E/sym), AMP changes incl. disable/enable;
  * symbol FIFOs fed during the run one symbol at a time just after each boundary;
    ch 10 is starved for a while then resumed, ch 11 gets only 3 symbols (underflow
    hold path, expected sticky UNDERFLOW mask reported to the testbench).

Outputs (in --out): stim.hex (96-bit lines {when[31:0], addr[31:0], data[31:0]}),
exp.hex (one nibble per line), meta.txt ("nstim nsamp ufl_mask_hex").
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO))

from glonass import devpaths  # noqa: E402  (build root + toolchain locations, env-overridable)
from glonass import frontend_sim as fsim  # noqa: E402
from glonass.frontend_sim import Record  # noqa: E402

A_CTRL, A_THRESH, A_SEED_I, A_SEED_Q = 0x00, 0x03, 0x04, 0x05
A_REC_PUSH, A_SYM_PUSH = 0x08, 0x0A

SEED_I, SEED_Q, THRESH = 0xC0FFEE11, 0x5EED5EED, 2_500_000


def build(nsamp: int, seed: int):
    rng = np.random.default_rng(seed)
    n_ch = 12
    init: list[Record] = []
    for c in range(n_ch):
        k = c - 7
        if c < 6:
            dop = float(rng.uniform(-4500, 4500))
            cn0 = [80.0, 45.0, 70.0, 76.0, 55.0, 85.0][c]
            rec = fsim.static_channel_record(c, 0, k, dop, float(rng.uniform(0, 511)),
                                             float(rng.uniform(0, 1)), cn0, epoch=c % 10,
                                             sym=int(rng.integers(0, 2)))
            if c in (1, 3):
                rec.RF = int(rng.integers(-3000, 3000))
                rec.CRR = int(rng.integers(-2_000_000, 2_000_000))
        else:
            rate = 0.20 + 0.05 * (c - 6)  # chips / sample
            rec = fsim.static_channel_record(c, 0, k, float(rng.uniform(-3000, 3000)),
                                             float(rng.uniform(0, 511)), float(rng.uniform(0, 1)),
                                             78.0, epoch=int(rng.integers(0, 10)),
                                             sym=int(rng.integers(0, 2)))
            rec.CR = int(rate * (1 << fsim.CR_BITS))
            rec.A = int(rng.integers(20000, 65536))
        rec.A = min(rec.A, 65535)
        rec.apply_at = 64 * (c + 1) + c + (5 if c in (2, 7) else 0)  # 2 and 7: slow part lands later
        init.append(rec)

    mid: list[Record] = []
    n = 3000
    last_comp = init[-1].completion()
    masks = [fsim.M_FREQ, fsim.M_CRATE, fsim.M_PHASE, fsim.M_CODE, fsim.M_AMP,
             fsim.M_FREQ | fsim.M_CRATE, fsim.M_ALL, fsim.M_PHASE | fsim.M_AMP]
    while n < nsamp - 8000:
        c = int(rng.integers(0, n_ch))
        mask = masks[int(rng.integers(0, len(masks)))]
        N = max(n + int(rng.integers(0, 3000)), last_comp + fsim.REC_MIN_GAP)
        r = Record(apply_at=N, ch=c, mask=mask)
        r.P = int(rng.integers(0, 1 << 32))
        r.Ci = int(rng.integers(0, 511))
        r.Cf = int(rng.integers(0, 1 << 36))
        r.E = int(rng.integers(0, 10))
        r.sym = int(rng.integers(0, 2))
        r.A = int(rng.integers(0, 65536))
        r.en = int(rng.random() < 0.85)
        r.F = fsim.freq_word((c - 7) * 562500.0 + float(rng.uniform(-5000, 5000)))
        r.RF = int(rng.integers(-(1 << 23), 1 << 23)) if rng.random() < 0.3 else int(rng.integers(-5000, 5000))
        rate = 0.0266 if c < 6 else 0.20 + 0.05 * (c - 6)
        r.CR = int(rate * (1 + float(rng.uniform(-3e-6, 3e-6))) * (1 << fsim.CR_BITS))
        r.CRR = int(rng.integers(-(1 << 23), 1 << 23))
        mid.append(r)
        last_comp = r.completion()
        n = N + 4000
    return init, mid


def sym_word(ch: int, bits) -> int:
    """SYM_PUSH data: {ch[27:24], count-1[19:16], symbols[15:0] (bit 0 first)}."""
    v = 0
    for i, b in enumerate(bits):
        v |= (int(b) & 1) << i
    return (ch << 24) | ((len(bits) - 1) << 16) | v


def run_model(init, mid, sym_plan, nsamp):
    sim = fsim.FrontendSim(n_ch=12, seed_i=SEED_I, seed_q=SEED_Q, thresh=THRESH)
    for r in init + mid:
        sim.push_record(r)
    for c, pushes in sym_plan.items():
        for at, word in pushes:
            sim.push_symbols(c, word, at_sample=at)
    out = sim.run(nsamp)
    return sim, out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(devpaths.build("gateware", "vfe", "vectors")))
    ap.add_argument("--nsamp", type=int, default=240_000)
    ap.add_argument("--seed", type=int, default=2026)
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(a.seed + 1)
    init, mid = build(a.nsamp, a.seed)

    # pass 1: every symbol available from t = 0 -> boundary samples per channel
    big = {c: [(0, int(b)) for b in rng.integers(0, 2, 400)] for c in range(12)}
    sim1, _ = run_model(init, mid, {c: [(0, [b for _, b in v])] for c, v in big.items()}, a.nsamp)
    # pass 2 plan: the hardware FIFO holds two words of 1..16 symbols. Push two words
    # at t = 0, then the next word 300 samples after the boundary that exhausts a word.
    # ch 10 skips refills for a while (underflow, then recovers); ch 11 gets 2 short
    # words only (underflow hold for the rest of the run).
    plan: dict[int, list[tuple[int, list[int]]]] = {}
    for c in range(12):
        bits = [b for _, b in big[c]]
        lens = [int(v) for v in rng.integers(1, 7, 200)] if c != 11 else [1, 2]
        words, pos = [], 0
        for n_ in lens:
            words.append(bits[pos:pos + n_])
            pos += n_
        pushes = [(0, words[0]), (0, words[1])]
        if c != 11:
            q = [len(words[0]), len(words[1])]   # symbols left per queued word
            pend = None                           # (at, word index) not yet landed
            wi = 2
            for b in sim1.boundaries[c]:
                if pend is not None and pend[0] + fsim.SYM_GUARD <= b:
                    q.append(len(words[pend[1]]))
                    pend = None
                if q:
                    q[0] -= 1
                    if q[0] == 0:
                        q.pop(0)
                if pend is None and len(q) < 2 and wi < len(words):
                    if c == 10 and 3 <= wi < 12:
                        wi += 1                   # starve: skip this refill
                        continue
                    at = b + 300
                    nxt = [bb for bb in sim1.boundaries[c] if bb > b]
                    if nxt and nxt[0] - at < fsim.SYM_GUARD + 8:
                        continue                  # too close to the next boundary; retry after it
                    if at < a.nsamp:
                        pushes.append((at, words[wi]))
                        pend = (at, wi)
                        wi += 1
        plan[c] = pushes
    sim, exp = run_model(init, mid, plan, a.nsamp)
    ufl = sum(1 << c for c in range(12) if sim.underflow[c])

    # stimulus
    stim: list[tuple[int, int, int]] = []
    stim += [(0, A_SEED_I, SEED_I), (0, A_SEED_Q, SEED_Q), (0, A_THRESH, THRESH), (0, A_CTRL, 1 << 31)]
    for r in init:
        stim += [(0, A_REC_PUSH, w) for w in r.to_words()]
    for c in range(12):
        stim += [(0, A_SYM_PUSH, sym_word(c, w)) for at, w in plan[c] if at == 0]
    stim.append((0, A_CTRL, 0b11))  # RUN | NOISE_EN
    later: list[tuple[int, int, int, int]] = []
    for i, r in enumerate(mid):
        for j, w in enumerate(r.to_words()):
            later.append((max(1, r.apply_at - 3000), 0, i * 16 + j, w))
    for c in range(12):
        for at, w in plan[c]:
            if at > 0:
                later.append((at, 1, c, sym_word(c, w)))
    later.sort(key=lambda t: (t[0], t[1], t[2]))
    for when, kind, _, w in later:
        stim.append((when, A_REC_PUSH if kind == 0 else A_SYM_PUSH, w))

    with open(out / "stim.hex", "w") as fh:
        for when, addr, data in stim:
            fh.write(f"{when:08x}{addr:08x}{data:08x}\n")
    with open(out / "exp.hex", "w") as fh:
        fh.write("\n".join(f"{v:x}" for v in exp.tolist()) + "\n")
    (out / "meta.txt").write_text(f"{len(stim)} {a.nsamp} {ufl:x}\n", newline="\n")
    nb = sum(len(b) for b in sim.boundaries)
    print(f"gen_vectors: {len(stim)} bus writes, {a.nsamp} samples, {len(init)}+{len(mid)} records, "
          f"{nb} symbol boundaries, underflow mask {ufl:03x} -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
