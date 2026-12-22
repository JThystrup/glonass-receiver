#!/usr/bin/env python3
"""Migen simulation of cores/glonass.py StreamPatternChecker against the host's rule.

Run with the LiteX venv (migen installed there, not in the repo .venv):

    <litex-env>/Scripts/python.exe gateware/litex/sim_stream_checker.py

tests/test_litex_soc.py runs it when that interpreter exists.  Cases: a clean test pattern
(0 breaks), a dropped word, a corrupted nibble, a pattern not starting at 0 (no break: any start
is accepted), idle cycles between words, and clear.  Expected counts come from the pure-Python
reference `breaks()` (glonass.capture_format.pattern_discontinuities' rule).
"""

from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from migen.sim import run_simulation  # noqa: E402

from cores.glonass import StreamPatternChecker  # noqa: E402


def words_from_nibbles(nibs):
    assert len(nibs) % 4 == 0
    return [nibs[i] | (nibs[i + 1] << 4) | (nibs[i + 2] << 8) | (nibs[i + 3] << 12) for i in range(0, len(nibs), 4)]


def breaks(nibs) -> int:
    return sum(1 for a, b in zip(nibs, nibs[1:]) if (b - a) % 16 != 1)


def run_case(words, gaps=0):
    dut = StreamPatternChecker()
    out = {}

    def gen():
        yield dut.clear.eq(1)
        yield
        yield dut.clear.eq(0)
        for i, w in enumerate(words):
            yield dut.data.eq(w)
            yield dut.first.eq(i == 0)
            yield dut.valid.eq(1)
            yield
            yield dut.valid.eq(0)
            for _ in range(gaps):
                yield
        yield
        out["count"] = yield dut.count
        yield dut.clear.eq(1)
        yield
        yield dut.clear.eq(0)
        yield
        out["after_clear"] = yield dut.count

    run_simulation(dut, gen())
    return out


def main() -> int:
    pat = [k % 16 for k in range(4 * 64)]
    cases = {
        "clean pattern": pat,
        "dropped word": pat[:40] + pat[44:],
        "corrupted nibble": pat[:101] + [(pat[101] + 5) % 16] + pat[102:],
        "starts at 7": [(k + 7) % 16 for k in range(4 * 64)],
        "two drops": pat[:20] + pat[24:80] + pat[88:],
    }
    ok = True
    for name, nibs in cases.items():
        nibs = nibs[: len(nibs) // 4 * 4]
        want = breaks(nibs)
        for gaps in (0, 3):
            got = run_case(words_from_nibbles(nibs), gaps)
            good = got["count"] == want and got["after_clear"] == 0
            ok &= good
            print(f"{'PASS' if good else 'FAIL'} {name:<17} gaps={gaps}: count {got['count']} (want {want}), "
                  f"after clear {got['after_clear']}")
    print("sim_stream_checker: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
